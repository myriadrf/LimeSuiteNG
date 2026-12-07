# LimeSDR-Micro board tests

| Script | Purpose |
|---|---|
| `rf_test_instruments.py` | manufacturing RF test with a signal generator and a spectrum analyzer: the RF steps of `limeOEM --test` |
| `rf_test_loopback.py` | RF test without instruments: Tx looped back to each Rx through an attenuator, no instruments |
| `trimdac_cal.py` | reference oscillator (VCTCXO) trim DAC calibration from the Tx frequency |

It uses the shared tooling in `../../equipment/`. See its README for the instrument drivers,
the station config and the exit code and output conventions.

```sh
# all instruments manual: the operator is told what to set and types in the readings
scripts/boards/limesdr-micro/rf_test_instruments.py -o results.csv

# signal generator over SCPI, spectrum analyzer manual, tools from a build tree
scripts/boards/limesdr-micro/rf_test_instruments.py --bindir build/bin --siggen tcp://192.168.1.20 -o results.csv

# station config file with instruments, fixture and cable losses
scripts/boards/limesdr-micro/rf_test_instruments.py --station station.json -o results.csv --json "sn_$(date +%s).json"
```

`--captures DIR` keeps the Rx recordings (SigMF). `--tests rx` or `--tests tx` runs one group.

## RF test (instruments)

DUT ports: `RX_A`, `RX_B`, `TX` (the names used for `path_loss_db` in the station config).

The steps and limits match `LimeSDR_Micro::RFTest` (`src/boards/LimeSDR_Micro/LimeSDR_Micro.cpp`):

| Test | DUT port | Setup | Pass |
|---|---|---|---|
| `LNA_H/L/W A` | `RX_A` | generator 1202 MHz, -60 dBm. Rx LO 1200 MHz, 40 MS/s, gain 30 | peak at +2 MHz ±50 kHz, level ±4 dB of -32/-38/-37 dBFS |
| `LNA_H/L/W B` | `RX_B` | same | ±4 dB of -35/-39/-39 dBFS |
| `Tx Band1/2` | `TX` | Tx LO 2100 MHz, gain 52, VSPA tone +5 MHz at amplitude 0.9 | ≥ -18 dBm at 2105 MHz |

The Rx level comes from a `limeTRX` capture. It is analysed the same way as limeOEM (one
8192-point FFT, no window, DC bin skipped), so the dBFS limits are the same. The Tx tone comes
from `limeConfig --txtone`.

To change limits or settings without editing the script, pass `--limits` with a JSON file. Its
`rx` and `tx` keys apply to a whole group, and a test name applies to that one test:

```json
{ "tx": { "min_dbm": -17.0, "max_dbm": -10.0 }, "LNA_H B": { "expected_dbfs": -34.0 } }
```

Not covered: limeOEM also writes the default VCTCXO DAC value to the EEPROM when it was never
set. That is not an RF measurement and stays with `limeOEM`.

## RF loopback test

```sh
# the operator moves the loopback cable from RX_A to RX_B when told to
scripts/boards/limesdr-micro/rf_test_loopback.py --bindir build/bin -o results.csv

# fixed wiring (e.g. an RF switch, or one port only), cable loss from the station config
scripts/boards/limesdr-micro/rf_test_loopback.py --station station.json --ports RX_A -o results.csv
```

Setup: a cable with an attenuator from `TX` to `RX_A`, then to `RX_B` (the fixture asks the
operator to move it, `--fixture none` or a `command` fixture when it is wired). No instruments.

The board transmits a tone and measures it on each Rx channel. The limits assume the attenuator
of the reference test setup:

| Test | Rx path | Tx path | Rx LO | Rx gain | Pass, Rx A / Rx B |
|---|---|---|---|---|---|
| `LNA_L A/B` | `LNAL` | `Band2` | 1000 MHz | 0 | ±6 dB of -32 / -33 dBFS |
| `LNA_W A/B` | `LNAW` | `Band2` | 2000 MHz | 14 | ±6 dB of -30 / -28 dBFS |
| `LNA_H A/B` | `LNAH` | `Band1` | 3500 MHz | 35 | ±6 dB of -24 / -29 dBFS |

Common settings: 61.44 MS/s, Tx LO = Rx LO + 5 MHz, Tx gain 52 (`limeConfig --txgain`), tone at
+1 MHz from the Tx LO with amplitude 0x7000/0x8000, so it is received at +6 MHz. The level is the
strongest bin within ±50 kHz of +6 MHz, from one 8192-point FFT with no window, like limeOEM.
It is not the strongest peak of the spectrum: the Tx LO leakage, received at +5 MHz, can be about
as strong as the tone. The JSON details also have the strongest peak (`strongest_offset_hz`,
`strongest_dbfs`).

The LimeSDR-Micro has one Tx channel, so it feeds both Rx channels. The tone comes from the VSPA
tone generator (`limeConfig --txtone`): the LMS7002M test signal generator does not reach the RF
ports, and the baseband path does not pass DC, so the tone cannot be at the Tx LO. `tx_lo_offset`
and `tone_offset` can be changed with `--limits`.

The limits have not been verified on LimeSDR-Micro boards yet. Adjust them with `--limits` (keys:
`all`, `RX_A`, `RX_B` or a test name):

```json
{ "all": { "tolerance_db": 5.0 }, "RX_B": { "rx_gain": 20 }, "LNA_H A": { "expected_dbfs": -26.0 } }
```

In the station config, `path_loss_db` for `RX_A` and `RX_B` is the loss of the loopback cabling
beyond the reference attenuator. It is added to the measured level.

## Trim DAC calibration

```sh
# spectrum analyzer over SCPI, locked to a GPS/rubidium 10 MHz reference
scripts/boards/limesdr-micro/trimdac_cal.py --specan tcp://192.168.1.30 --fixture none --store -o cal.csv
```

All the board clocks (the LMS7002M LO and the LA9310 sample clock) come from the VCTCXO. The
script transmits the VSPA tone at Tx LO 1800 MHz + 1 MHz from `TX` (Band2) and measures its
frequency with the spectrum analyzer. A tone at DC cannot be used, because the baseband path does
not pass DC to the RF output. The 1 MHz offset is small enough that the result is the LO error.

1. The PPSDO is disabled (`limePPSDO --disable`), so that it does not move the DAC.
2. The error is measured at the current DAC value (`--start-dac` to start elsewhere), then one
   probe step (2000 LSB) away. This gives the slope in ppm/LSB. It is measured even when the
   start value is already within the tolerance, to check that the DAC works. If the frequency does
   not change over the probe step, it is also measured at the far end of the DAC range. No change
   there either fails the board with "trim DAC might be defective".
3. The script steps to the value the slope predicts, measures, and refines the slope from the
   last two points until the error is within `--tolerance` (default 0.1 ppm).

The results are the initial error, the DAC slope, the final error and the DAC value
(`Initial error`, `DAC slope`, `Final error`, `Trim DAC` columns). The JSON has every measured
point. On a pass the calibrated value stays set. On a failure (defective DAC, out of the DAC
range, no convergence) the start value is restored.

The value is set with `limeConfig --trimdac`, which does not store it, so it is lost at power
off. With `--store`, a passing value is also written to the EEPROM with
`limeConfig --storetrimdac`. The board loads it from there at power up. limeConfig reads the
stored value back to verify it, and the script reads it once more for the report.

The other settings (LO, offset, gain, search span, resolution, probe step, iteration count, an
optional `max_initial_ppm` limit, and an optional `min_slope_ppb` limit that fails a DAC with too
little pull range) are in `PLAN` in the script and can be overridden with
`--limits`, e.g. `{ "lo": 1000e6, "resolution_hz": 1 }`.

## Trim DAC

`limeConfig --trimdac <value>` sets the reference oscillator trim DAC without storing it
(decimal or 0x hex, 0 to 65535 on the LimeSDR-Micro). `limeConfig --trimdac get` prints the
current value, and `limeConfig --trimdac stored` prints the value stored in the non-volatile
memory (the EEPROM `XO_DAC` region on the LimeSDR-Micro). `--storetrimdac` stores the value
given with `--trimdac`, or the current one, and verifies it:

```sh
limeConfig -d Micro --trimdac 46993 --storetrimdac
limeConfig -d Micro --trimdac stored
```
 The value is applied after any other configuration in the same call, and
`--initialize` does not change it. A running PPSDO loop overrides it.

limeConfig finds the DAC through the `TrimDAC` node of the device tree (`lime::ITrimDAC`,
`src/include/limesuiteng/ITrimDAC.h`), so the options work on every board that lists one.

## Tx tone generator

`limeConfig --txtone <Hz>` transmits a tone at the given offset from the Tx LO. Use 0 for DC,
and the `=` form for negative offsets: `--txtone=-1e6`. `--txtoneamplitude` sets the amplitude
(0 to 1, default 0.9). `--txtone off` stops the tone. The tone is set after any other
configuration in the same call, and it keeps running after limeConfig exits:

```sh
limeConfig -d Micro --chmask 0x1 --txtone 5e6 --txtoneamplitude 0.5
limeConfig -d Micro --chmask 0x1 --txtone off
```

On the LimeSDR-Micro this is the VSPA tone of the single Tx pipeline (channel 0), because the
LA9310 does the data conversion. The LMS7002M test signal generator does not reach the RF ports.

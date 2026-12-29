# Board scripts

| Path | Purpose |
|---|---|
| `antenna_response.py` | any board: measures the response of the antenna paths, compares them and selects the best one for a frequency |
| `limesdr-micro/` | LimeSDR-Micro manufacturing tests and calibration |

They use the shared tooling in `../equipment/`. See its README for the instrument drivers and the
station config.

## Antenna path response

A board has several Rx paths (`LNAH`, `LNAL`, `LNAW`) and Tx paths (`Band1`, `Band2`). Each has a
matching network for its own frequency range, and the ranges overlap. `antenna_response.py`
measures which path is really better at a frequency:

```sh
# Tx to Rx loopback, no instruments. Takes 2 to 4 minutes
scripts/boards/antenna_response.py measure -d XTRX --bindir build/bin -o response.json

# signal generator and spectrum analyzer
scripts/boards/antenna_response.py measure -d XTRX --method instruments --station station.json \
    --step 100e6 -o response.json

# the best path over the whole range, and the paths ranked at two frequencies
scripts/boards/antenna_response.py compare response.json --at 1.7e9 2.2e9
scripts/boards/antenna_response.py compare response.json --port TX_A

# only the name, for scripts
limeConfig -d XTRX --rxlo 1.7e9 --rxpath "$(scripts/boards/antenna_response.py select response.json 1.7e9)"
```

**The sweep transmits over the whole range, including licensed bands. Use cables rather than
antennas.** If antennas have to be used, keep `tx_gain` low, and measure one board at a time.

The script asks the board for its paths, channels and LO range (`limeDevice -f`), and leaves out the
internal loopbacks and the inputs that are not connected. `--rx-paths` and `--tx-paths` select them
by name, `--chip` selects the RF SoC of a board with several. Channel A is measured by default
(`--channel`). A board with a single Tx channel needs `--tx-channel A` to measure Rx channel B.

On most boards RF switches connect all the paths of a channel to one connector. The LimeSDR-USB has
a connector for each path. There the script does a whole sweep on one connection, then asks for the
cable to be moved (`--connectors` overrides the choice). Differences between the cables then count
as differences between the paths.

| Method | Setup | Rx result | Tx result |
|---|---|---|---|
| `loopback` | Tx through an attenuator to Rx | relative dB | relative dB |
| `instruments` | generator at -60 dBm on Rx, analyzer on Tx | dBFS at 0 dBm input, SNR in 1 Hz | dBm |

With `loopback`, every Rx path is measured with every Tx path, and the levels are split into an Rx
and a Tx part. The common part (cable, attenuator, antennas) stays unknown, so the levels only show
how the paths of a port compare with each other.

The board is initialized once, and then only the LOs and the paths change, so the clock generator is
not retuned during the sweep. A level less than 10 dB above the noise counts as an upper limit. An
overloaded receiver stops the sweep. Gains and levels are in `COMMON` and `METHODS` in the script,
and `--settings` overrides them with a JSON file, e.g. `{ "rx_gain": 0 }`. The matching depends on
the LNA gain, so measure with a gain close to the one that will be used. If a run does not complete,
the JSON has the points measured so far, but no curves.

`--metric snr` compares the Rx paths by signal to noise ratio instead of signal level. This is the
better criterion for weak signals. It needs the `instruments` method.

### Ripple

Reflections between a path and the cable or antenna on it make the level ripple over the frequency.
Each path reflects differently, so the ripple does not cancel in the comparison. It averages out
over its period, which is about 100 MHz divided by the cable length in metres. The default step of
25 MHz is good for up to 1 m. A longer cable needs a smaller `--step`.

An attenuator of 6 to 10 dB right at each connector is better: 10 dB makes the reflections 20 dB
weaker. With antennas, the result also includes how well each path matches those antennas, and
signals from the air.

### The curve

Each path's response in dB is a Chebyshev polynomial of the logarithm of the frequency:

```
x = 2 * ln(f / f_min) / ln(f_max / f_min) - 1
response(f) = c0 * T0(x) + c1 * T1(x) + ... + cN * TN(x)
```

The JSON has it in `ports.<port>.responses.<metric>.curves.<path>`: `coefficients` (c0 to cN),
`domain_hz` (f_min, f_max) and `coverage_hz`. A curve is only valid within its coverage, it is not
extrapolated. `ripple_db` is the RMS distance of the measured points from the curve.

The order is chosen by how well a curve predicts 150 MHz wide blocks of points that were left out of
its fit. Leaving out single points would let the curve follow the ripple. All the paths of a port get
the same order. The curves fitted without each block (`jackknife`) also give the standard error of
the difference of two paths at a frequency. `compare` marks a difference of less than two standard
errors as too close to call. The first and the last 150 MHz of a curve are less reliable than that
error says, so start the sweep below and end it above the range of interest if possible. `fit` fits a saved measurement again, e.g. with another `--order`.

### Use in the library

`export` prints the curves as C++ code for the board's descriptor, `RFSOCDescriptor::antennaResponse`.
Several files of boards of the same type are averaged:

```sh
scripts/boards/antenna_response.py export micro-1.json micro-2.json --order 8
```

`RFSOCDescriptor::SelectAntenna()` picks the path with the strongest response at a frequency. Where
no path was measured it uses the recommended ranges (`antennaRange`). `limeConfig --rxpath=auto`, the
GNU Radio blocks and the Amarisoft plugin use it when no antenna is given. Check the best path ranges
that `export` prints: if a high order switches the paths in a narrow range where `compare` says that
they are too close to call, use a lower `--order`.

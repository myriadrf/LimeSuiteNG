#!/usr/bin/env python3
"""LimeSDR-Micro RF loopback test.

Needs no instruments: a cable with an attenuator connects the TX port to the RX_A port, and then to
the RX_B port. The board transmits a test tone and measures it on each Rx channel.

For each LNA path the Rx is tuned to the test frequency and the Tx LO 5 MHz above it. The VSPA tone
generator (limeConfig --txtone) sends a tone 1 MHz above the Tx LO through the matching Tx band, and
limeTRX captures the Rx samples. The level at +6 MHz must match the expected dBFS level. The
LimeSDR-Micro has a single Tx channel, so only Tx channel A is used, for both Rx channels.

See README.md here and ../../equipment/README.md.
"""

import argparse
import json
import os
import sys
import traceback

# shared test tooling: scripts/equipment
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))

from equipment.dsp import find_peak, find_peak_near  # noqa: E402
from equipment.instruments import format_hz  # noqa: E402
from equipment.limetools import LimeTools, ToolError  # noqa: E402
from equipment.operator import Operator, OperatorAbort  # noqa: E402
from equipment.report import Report, Result, check_limits  # noqa: E402
from equipment.station import Station  # noqa: E402

LOOPBACK = "Tx loopback cable (TX port, through the attenuator)"

# Test plan. Each test's entries can be overridden with --limits.
COMMON = {
    "sample_rate": 61.44e6,
    "tx_lo_offset": 5e6,  # Tx LO - Rx LO
    "tone_offset": 1e6,  # from the Tx LO. The Tx baseband does not pass DC, so a DC tone is not possible
    "tone_amplitude": 0x7000 / 0x8000,
    "tx_gain": 52,  # limeConfig generic Tx gain
    "tolerance_db": 6.0,
    "tolerance_hz": 50e3,  # the level is the strongest bin within this distance of the expected frequency
    "fft_size": 8192,
}
# The single Tx channel (A) feeds both Rx channels.
CASES = [
    # name,   Rx path, Tx path,  LO,      Rx gain, expected dBFS Rx A, Rx B
    ("LNA_L", "LNAL", "Band2", 1000e6, 0, -32.0, -33.0),
    ("LNA_W", "LNAW", "Band2", 2000e6, 14, -30.0, -28.0),
    ("LNA_H", "LNAH", "Band1", 3500e6, 35, -24.0, -29.0),
]
TESTS = [
    {"name": "%s %s" % (name, rx), "port": "RX_" + rx, "channel": ch, "rx_path": rx_path, "tx_path": tx_path,
     "lo": lo, "rx_gain": gain, "expected_dbfs": expected[ch]}
    for rx, ch in (("A", 0), ("B", 1))
    for name, rx_path, tx_path, lo, gain, *expected in CASES
]


def build_plan(limits_path):
    tests = [dict(COMMON, **t) for t in TESTS]
    if limits_path:
        with open(limits_path) as f:
            overrides = json.load(f)
        known = {t["name"] for t in tests} | {"all", "RX_A", "RX_B"}
        unknown = set(overrides) - known
        if unknown:
            raise ValueError("unknown test names in %s: %s" % (limits_path, ", ".join(sorted(unknown))))
        for test in tests:
            test.update(overrides.get("all", {}))
            test.update(overrides.get(test["port"], {}))
            test.update(overrides.get(test["name"], {}))
    return tests


class MicroLoopbackTest:
    def __init__(self, tools, station, operator, report, capture_dir=None):
        self.tools = tools
        self.station = station
        self.operator = operator
        self.report = report
        self.capture_dir = capture_dir
        self.tone_active = False

    def run(self, tests):
        try:
            for test in tests:
                self.station.fixture.connect(test["port"], LOOPBACK)
                self.report.add(self.loopback_test(test))
        finally:
            self.stop_tone()

    def loopback_test(self, t):
        self.tools.config(initialize=True, samplerate=t["sample_rate"], rxen=1, txen=1, rxlo=t["lo"],
                          txlo=t["lo"] + t["tx_lo_offset"],
                          rxpath=t["rx_path"], rxgain=t["rx_gain"], txpath=t["tx_path"], txgain=t["tx_gain"])
        self.tools.config(chmask=0x2, txen=0)  # single Tx channel
        self.tone_active = True
        self.tools.config(chmask=0x1, txtone=t["tone_offset"], txtoneamplitude=t["tone_amplitude"])
        try:
            fft_size = int(t["fft_size"])
            capture = None
            if self.capture_dir:
                capture = os.path.join(self.capture_dir, "%s_%s" % (self.report.serial, t["name"].replace(" ", "_")))
            # like limeOEM, skip the first block in case the digital DC corrector is still settling
            iq, sample_rate = self.tools.capture(t["channel"], 2 * fft_size, capture)
        finally:
            self.stop_tone()
        # the Tx LO leakage at tx_lo_offset can be about as strong as the tone, so measure at the tone
        expected = t["tx_lo_offset"] + t["tone_offset"]
        frequency, dbfs = find_peak_near(iq, sample_rate, expected, t["tolerance_hz"], fft_size, skip=fft_size)
        strongest_hz, strongest_dbfs = find_peak(iq, sample_rate, fft_size, skip=fft_size)

        # loss of the loopback cable beyond the attenuator the limits were set with
        loss = self.station.loss(t["port"])
        level = dbfs + loss
        low, high = t["expected_dbfs"] - t["tolerance_db"], t["expected_dbfs"] + t["tolerance_db"]
        passed = check_limits(level, low, high)
        message = "%s @ %s" % (t["tx_path"], format_hz(frequency))
        return Result(t["name"], passed, level, "dBFS", low, high, message,
                      {"measured_dbfs": dbfs, "path_loss_db": loss, "peak_offset_hz": frequency,
                       "expected_offset_hz": expected, "strongest_offset_hz": strongest_hz,
                       "strongest_dbfs": strongest_dbfs, "sample_rate": sample_rate, "config": t})

    def stop_tone(self):
        if not self.tone_active:
            return
        try:
            self.tools.config(chmask=0x1, txtone="off", txen=0)
            self.tone_active = False
        except ToolError as e:
            self.operator.info("Warning: failed to stop the Tx tone: %s" % e)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-d", "--device", default="Micro", help="device filter for the lime tools (default: %(default)s)")
    parser.add_argument("--bindir", help="directory of the lime CLI tools (default: $LIMESUITENG_BIN or PATH)")
    parser.add_argument("--station", help="station config JSON: fixture, loopback cable losses")
    parser.add_argument("--fixture", choices=["manual", "none"], help="loopback cable connections: by the operator, or "
                                                                     "permanently wired. Overrides the station config")
    parser.add_argument("--limits", help="JSON with test plan overrides: {\"all\": {...}, \"RX_A\": {...}, "
                                         "\"<test name>\": {...}}")
    parser.add_argument("--ports", default="RX_A,RX_B", help="Rx ports to test (default: %(default)s)")
    parser.add_argument("-o", "--output", help="CSV file to append the results row to")
    parser.add_argument("--json", help="write the detailed results to this JSON file")
    parser.add_argument("--captures", help="keep the Rx captures (SigMF) in this directory")
    parser.add_argument("-l", "--log", help="lime tools log level (error, warning, info, verbose, debug)")
    parser.add_argument("-v", "--verbose", action="store_true", help="print the tool commands and output")
    args = parser.parse_args()

    ports = {p.strip().upper() for p in args.ports.split(",") if p.strip()}
    if not ports or not ports <= {"RX_A", "RX_B"}:
        parser.error("--ports takes a list of: RX_A, RX_B")

    operator = Operator()
    log = (lambda text: print("    " + text.replace("\n", "\n    "), file=sys.stderr)) if args.verbose else None
    tools = LimeTools(args.device, args.bindir, args.log, log)
    plan = [t for t in build_plan(args.limits) if t["port"] in ports]
    if args.captures:
        os.makedirs(args.captures, exist_ok=True)

    try:
        info = tools.device_info()
    except ToolError as e:
        print("ERROR: %s" % e, file=sys.stderr)
        return 2
    serial = info.get("Serial number", "unknown")
    report = Report("LimeSDR-Micro RF loopback test", serial, info.get("handle"))
    operator.info("Device: %s" % info.get("handle"))
    operator.info("Serial number: %s" % serial)

    station = None
    try:
        station = Station.load(args.station, operator, {"fixture": args.fixture}, log)
        MicroLoopbackTest(tools, station, operator, report, args.captures).run(plan)
        station.fixture.release()
    except KeyboardInterrupt:
        report.error = "interrupted"
    except OperatorAbort as e:
        report.error = str(e)
    except Exception as e:  # noqa: BLE001 - any failure must still produce a report
        report.error = "%s: %s" % (type(e).__name__, e)
        if args.verbose:
            traceback.print_exc()
    finally:
        if station:
            station.close()

    report.print_summary()
    if args.output:
        report.append_csv(args.output)
    if args.json:
        report.write_json(args.json)
    if report.error:
        return 2
    return 0 if report.passed else 1


if __name__ == "__main__":
    sys.exit(main())

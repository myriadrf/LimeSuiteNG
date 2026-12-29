#!/usr/bin/env python3
"""Antenna path response of any board: measurement, comparison and selection.

A board has several Rx paths (e.g. LNAH, LNAL, LNAW) and Tx paths (e.g. Band1, Band2). Each has a matching
network for its own frequency range, and the ranges overlap.

  measure  sweeps the frequency, measures every path at each step and fits a response curve to each path
  fit      fits the curves again to the points of an earlier measurement
  compare  shows which path is the best one over the measured range, and ranks the paths at given frequencies
  export   prints the curves as C++ code for the board's descriptor (RFSOCDescriptor::antennaResponse)
  select   prints only the name of the best path at a frequency, for use in other scripts

See README.md here and ../equipment/README.md.
"""

import argparse
import datetime
import json
import math
import os
import sys
import traceback

import numpy as np

# shared test tooling: scripts/equipment
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from equipment.dsp import measure_tone  # noqa: E402
from equipment.instruments import format_hz  # noqa: E402
from equipment.limetools import LimeTools, ToolError  # noqa: E402
from equipment.operator import Operator, OperatorAbort  # noqa: E402
from equipment.response import MIN_POINTS, ResponseSet, separate_loopback  # noqa: E402
from equipment.station import Station  # noqa: E402

FILE_FORMAT = "lime-antenna-response"
FILE_VERSION = 1
WEIGHT_LIMIT_DB_HZ = 70.0
CHANNELS = {"A": 0, "B": 1}
# boards with a connector for each path. On the others RF switches connect all the paths to one connector.
SEPARATE_CONNECTORS = ("LimeSDR-USB", "LimeSDR USB")

# Can be overridden with --settings. The gains stay the same during the sweep, the levels are only comparable then.
COMMON = {
    "sample_rate": 30.72e6,
    "tone_offset": 1e6,  # from the Tx LO. Not 0, because the Tx baseband of some boards does not pass DC
    "tx_gain": 15,
    "tolerance_hz": 50e3,  # the tone is searched within this distance of the expected frequency
    "min_snr_db": 10.0,  # in one FFT bin, below that the level counts as an upper limit
    "fft_size": 8192,
    "averages": 8,
}
METHODS = {
    "instruments": {
        "rx_offset": 2e6,  # signal generator frequency - Rx LO
        "rx_gain": 30,
        "generator_dbm": -60.0,  # at the DUT port, the station path loss is added
        "tone_amplitude": 0.9,
        "span": 2e6,
        "rbw": 10e3,
        "ref_level_dbm": 0.0,
    },
    "loopback": {
        "tx_lo_offset": 5e6,  # Tx LO - Rx LO
        "tone_amplitude": 0.875,
        "rx_gain": 10,
    },
}


def antenna_paths(names):
    """Drops the path names that do not lead to a connector: none, internal loopbacks, not connected inputs."""
    return [n for n in names if n.upper() != "NONE" and not n.upper().startswith(("LB", "CALIBRATION"))
            and not n.upper().endswith("_NC")]


class ResponseMeasurement:
    """Collects the points: port -> path -> list of {"frequency_hz", "level_db", "valid", ...}, by frequency."""

    def __init__(self, tools, station, operator, settings, rx_paths, tx_paths, rx_channel, tx_channel,
                 separate_connectors):
        self.tools = tools
        self.station = station
        self.operator = operator
        self.settings = settings
        self.paths = {"rx": rx_paths, "tx": tx_paths}
        self.channels = {"rx": CHANNELS[rx_channel], "tx": CHANNELS[tx_channel]}
        self.ports = {"rx": "RX_" + rx_channel, "tx": "TX_" + tx_channel}
        self.separate_connectors = separate_connectors
        self.points = {}
        self.max_residual_db = None  # loopback only: how well the Rx and Tx paths separate
        self.tone_active = False
        self.tone_offset = settings["tone_offset"]
        self.applied = {}

    def connector(self, direction, path):
        """The name of the DUT port, for the operator, the fixture and the path_loss_db of the station config."""
        port = self.ports[direction]
        return "%s_%s" % (port, path) if self.separate_connectors else port

    def initialize(self, rxlo, txlo, tx):
        """Fully configures the board, once per sweep. The sweep itself only changes the LOs and the paths: setting
        the sample rate again would retune the clock generator (CGEN), which also clocks the SoC of some boards."""
        s = self.settings
        masks = {d: 1 << ch for d, ch in self.channels.items()}
        first = {"rxlo": rxlo, "txlo": txlo, "rxpath": self.paths["rx"][0], "txpath": self.paths["tx"][0]}
        self.tools.config(initialize=True, chmask=masks["rx"] | (masks["tx"] if tx else 0), samplerate=s["sample_rate"],
                          rxen=1, txen=1 if tx else 0, rxgain=s["rx_gain"], txgain=s["tx_gain"], **first)
        if tx and masks["rx"] != masks["tx"]:
            self.tools.config(chmask=masks["rx"], txen=0)
        self.applied = {}

    def tune(self, **params):
        """Sets the LOs and the paths that change. The paths are set for all the channels, because the RF switches
        can be common to the channels."""
        changed = {k: v for k, v in params.items() if self.applied.get(k) != v}
        if changed:
            self.tools.config(**changed)
            self.applied.update(changed)

    def start_tone(self):
        self.tone_active = True
        self.tools.config(chmask=1 << self.channels["tx"], txtone=self.tone_offset,
                          txtoneamplitude=self.settings["tone_amplitude"])

    def stop_tone(self):
        if not self.tone_active:
            return
        try:
            self.tools.config(chmask=1 << self.channels["tx"], txtone="off", txen=0)
            self.tone_active = False
        except ToolError as e:
            self.operator.info("Warning: failed to stop the Tx tone: %s" % e)

    def receive(self, offset):
        """Measures the tone received at the offset from the Rx LO. Returns (dBFS, SNR in dB in 1 Hz, valid). If the
        tone is lost in the noise, the levels are the weakest ones that would have been valid."""
        s = self.settings
        fft_size = int(s["fft_size"])
        # skip the first block in case the digital DC corrector is still settling
        iq, sample_rate = self.tools.capture(self.channels["rx"], (1 + int(s["averages"])) * fft_size)
        block = iq[fft_size:]
        if max(np.max(np.abs(block.real)), np.max(np.abs(block.imag))) > 0.9:
            raise ToolError("the receiver is overloaded, reduce rx_gain or the input level (--settings)")
        _, level, noise = measure_tone(iq, sample_rate, offset, s["tolerance_hz"], fft_size, skip=fft_size)
        min_snr = s["min_snr_db"] + 10 * math.log10(sample_rate / fft_size)
        snr = level - noise
        if snr < min_snr:
            return noise + min_snr, min_snr, False
        return level, snr, True

    def sweep(self, frequencies, combinations, measure):
        """Calls measure(frequency, combination) for all the combinations of paths. With a connector for each path
        the whole sweep is done on one connection before the cable is moved to the next."""
        if self.separate_connectors:
            for combination in combinations:
                self.operator.info("  %s" % " ".join(combination))
                for frequency in frequencies:
                    measure(frequency, combination)
                    self.operator.info("    %s" % format_hz(frequency))
        else:
            for frequency in frequencies:
                for combination in combinations:
                    measure(frequency, combination)
                self.operator.info("  %s" % format_hz(frequency))

    def add(self, direction, path, frequency, level, valid, **details):
        point = {"frequency_hz": frequency, "level_db": float(level), "valid": bool(valid)}
        point.update(details)
        self.points.setdefault(self.ports[direction], {path: [] for path in self.paths[direction]})[path].append(point)

    def rx_with_generator(self, frequencies):
        s = self.settings
        siggen = self.station.signal_generator
        self.operator.info("\n--- %s: gain, dBFS at 0 dBm ---" % self.ports["rx"])
        first = frequencies[0] - s["rx_offset"]
        self.initialize(first, first + 5e6, tx=False)

        def measure(frequency, combination):
            path, = combination
            port = self.connector("rx", path)
            siggen.set_cw(frequency, s["generator_dbm"] + self.station.loss(port, frequency))
            self.station.fixture.connect(port, siggen.label)
            siggen.set_output(True)
            self.tune(rxlo=frequency - s["rx_offset"], rxpath=path)
            level, snr, valid = self.receive(s["rx_offset"])
            self.add("rx", path, frequency, level - s["generator_dbm"], valid, snr_db_hz=snr)

        try:
            self.sweep(frequencies, [(path,) for path in self.paths["rx"]], measure)
        finally:
            siggen.set_output(False)

    def tx_with_analyzer(self, frequencies):
        s = self.settings
        specan = self.station.spectrum_analyzer
        self.operator.info("\n--- %s: output level, dBm ---" % self.ports["tx"])

        def measure(frequency, combination):
            path, = combination
            port = self.connector("tx", path)
            self.station.fixture.connect(port, specan.label)
            self.tune(txlo=frequency - self.tone_offset, txpath=path)
            specan.setup(frequency, s["span"], s["rbw"], s["ref_level_dbm"])
            peak = specan.measure_peak(frequency)
            # when the analyzer reports the frequency: a peak elsewhere means that the tone is not visible
            valid = peak.frequency_hz is None or abs(peak.frequency_hz - frequency) <= s["tolerance_hz"]
            self.add("tx", path, frequency, peak.power_dbm + self.station.loss(port, frequency), valid)

        first = frequencies[0] - self.tone_offset
        self.station.fixture.connect(self.connector("tx", self.paths["tx"][0]), specan.label)
        try:
            self.initialize(first - 5e6, first, tx=True)
            self.start_tone()
            self.sweep(frequencies, [(path,) for path in self.paths["tx"]], measure)
        finally:
            self.stop_tone()

    def loopback(self, frequencies):
        """Measures every combination of the Rx and Tx paths and separates their responses."""
        s = self.settings
        offset = s["tx_lo_offset"] + self.tone_offset
        self.operator.info("\n--- %s to %s loopback ---" % (self.ports["tx"], self.ports["rx"]))
        measured = {}

        def connect(rx_path, tx_path):
            cable = "Tx loopback cable (%s port, through the attenuator)" % self.connector("tx", tx_path)
            self.station.fixture.connect(self.connector("rx", rx_path), cable)

        def measure(frequency, combination):
            tx_path, rx_path = combination
            connect(rx_path, tx_path)
            self.tune(rxlo=frequency - offset, txlo=frequency - self.tone_offset, rxpath=rx_path, txpath=tx_path)
            level, snr, valid = self.receive(offset)
            level += self.station.loss(self.connector("rx", rx_path), frequency)
            measured[frequency, rx_path, tx_path] = (level, snr, valid)

        connect(self.paths["rx"][0], self.paths["tx"][0])
        try:
            self.initialize(frequencies[0] - offset, frequencies[0] - self.tone_offset, tx=True)
            self.start_tone()
            self.sweep(frequencies, [(t, r) for t in self.paths["tx"] for r in self.paths["rx"]], measure)
        finally:
            self.stop_tone()
            for frequency in frequencies:  # also what was measured before a failure
                cells = [[measured.get((frequency, r, t)) for t in self.paths["tx"]] for r in self.paths["rx"]]
                if all(all(row) for row in cells):
                    self.separate(frequency, np.array(cells, dtype=float))

    def separate(self, frequency, cells):
        levels, snrs, valid = cells[:, :, 0], cells[:, :, 1], cells[:, :, 2] > 0
        # the noise error of a level is inversely proportional to the signal's amplitude. Above the limit
        # the noise does not matter, mismatch does.
        weights = np.where(valid, np.minimum(10 ** ((snrs - WEIGHT_LIMIT_DB_HZ) / 20), 1.0), 0.0)
        try:
            rx_db, rx_valid, tx_db, tx_valid, residual = separate_loopback(levels, weights)
        except ValueError as e:
            raise ToolError("%s: %s" % (format_hz(frequency), e)) from e
        self.max_residual_db = max(self.max_residual_db or 0.0, residual)
        for r, path in enumerate(self.paths["rx"]):
            # no SNR: the noise includes the transmitter's
            self.add("rx", path, frequency, rx_db[r], rx_valid[r],
                     measured_dbfs=dict(zip(self.paths["tx"], levels[r].tolist())))
        for t, path in enumerate(self.paths["tx"]):
            self.add("tx", path, frequency, tx_db[t], tx_valid[t])


def fit_port(paths, order=None):
    """Returns metric -> ResponseSet for the measured points of one port."""
    frequencies = [p["frequency_hz"] for p in next(iter(paths.values()))]
    valid = {path: [p["valid"] for p in points] for path, points in paths.items()}
    metrics = {"gain": "level_db"}
    if all("snr_db_hz" in p for points in paths.values() for p in points):
        metrics["snr"] = "snr_db_hz"
    return {metric: ResponseSet.fit(frequencies, {path: [p[key] for p in points] for path, points in paths.items()},
                                    valid, order)
            for metric, key in metrics.items()}


def fit_file(data, order):
    """Fits the curves of all the ports, and prints them."""
    for port, content in data["ports"].items():
        responses = fit_port(content["points"], order)
        content["responses"] = {metric: r.to_dict() for metric, r in responses.items()}
        print("\n%s:" % port, file=sys.stderr)
        print_ranges(port, responses["gain"], sys.stderr)


def print_ranges(port, response, out):
    for path, curve in response.curves.items():
        if curve:
            print("  %-6s measured %s - %s, order %d, ripple %.1f dB RMS" % (
                path, format_hz(curve.coverage[0]), format_hz(curve.coverage[1]), len(curve.coefficients) - 1,
                curve.ripple_db), file=out)
        else:
            print("  %-6s no usable signal" % path, file=out)
    print("  Best path of %s:" % port, file=out)
    for start, stop, path in response.best_ranges():
        print("    %-6s %s - %s" % (path, format_hz(start), format_hz(stop)), file=out)


def print_ranking(response, frequency, out):
    print("  At %s:" % format_hz(frequency), file=out)
    ranking = response.compare(frequency)
    for path, level in ranking:
        text = "    %-6s %7.1f dB" % (path, level)
        if path != ranking[0][0]:
            difference = level - ranking[0][1]
            error = response.error_between(ranking[0][0], path, frequency)
            text += "  %+.1f dB" % difference
            if -difference < 2 * error:
                text += "  (too close to call, standard error %.1f dB)" % error
        print(text, file=out)
    for path in response.curves:
        if path not in [name for name, _ in ranking]:
            print("    %-6s not measured, or no usable signal here" % path, file=out)


def load_file(path):
    with open(path) as f:
        data = json.load(f)
    if data.get("format") != FILE_FORMAT or data.get("version") != FILE_VERSION:
        raise ValueError("%s is not a version %d antenna response file" % (path, FILE_VERSION))
    if data.get("error"):
        raise ValueError("%s is from an incomplete measurement: %s" % (path, data["error"]))
    return data


def load_response(path, port, metric):
    """port: None for the only Rx port in the file. Returns (file content, port, ResponseSet)."""
    data = load_file(path)
    if port is None:
        port = next((p for p in data["ports"] if p.startswith("RX")), "RX")
    if port not in data["ports"]:
        raise ValueError("%s has no %s port, only: %s" % (path, port, ", ".join(data["ports"])))
    responses = data["ports"][port]["responses"]
    if metric not in responses:
        raise ValueError("%s was not measured with the metric '%s', only: %s" % (port, metric, ", ".join(responses)))
    return data, port, ResponseSet.from_dict(responses[metric])


def select_paths(option, available, name):
    if not option:
        paths = antenna_paths(available)
    else:
        paths = [p.strip() for p in option.split(",") if p.strip()]
        if not set(paths) <= set(available):
            raise ValueError("unknown %s paths, the board has: %s" % (name, ", ".join(available)))
    if not paths:
        raise ValueError("the board has no %s antenna paths" % name)
    return paths


def command_measure(args):
    settings = dict(COMMON, **METHODS[args.method])
    if args.settings:
        with open(args.settings) as f:
            overrides = json.load(f)
        unknown = set(overrides) - set(settings)
        if unknown:
            raise ValueError("unknown settings in %s: %s" % (args.settings, ", ".join(sorted(unknown))))
        settings.update(overrides)

    operator = Operator()
    log = (lambda text: print("    " + text.replace("\n", "\n    "), file=sys.stderr)) if args.verbose else None
    tools = LimeTools(args.device, args.bindir, args.log, log, args.chip)
    info = tools.device_info()
    operator.info("Device: %s" % info.get("handle"))
    soc = tools.rf_soc_info(info)
    tx_channel = args.tx_channel or args.channel
    if max(CHANNELS[args.channel], CHANNELS[tx_channel]) >= soc["channels"]:
        raise ValueError("the board has only %d channel(s)" % soc["channels"])
    rx_paths = select_paths(args.rx_paths, soc["rx_paths"], "Rx")
    tx_paths = select_paths(args.tx_paths, soc["tx_paths"], "Tx")
    separate = args.connectors == "separate" or (args.connectors == "auto"
                                                 and info["handle"].startswith(SEPARATE_CONNECTORS))
    operator.info("Channel Rx %s, Tx %s, paths: %s / %s, %s" % (
        args.channel, tx_channel, ", ".join(rx_paths), ", ".join(tx_paths),
        "a connector for each path" if separate else "one connector for all the paths of a channel"))

    # the LOs are below the measured frequency by up to the sample rate
    start = args.start or max(300e6, soc["lo_range"][0] + settings["sample_rate"])
    stop = args.stop or min(3800e6, soc["lo_range"][1])
    if not soc["lo_range"][0] + settings["sample_rate"] <= start < stop <= soc["lo_range"][1]:
        raise ValueError("the sweep from %s to %s does not fit in the board's LO range %s - %s" % (
            format_hz(start), format_hz(stop), format_hz(soc["lo_range"][0]), format_hz(soc["lo_range"][1])))
    # equal steps, because so are the periods of the ripple from reflections in the cable
    frequencies = [float(f) for f in np.arange(start, stop + 1, args.step)]
    if len(frequencies) < MIN_POINTS:
        raise ValueError("the sweep needs at least %d frequencies, reduce --step" % MIN_POINTS)
    # fail before the sweep rather than after it
    with open(args.output, "a"):
        pass

    data = {
        "format": FILE_FORMAT,
        "version": FILE_VERSION,
        "device": info.get("handle"),
        "serial": info.get("Serial number", "unknown"),
        "hardware_version": info.get("Hardware version"),
        "started": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
        "chip": args.chip or 0,
        "method": args.method,
        # loopback: only the differences between the paths of a port mean anything
        "relative": args.method == "loopback",
        "settings": settings,
        "error": None,
        "ports": {},
    }

    station = None
    measurement = None
    try:
        overrides = {"signal_generator": args.siggen, "spectrum_analyzer": args.specan, "fixture": args.fixture}
        station = Station.load(args.station, operator, overrides, log)
        measurement = ResponseMeasurement(tools, station, operator, settings, rx_paths, tx_paths, args.channel,
                                          tx_channel, separate)
        if args.method == "loopback":
            measurement.loopback(frequencies)
        else:
            if "rx" in args.directions:
                measurement.rx_with_generator(frequencies)
            if "tx" in args.directions:
                measurement.tx_with_analyzer(frequencies)
        station.fixture.release()
    except KeyboardInterrupt:
        data["error"] = "interrupted"
    except OperatorAbort as e:
        data["error"] = str(e)
    except Exception as e:  # noqa: BLE001 - the points measured so far must still be saved
        data["error"] = "%s: %s" % (type(e).__name__, e)
        if args.verbose:
            traceback.print_exc()
    finally:
        if station:
            station.close()

    for port, paths in (measurement.points if measurement else {}).items():
        data["ports"][port] = {"points": paths}
    if not data["error"]:
        fit_file(data, args.order)
    if measurement and measurement.max_residual_db is not None:
        data["loopback_residual_db"] = measurement.max_residual_db
        operator.info("\nThe Rx and Tx paths separate to within %.2f dB" % measurement.max_residual_db)
    with open(args.output, "w") as f:
        json.dump(data, f, indent=2)
    operator.info("Written to %s" % args.output)
    if data["error"]:
        print("ERROR: the measurement did not complete: %s" % data["error"], file=sys.stderr)
        return 2
    return 0


def command_fit(args):
    data = load_file(args.file)
    fit_file(data, args.order)
    with open(args.file, "w") as f:
        json.dump(data, f, indent=2)
    return 0


def command_compare(args):
    data, port, response = load_response(args.file, args.port, args.metric)
    relative = " (relative, compare only the paths with each other)" if data["relative"] else ""
    print("%s\n%s, %s method, %s%s" % (data["device"], port, data["method"], args.metric, relative))
    print_ranges(port, response, sys.stdout)
    for frequency in args.at:
        print_ranking(response, frequency, sys.stdout)
    return 0


def command_select(args):
    _, port, response = load_response(args.file, args.port, args.metric)
    ranking = response.compare(args.frequency)
    if not ranking:
        raise ValueError("no path of %s was measured at %s" % (port, format_hz(args.frequency)))
    print(ranking[0][0])
    return 0


def command_export(args):
    """The points of several boards of the same type are averaged before the fit."""
    files = [load_file(name) for name in args.files]
    for port in [args.port] if args.port else files[0]["ports"]:
        if any(port not in data["ports"] for data in files):
            raise ValueError("%s was not measured in all the files" % port)
        boards = [data["ports"][port]["points"] for data in files]
        frequencies = [p["frequency_hz"] for p in next(iter(boards[0].values()))]
        merged = {}
        for path in boards[0]:
            points = [board.get(path, []) for board in boards]
            if any([p["frequency_hz"] for p in board] != frequencies for board in points):
                raise ValueError("%s %s was not measured at the same frequencies in all the files" % (port, path))
            merged[path] = [{"frequency_hz": f, "level_db": float(np.mean([p["level_db"] for p in same])),
                             "valid": all(p["valid"] for p in same)} for f, same in zip(frequencies, zip(*points))]
        response = fit_port(merged, args.order)["gain"]
        curves = {path: curve for path, curve in response.curves.items() if curve}
        if any(data["relative"] for data in files):
            # the level that is common to the paths means nothing, leave it out
            size = max(len(c.coefficients) for c in curves.values())
            common = np.mean([np.pad(c.coefficients, (0, size - len(c.coefficients))) for c in curves.values()], axis=0)
        else:
            common = np.zeros(1)
        print("%s:" % port, file=sys.stderr)
        print_ranges(port, response, sys.stderr)
        for path, curve in curves.items():
            values = np.pad(curve.coefficients, (0, max(0, len(common) - len(curve.coefficients)))) - common
            print('soc.antennaResponse[TRXDir::%s]["%s"s] = { { %ge6, %ge6 }, { %ge6, %ge6 }, { %s } };' % (
                port[:2].title(), path, *(f / 1e6 for f in curve.domain + curve.coverage), ", ".join("%.3f" % v for v in values)))
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)

    p = commands.add_parser("measure", help="measure the paths and fit their response curves")
    p.set_defaults(run=command_measure)
    p.add_argument("-o", "--output", required=True, help="JSON file for the measured points and the curves")
    p.add_argument("--method", choices=sorted(METHODS), default="loopback",
                   help="loopback: a cable with an attenuator from the Tx to the Rx port, no instruments. instruments: "
                        "signal generator for Rx, spectrum analyzer for Tx (default: %(default)s)")
    p.add_argument("--directions", type=lambda text: text.split(","), default=["rx", "tx"], metavar="rx,tx",
                   help="what to measure with the instruments method (default: both)")
    p.add_argument("--channel", choices=sorted(CHANNELS), default="A", help="channel to measure (default: %(default)s)")
    p.add_argument("--tx-channel", choices=sorted(CHANNELS), help="Tx channel, if it is not the same as "
                                                                  "--channel, e.g. for boards with a single one")
    p.add_argument("--chip", type=int, help="RF SoC index, for boards with several (default: 0)")
    p.add_argument("--rx-paths", help="list of the Rx paths to measure (default: all the paths to antenna connectors)")
    p.add_argument("--tx-paths", help="list of the Tx paths to measure (default: all the paths to antenna connectors)")
    p.add_argument("--connectors", choices=["auto", "shared", "separate"], default="auto",
                   help="whether the paths of a channel share a connector, or each has its own (default: by the board)")
    p.add_argument("--start", type=float, help="first frequency in Hz (default: 300e6, within the board's range)")
    p.add_argument("--stop", type=float, help="last frequency in Hz (default: 3800e6, within the board's range)")
    p.add_argument("--step", type=float, default=25e6, help="frequency step in Hz. At most 1/4 of the ripple period of "
                                                            "the cable, 140 MHz for 0.7 m (default: 25e6)")
    p.add_argument("--settings", help="JSON file with measurement settings to override, e.g. {\"rx_gain\": 20}")
    p.add_argument("-d", "--device", default="",
                   help="device filter for the lime tools (default: the only connected device)")
    p.add_argument("--bindir", help="directory of the lime CLI tools (default: $LIMESUITENG_BIN or PATH)")
    p.add_argument("--station", help="station config JSON: instruments, fixture, path losses")
    p.add_argument("--siggen", help="signal generator: 'manual' or a SCPI resource. Overrides the station config")
    p.add_argument("--specan", help="spectrum analyzer: 'manual' or a SCPI resource. Overrides the station config")
    p.add_argument("--fixture", choices=["manual", "none"], help="cable connections: by the operator, or permanently "
                                                                 "wired. Overrides the station config")
    p.add_argument("-l", "--log", help="lime tools log level (error, warning, info, verbose, debug)")
    p.add_argument("-v", "--verbose", action="store_true", help="print the tool commands, output and SCPI traffic")

    fit = commands.add_parser("fit", help="fit the curves again to the points in the file")
    fit.set_defaults(run=command_fit)
    fit.add_argument("file", help="JSON file written by measure, it is updated")
    export = commands.add_parser("export", help="print the curves as C++ code for the board's descriptor")
    export.set_defaults(run=command_export)
    export.add_argument("files", nargs="+", help="JSON files written by measure, of boards of the same type")
    export.add_argument("--port", type=str.upper, help="only this port, e.g. RX_A (default: all)")
    for command in (p, fit, export):
        command.add_argument("--order", type=int, choices=range(1, 21), metavar="1-20",
                             help="polynomial order of the curves (default: chosen by cross-validation)")

    for name, run, text in (("compare", command_compare, "show the best path by frequency, and rank the paths"),
                            ("select", command_select, "print the name of the best path")):
        p = commands.add_parser(name, help=text)
        p.set_defaults(run=run)
        p.add_argument("file", help="JSON file written by measure")
        if name == "compare":
            p.add_argument("--at", type=float, nargs="+", default=[], metavar="HZ",
                           help="frequencies to rank the paths at")
        else:
            p.add_argument("frequency", type=float, help="frequency in Hz")
        p.add_argument("--port", type=str.upper, help="RX_A, TX_A, RX_B... (default: the Rx port)")
        p.add_argument("--metric", choices=["gain", "snr"], default="gain",
                       help="gain: the signal level. snr: the signal to noise ratio, only for Rx measured with "
                            "the instruments method (default: %(default)s)")

    args = parser.parse_args()
    if args.command == "measure" and not set(args.directions) <= {"rx", "tx"}:
        parser.error("--directions takes a list of: rx, tx")
    if args.command == "measure" and args.step <= 0:
        parser.error("--step must be positive")
    try:
        return args.run(args)
    except (ToolError, ValueError, OSError) as e:
        print("ERROR: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())

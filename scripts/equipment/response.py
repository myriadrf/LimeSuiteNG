"""Frequency response curves of antenna paths: approximation, comparison and selection.

A path's response in dB is approximated by a Chebyshev polynomial of the logarithm of the frequency:

    x = 2 * ln(f / f_min) / ln(f_max / f_min) - 1        (f_min, f_max: the curve's domain)
    response(f) = c0 * T0(x) + c1 * T1(x) + ... + cN * TN(x)

It is only valid within the curve's coverage, the frequencies where the path was really measured.

Reflections between a path and what is connected to it (the far end of a cable, an antenna) add ripple,
|1 - G1 * G2 * exp(j * 2 * pi * f / period)| ** -2, that is different for each path, because their reflections G are
different. Its average in dB over a period is zero, so a
curve that is too smooth to follow the ripple shows the response without it. For that the frequency steps have to be
a few times shorter than the period, and the fit must not mistake the ripple for the response: the polynomial order
and the errors are found by leaving out blocks of BLOCK_HZ, not single points, which their neighbours would predict.

All the paths of a set are fitted at the same frequencies with the same order. The fit is linear, so whatever is
common to the paths (e.g. the response of the signal source) distorts their curves equally and cancels when they are
compared.
"""

import numpy as np
from numpy.polynomial import chebyshev

MIN_POINTS = 5  # a path with fewer usable points gets no curve
BLOCK_HZ = 150e6  # at least a ripple period, which is 150 MHz for 0.7 m of cable


def _scale(frequencies, domain):
    return 2 * np.log(np.asarray(frequencies, dtype=float) / domain[0]) / np.log(domain[1] / domain[0]) - 1


class ResponseCurve:
    def __init__(self, coefficients, domain, coverage, ripple_db, jackknife):
        self.coefficients = [float(c) for c in coefficients]
        self.domain = (float(domain[0]), float(domain[1]))
        self.coverage = (float(coverage[0]), float(coverage[1]))
        self.ripple_db = float(ripple_db)  # RMS distance of the measured points from the curve
        # the coefficients fitted without each of the blocks of frequencies, to estimate the curve's error
        self.jackknife = np.asarray(jackknife, dtype=float)

    def __call__(self, frequency_hz):
        """Response in dB. NaN outside of the coverage, a polynomial must not be extrapolated."""
        f = np.asarray(frequency_hz, dtype=float)
        # the tolerance only absorbs rounding at the ends
        covered = (f >= self.coverage[0] * (1 - 1e-9)) & (f <= self.coverage[1] * (1 + 1e-9))
        safe = np.where(covered, f, self.coverage[0])
        return np.where(covered, chebyshev.chebval(_scale(safe, self.domain), self.coefficients), np.nan)

    def replicas(self, frequency_hz):
        """Responses at one frequency of the curves fitted without each of the blocks."""
        return chebyshev.chebval(_scale(frequency_hz, self.domain), self.jackknife.T)

    def to_dict(self):
        return {"coefficients": self.coefficients, "domain_hz": self.domain, "coverage_hz": self.coverage,
                "ripple_db": self.ripple_db, "jackknife": self.jackknife.tolist()}

    @classmethod
    def from_dict(cls, data):
        return cls(data["coefficients"], data["domain_hz"], data["coverage_hz"], data["ripple_db"], data["jackknife"])


def _order_limit(points):
    # higher orders oscillate between equally spaced points
    return min(int(2 * np.sqrt(points)), points - 3)


def _fit(x, y, order):
    return np.linalg.lstsq(chebyshev.chebvander(x, order), y, rcond=None)[0]


def _blocks(frequencies):
    """Numbers the frequencies by the BLOCK_HZ wide block they are in. Points further apart get one each."""
    numbers = np.zeros(len(frequencies), dtype=int)
    start = frequencies[0]
    for i, frequency in enumerate(frequencies):
        new = frequency - start >= BLOCK_HZ
        numbers[i] = (numbers[i - 1] if i else 0) + new
        start = frequency if new else start
    return numbers


class ResponseSet:
    """The curves of paths that share a port."""

    def __init__(self, curves):
        self.curves = curves  # path name -> ResponseCurve, None if the path has no usable signal

    @classmethod
    def fit(cls, frequencies, levels, valid, order=None):
        """levels, valid: path name -> list, one entry per frequency. An invalid level is an upper limit: the
        signal was lost in the noise. Invalid points at the ends limit the coverage, the ones between valid points
        are kept, so that the curve still goes down there. order: polynomial order, None to choose it."""
        frequencies = np.asarray(frequencies, dtype=float)
        if len(frequencies) < MIN_POINTS or np.any(np.diff(frequencies) <= 0):
            raise ValueError("at least %d increasing frequencies are needed" % MIN_POINTS)
        domain = (frequencies[0], frequencies[-1])
        x = _scale(frequencies, domain)
        blocks = _blocks(frequencies)
        count = blocks[-1] + 1
        # without the first or the last block the curve would be extrapolated there, that error says nothing. The same
        # blocks for all the paths, so that their errors can be compared.
        inner_blocks = range(1, count - 1)
        used = {}  # path name -> its points, True or False for each frequency
        for name in levels:
            indexes = np.flatnonzero(valid[name])
            if len(indexes) >= MIN_POINTS:
                used[name] = (np.arange(len(frequencies)) >= indexes[0]) & (np.arange(len(frequencies)) <= indexes[-1])
        levels = {name: np.asarray(levels[name], dtype=float) for name in levels}

        def fit_path(name, path_order, without=None):
            """without: number of the block to leave out"""
            points = used[name] & (blocks != without) if without is not None else used[name]
            # the order stays the same when a block is left out
            smallest = min(np.sum(used[name] & (blocks != b)) for b in range(count))
            return _fit(x[points], levels[name][points], max(min(path_order, _order_limit(smallest)), 1))

        def order_error(candidate):
            # how well the left out blocks are predicted. Judged by the differences between the paths, what is common
            # to them does not matter.
            missed = np.full((len(used), len(frequencies)), np.nan)
            for row, name in zip(missed, used):
                inside = np.unique(blocks[used[name]])[1:-1]  # the first and the last one would be extrapolated
                for block in inside:
                    points = used[name] & (blocks == block)
                    row[points] = levels[name][points] - chebyshev.chebval(x[points], fit_path(name, candidate, block))
            squares = np.array([(a - b) ** 2 for i, a in enumerate(missed) for b in missed[i + 1:]] or missed ** 2)
            if np.all(np.isnan(squares)):  # no overlap
                squares = missed ** 2
            return np.nanmean(squares) if not np.all(np.isnan(squares)) else 0.0

        if order is None and used:
            candidates = range(1, max(_order_limit(max(np.sum(p) for p in used.values())), 1) + 1)
            errors = [order_error(n) for n in candidates]
            order = candidates[int(np.argmin(errors))]

        curves = {}
        for name in levels:
            if name not in used:
                curves[name] = None
                continue
            points = used[name]
            coefficients = fit_path(name, order)
            residuals = levels[name][points] - chebyshev.chebval(x[points], coefficients)
            curves[name] = ResponseCurve(coefficients, domain, (frequencies[points][0], frequencies[points][-1]),
                                         np.sqrt(np.mean(residuals ** 2)),
                                         [fit_path(name, order, block) for block in inner_blocks])
        return cls(curves)

    def compare(self, frequency_hz):
        """Returns [(path name, response in dB)] of the paths covering the frequency, the best one first."""
        levels = [(name, float(curve(frequency_hz))) for name, curve in self.curves.items() if curve]
        return sorted((entry for entry in levels if not np.isnan(entry[1])), key=lambda entry: -entry[1])

    def error_between(self, a, b, frequency_hz):
        """Standard error in dB of the difference of two paths' curves at a frequency."""
        differences = self.curves[a].replicas(frequency_hz) - self.curves[b].replicas(frequency_hz)
        return float(np.sqrt((len(differences) - 1) * np.var(differences)))

    def best_ranges(self, points=4000):
        """Returns [(start Hz, stop Hz, path name)], the best path over the whole measured range."""
        curves = [(name, curve) for name, curve in self.curves.items() if curve]
        if not curves:
            return []
        start = min(c.coverage[0] for _, c in curves)
        stop = max(c.coverage[1] for _, c in curves)
        grid = np.geomspace(start, stop, points)
        levels = np.array([curve(grid) for _, curve in curves])
        levels = np.where(np.isnan(levels), -np.inf, levels)
        best = np.where(np.isfinite(levels.max(axis=0)), levels.argmax(axis=0), -1)
        edges = [0] + [int(i) + 1 for i in np.flatnonzero(np.diff(best))] + [points - 1]
        return [(float(grid[a]), float(grid[b]), curves[best[a]][0]) for a, b in zip(edges, edges[1:]) if best[a] >= 0]

    def to_dict(self):
        return {"curves": {name: curve.to_dict() if curve else None for name, curve in self.curves.items()}}

    @classmethod
    def from_dict(cls, data):
        return cls({name: ResponseCurve.from_dict(c) if c else None for name, c in data["curves"].items()})


def separate_loopback(levels, weights):
    """Splits levels measured through every combination of an Rx and a Tx path at one frequency, level[rx][tx] in
    dB, into the contributions of the paths: level[rx][tx] = rx_db[rx] + tx_db[tx].

    weights[rx][tx]: the inverse of a level's expected error, 0 if the signal was lost in the noise and the level is
    an upper limit.

    Only the differences between the Rx paths, and between the Tx paths, are known, so each path's level is given as
    measured through the best path of the other direction (that one is never lost, so the level does not jump when
    another path is).
    Returns (rx_db, rx_valid, tx_db, tx_valid, largest residual in dB). An invalid path's level is an upper limit.
    """
    levels = np.asarray(levels, dtype=float)
    weights = np.asarray(weights, dtype=float)
    valid = weights > 0
    rx_count, tx_count = levels.shape
    rx_valid, tx_valid = valid.any(axis=1), valid.any(axis=0)
    if valid.any():
        # paths can only be compared if measured combinations link them
        rx_linked = np.zeros(rx_count, dtype=bool)
        rx_linked[np.argmax(rx_valid)] = True
        for _ in range(rx_count + tx_count):
            tx_linked = (valid & rx_linked[:, None]).any(axis=0)
            rx_linked |= (valid & tx_linked[None, :]).any(axis=1)
        if np.any(rx_linked != rx_valid) or np.any(tx_linked != tx_valid):
            raise ValueError("too few combinations of the Rx and Tx paths have a usable signal")
    else:  # nothing received, all the levels are upper limits
        valid = np.ones_like(valid)
        weights = np.ones_like(weights)

    rows, values, scale = [], [], []
    for r, t in zip(*np.nonzero(valid)):
        row = np.zeros(rx_count + tx_count)
        row[r] = row[rx_count + t] = 1
        rows.append(row)
        values.append(levels[r, t])
        scale.append(weights[r, t])
    rows, values, scale = np.array(rows), np.array(values), np.array(scale)
    solution = np.linalg.lstsq(rows * scale[:, None], values * scale, rcond=None)[0]
    residual = float(np.max(np.abs(rows @ solution - values)))
    rx_db, tx_db = solution[:rx_count], solution[rx_count:]
    rx_solved, tx_solved = valid.any(axis=1), valid.any(axis=0)
    common = np.max(tx_db[tx_solved])
    rx_db, tx_db = rx_db + common, tx_db - common
    for r in np.flatnonzero(~rx_solved):
        rx_db[r] = np.min(levels[r, tx_solved] - tx_db[tx_solved])
    for t in np.flatnonzero(~tx_solved):
        tx_db[t] = np.min(levels[rx_solved, t] - rx_db[rx_solved])
    return rx_db, rx_valid, tx_db + np.max(rx_db[rx_solved]), tx_valid, residual

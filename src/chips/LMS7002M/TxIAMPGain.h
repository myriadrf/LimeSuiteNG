#ifndef LIME_LMS7002M_TXIAMPGAIN_H
#define LIME_LMS7002M_TXIAMPGAIN_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

/// @file
/// Selection of the CG_IAMP_TBB code that gives a constant Tx baseband amplitude.
///
/// The amplitude follows RSSI = scale * code / bandwidth. The scale is a constant of the filter section (ladder or high
/// band), so it has to be measured only once. The code for any bandwidth of that section can then be calculated.
namespace lime::TxIAMPGain {

constexpr int minCode = 1;
constexpr int maxCode = 63;

/// The RSSI to aim for, approx. -3 dBFS
constexpr double targetRSSI = 47000;

/// Typical scales (RSSI * MHz / code). Only the starting point of the measurement.
constexpr double typicalLadderScale = 68e3;
constexpr double typicalHighBandScale = 347e3;

/// @brief Measures the code that would give the target RSSI.
/// @param startCode The code to start from, the closer it is to the result, the fewer measurements are needed.
/// @param measureRSSI Callable uint32_t(int code), sets the code and returns the RSSI.
/// @return The fractional code, or nothing if the RSSI does not respond to the code.
template<class MeasureFunction> std::optional<double> MeasureIdealCode(double startCode, MeasureFunction&& measureRSSI)
{
    // The RSSI is proportional to the code only below clipping, and at code 1 it is ~15% above the proportional value.
    // So measure close to the target.
    constexpr double tooLow = 0.75 * targetRSSI;
    constexpr double tooHigh = 1.2 * targetRSSI;

    int code = std::clamp(static_cast<int>(std::lround(startCode)), 2, maxCode);
    for (int i = 0; i < 8; ++i)
    {
        const double rssi = measureRSSI(code);
        int next = code;
        if (rssi > tooHigh)
            next = std::max(code / 2, minCode); // might be clipped, the RSSI does not tell how far to go
        else if (rssi < tooLow) // limit the step, a low RSSI might be mostly noise
            next = std::min(static_cast<int>(std::lround(code * std::min(targetRSSI / std::max(rssi, 1.0), 4.0))), maxCode);

        if (next != code)
        {
            code = next;
            continue;
        }
        if (rssi < targetRSSI / 2) // even the highest code gives little signal
            return std::nullopt;
        return code * targetRSSI / rssi;
    }
    return std::nullopt;
}

/// @brief Rounds to the nearest code, but keeps the current one while it is almost as close.
///
/// Rounding alone would alternate between two codes from one calibration to the next when the ideal code is near the
/// middle between them, as the RSSI changes slightly with noise and temperature.
inline int SelectCode(double idealCode, int currentCode)
{
    if (currentCode >= minCode && currentCode <= maxCode && std::abs(idealCode - currentCode) < 0.75)
        return currentCode;
    return static_cast<int>(std::lround(std::clamp<double>(idealCode, minCode, maxCode)));
}

} // namespace lime::TxIAMPGain

#endif // LIME_LMS7002M_TXIAMPGAIN_H

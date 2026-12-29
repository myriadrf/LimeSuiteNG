#ifndef LIMESUITENG_RFSOCDESCRIPTOR_H
#define LIMESUITENG_RFSOCDESCRIPTOR_H

/**
@file limesuiteng/RFSOCDescriptor.h
@author Lime Microsystems
@brief Defines RF SoC descriptor structure
*/

#include <string>
#include <set>
#include <vector>
#include <unordered_map>

#include "limesuiteng/config.h"
#include "limesuiteng/types.h"

namespace lime {

/// @brief Information about possible gain values.
struct GainValue {
    uint16_t hardwareRegisterValue; ///< The value that is written to the hardware
    float actualGainValue; ///< The actual meaning of the value (in dB)
};

/// @brief Approximated response of an antenna path over the frequency, to compare the paths of the same direction.
/// Measured and fitted with scripts/boards/antenna_response.py.
struct AntennaResponse {
    Range<double> domain; ///< The frequencies (in Hz) that the polynomial's argument is scaled to
    Range<double> coverage; ///< The frequencies (in Hz) where the path was measured, the curve is valid only there
    std::vector<double> coefficients; ///< Chebyshev polynomial of the frequency's logarithm, c0 * T0(x) + c1 * T1(x) + ...

    /// @brief Calculates the response at the given frequency.
    /// @param frequency_Hz The frequency.
    /// @return The response in dB, relative to an unspecified level that is common to the paths of the same direction.
    /// NaN outside of the coverage.
    LIME_API double Evaluate(double frequency_Hz) const;
};

/// @brief General information about the Radio-Frequency System-on-Chip (RFSoC).
struct RFSOCDescriptor {
    std::string name; ///< The name of the system
    uint8_t channelCount; ///< The available channel count of the system
    std::unordered_map<TRXDir, std::vector<std::string>> pathNames; ///< The available antenna names

    Range<double> frequencyRange; ///< Deliverable frequency capabilities of the device
    Range<double> samplingRateRange; ///< Sampling rate capabilities of the device

    std::unordered_map<TRXDir, std::unordered_map<std::string, Range<double>>> antennaRange; ///< Antenna recommended bandwidths
    /// Measured antenna responses, empty if the board was not measured
    std::unordered_map<TRXDir, std::unordered_map<std::string, AntennaResponse>> antennaResponse;
    std::unordered_map<TRXDir, Range<double>> lowPassFilterRange; ///< The ranges of the low pass filter

    std::unordered_map<TRXDir, std::set<eGainTypes>> gains; ///< The types of gains available
    std::unordered_map<TRXDir, std::unordered_map<eGainTypes, Range<double>>> gainRange; ///< The available ranges of each gain
    std::unordered_map<TRXDir, std::unordered_map<eGainTypes, std::vector<GainValue>>> gainValues; ///< The possible gain values

    /// @brief Finds the best antenna path for a frequency.
    ///
    /// The path with the strongest response, if any response is known at the frequency. Otherwise a path whose
    /// recommended range has the frequency, the narrowest one, or else the path whose range is the closest.
    /// @param dir The direction of the path.
    /// @param frequency_Hz The center frequency.
    /// @return The index of the path in pathNames, or -1 if nothing is known about the paths' frequencies.
    LIME_API int SelectAntenna(TRXDir dir, double frequency_Hz) const;
};

} // namespace lime

#endif

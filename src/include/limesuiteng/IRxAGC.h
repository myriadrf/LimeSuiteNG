#ifndef LIMESUITENG_IRXAGC_H
#define LIMESUITENG_IRXAGC_H

#include "limesuiteng/OpStatus.h"

#include <chrono>
#include <cstdint>
#include <string_view>

namespace lime {

/// @brief Automatic gain control of the Rx channels, run by the device while it streams.
///
/// The device measures the highest I or Q value of the ADC samples in each window. That includes the DC offset, calibrate the
/// Rx for the gain to follow weak signals. A peak at or above the high level lowers
/// the gain right away, peaks that stay below the low level for the decay time raise it, each time towards the target level.
/// The gain set with SDRDevice::SetGain() is where the AGC starts from. While the AGC of a channel is on, setting and
/// getting that gain does not affect or show the actual one, it applies again when the AGC is turned off.
class IRxAGC
{
  public:
    static constexpr std::string_view DeviceTreeClass{ "RxAGC" };

    virtual ~IRxAGC() = default;

    /// Common to all channels. Levels are of the peak, in whole dB relative to the ADC's full scale.
    struct Config {
        int targetLevel_dBFS{ -6 }; ///< Between the low and the high level.
        int highLevel_dBFS{ -3 }; ///< At most -1.
        int lowLevel_dBFS{ -12 };
        int minGain_dB{ -12 }; ///< Limits of the gain that the AGC controls (Status::gain_dB).
        int maxGain_dB{ 49 };
        std::chrono::microseconds window{ 200 }; ///< Measurement window. Has to be long enough to contain the signal's peaks.
        std::chrono::microseconds settleTime{ 20 }; ///< Not measured after a gain change.
        std::chrono::microseconds decayTime{ 50000 }; ///< Rounded down to whole windows, at least one.
    };

    /// @brief Changes the settings, also of the channels whose AGC is on now.
    /// @return OpStatus::InvalidValue if the device does not accept them, nothing is changed then.
    virtual OpStatus Configure(const Config& config) = 0;

    /// @brief Turns the AGC of an Rx channel on or off.
    /// @return OpStatus::NotSupported if the device's firmware does not have it.
    virtual OpStatus Enable(uint8_t channel, bool enable) = 0;

    struct Status {
        bool enabled{ false };
        int gain_dB{ 0 }; ///< Gain now, of the stages that the AGC controls. Valid if enabled, like the values below.
        double peak_dBFS{ 0 }; ///< Peak of the last window, -infinity if nothing was measured.
        uint32_t gainChanges{ 0 }; ///< Since the AGC was turned on.
        uint32_t overloads{ 0 }; ///< Windows with clipped samples, since the AGC was turned on.
    };
    virtual OpStatus GetStatus(uint8_t channel, Status& status) = 0;
};

} // namespace lime

#endif

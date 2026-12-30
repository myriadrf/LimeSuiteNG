#ifndef LIME_LIMESDR_MICRO_NCO_H
#define LIME_LIMESDR_MICRO_NCO_H

#include <array>
#include <cstdint>
#include <functional>
#include <optional>

#include "limesuiteng/INCO.h"
#include "limesuiteng/OpStatus.h"
#include "limesuiteng/types.h"

namespace lime {

/// @brief NCO of a VSPA channel: shifts the spectrum at the ADC/DAC rate, Rx before the decimation, Tx after the
/// interpolation. The VSPA has a single frequency word, the presets are kept on the host. Frequencies are signed, positive
/// shifts the spectrum up in both directions.
///
/// The VSPA derives the mixer's phase from the samples' timestamps, a phase offset is not supported.
class LimeSDR_Micro_NCO : public INCO
{
  public:
    /// The hardware, looked up on every call: it stays valid when the VSPA firmware is reloaded
    struct Access {
        /// @return the channel's frequency word (fraction of the converter rate * 2^32), nullopt if the loaded firmware has no NCO
        std::function<std::optional<int32_t>()> read;
        std::function<OpStatus(int32_t)> write;
        std::function<double()> converterRate; ///< ADC/DAC sample rate in Hz
    };

    LimeSDR_Micro_NCO(TRXDir dir, Access access);

    /// @return Whether the loaded VSPA firmware has the NCO
    bool IsAvailable() const { return mAccess.read().has_value(); }
    /// @brief Turns the NCO off and clears the presets
    OpStatus Reset();
    /// @brief Takes over the frequency that the VSPA uses already, set by another process. Done on the first use of the NCO,
    /// has to be called before the converter rate changes.
    void Load();
    /// @brief Restores the frequency after the converter rate has changed. Turns the NCO off if the rate is now too low.
    OpStatus OnConverterRateChanged();

    TRXDir GetDirection() const override { return mDir; }
    OpStatus Enable(bool enable) override;
    TriState IsEnabled() override;
    uint8_t GetPresetCount() const override { return mPresets.size(); }
    OpStatus SelectPreset(uint8_t index) override;
    uint8_t GetSelectedPreset() override { return mSelected; }
    Range<double> GetFrequencyRange() override;
    OpStatus SetFrequency(uint8_t index, double frequency_Hz) override;
    double GetFrequency(uint8_t index) override;
    /// @return NotSupported unless phase_deg is 0
    OpStatus SetPhaseOffset(uint8_t index, double phase_deg) override;
    double GetPhaseOffset(uint8_t index) override { return 0; }

  private:
    /// @brief Writes the state into the VSPA
    OpStatus Apply(bool enabled, double frequency_Hz);

    const TRXDir mDir;
    const Access mAccess;
    std::array<double, 16> mPresets{}; ///< Hz
    uint8_t mSelected{ 0 };
    bool mEnabled{ false };
    bool mLoaded{ false };
};

} // namespace lime

#endif // LIME_LIMESDR_MICRO_NCO_H

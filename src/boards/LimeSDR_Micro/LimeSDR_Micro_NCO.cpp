#include "LimeSDR_Micro_NCO.h"

#include <cmath>
#include <utility>

#include "limesuiteng/Logger.h"
#include "limesuiteng/ToString.h"

namespace lime {

static constexpr double fullTurn = 4294967296.0; // 2^32

LimeSDR_Micro_NCO::LimeSDR_Micro_NCO(TRXDir dir, Access access)
    : mDir(dir)
    , mAccess(std::move(access))
{
}

void LimeSDR_Micro_NCO::Load()
{
    if (mLoaded)
        return;
    const std::optional<int32_t> word = mAccess.read();
    if (!word)
        return;
    mLoaded = true;
    if (*word == 0)
        return;
    mPresets[mSelected] = *word / fullTurn * mAccess.converterRate();
    mEnabled = true;
}

OpStatus LimeSDR_Micro_NCO::Apply(bool enabled, double frequency_Hz)
{
    if (!IsAvailable())
        return enabled && frequency_Hz != 0 ? OpStatus::NotSupported : OpStatus::Success;
    if (!enabled || frequency_Hz == 0)
        return mAccess.write(0);

    const double rate = mAccess.converterRate();
    if (!(std::abs(frequency_Hz) <= rate / 2)) // also when the rate is unknown (0) or the frequency is NaN
        return OpStatus::OutOfRange;
    // +rate/2 wraps to -2^31, which is the same frequency
    return mAccess.write(static_cast<int32_t>(static_cast<uint32_t>(std::llround(frequency_Hz / rate * fullTurn))));
}

OpStatus LimeSDR_Micro_NCO::Reset()
{
    mPresets.fill(0);
    mSelected = 0;
    mEnabled = false;
    mLoaded = true;
    return Apply(false, 0);
}

OpStatus LimeSDR_Micro_NCO::OnConverterRateChanged()
{
    if (!mEnabled)
        return OpStatus::Success;
    OpStatus status = Apply(true, mPresets[mSelected]);
    if (status != OpStatus::OutOfRange)
        return status;
    lime::warning("%s NCO turned off: %g Hz is out of range at the new sample rate", ToString(mDir).c_str(), mPresets[mSelected]);
    return Enable(false);
}

OpStatus LimeSDR_Micro_NCO::Enable(bool enable)
{
    Load();
    OpStatus status = Apply(enable, mPresets[mSelected]);
    if (status == OpStatus::Success)
        mEnabled = enable;
    return status;
}

TriState LimeSDR_Micro_NCO::IsEnabled()
{
    Load();
    return mEnabled ? TriState::Enabled : TriState::Disabled;
}

OpStatus LimeSDR_Micro_NCO::SelectPreset(uint8_t index)
{
    if (index >= mPresets.size())
        return OpStatus::OutOfRange;
    Load();
    OpStatus status = Apply(mEnabled, mPresets[index]);
    if (status == OpStatus::Success)
        mSelected = index;
    return status;
}

Range<double> LimeSDR_Micro_NCO::GetFrequencyRange()
{
    const double limit = mAccess.converterRate() / 2;
    return Range<double>(-limit, limit, 0);
}

OpStatus LimeSDR_Micro_NCO::SetFrequency(uint8_t index, double frequency_Hz)
{
    if (index >= mPresets.size())
        return OpStatus::OutOfRange;
    Load();
    if (index == mSelected)
    {
        OpStatus status = Apply(mEnabled, frequency_Hz);
        if (status != OpStatus::Success)
            return status;
    }
    mPresets[index] = frequency_Hz;
    return OpStatus::Success;
}

double LimeSDR_Micro_NCO::GetFrequency(uint8_t index)
{
    if (index >= mPresets.size())
        return 0;
    Load();
    return mPresets[index];
}

OpStatus LimeSDR_Micro_NCO::SetPhaseOffset(uint8_t index, double phase_deg)
{
    if (index >= mPresets.size())
        return OpStatus::OutOfRange;
    return phase_deg == 0 ? OpStatus::Success : OpStatus::NotSupported;
}

} // namespace lime

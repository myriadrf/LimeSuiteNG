#include "RxAGC_LA9310.h"

#include "LA9310_FW_Impl.h"
#include "limesuiteng/Logger.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace lime {

RxAGC_LA9310::RxAGC_LA9310(std::shared_ptr<LA9310_FW_Impl> fw, std::function<bool()> isTDD)
    : fw(fw)
    , mIsTDD(std::move(isTDD))
{
}

rx_agc_config_payload RxAGC_LA9310::ToPayload(const Config& config)
{
    // out of range values stay out of the range that the firmware accepts
    const auto toMicroseconds = [](std::chrono::microseconds time) {
        return static_cast<uint32_t>(std::clamp<int64_t>(time.count(), 0, std::numeric_limits<uint32_t>::max()));
    };
    rx_agc_config_payload payload{};
    payload.target_dbfs = config.targetLevel_dBFS;
    payload.high_dbfs = config.highLevel_dBFS;
    payload.low_dbfs = config.lowLevel_dBFS;
    payload.gain_min_db = config.minGain_dB;
    payload.gain_max_db = config.maxGain_dB;
    payload.window_us = toMicroseconds(config.window);
    payload.settle_us = toMicroseconds(config.settleTime);
    payload.decay_windows = std::max(1u, toMicroseconds(config.decayTime) / std::max(1u, payload.window_us));
    return payload;
}

OpStatus RxAGC_LA9310::GetCurrentConfig(rx_agc_config_payload& config)
{
    rx_agc_status_payload status{};
    const OpStatus result = fw->GetRxAGCStatus(status);
    if (result != OpStatus::Success)
        return result;
    // the window is 0 if the AGC was not used since the firmware started
    config = mConfig.has_value() || status.config.window_us == 0 ? ToPayload(mConfig.value_or(Config())) : status.config;
    config.channels = status.config.channels;
    config.tx_hold = mIsTDD();
    return OpStatus::Success;
}

OpStatus RxAGC_LA9310::Send(const rx_agc_config_payload& config)
{
    rx_agc_status_payload status{};
    const OpStatus result = fw->ConfigureRxAGC(config, status);
    return result == OpStatus::Success ? result : ReportError(result, "LA9310 M4: failed to configure the Rx AGC");
}

OpStatus RxAGC_LA9310::Configure(const Config& config)
{
    rx_agc_config_payload payload{};
    OpStatus result = GetCurrentConfig(payload);
    if (result != OpStatus::Success)
        return result;

    const uint32_t channels = payload.channels;
    const uint32_t txHold = payload.tx_hold;
    payload = ToPayload(config);
    payload.channels = channels;
    payload.tx_hold = txHold;
    const bool valid = config.highLevel_dBFS <= -1 && config.targetLevel_dBFS < config.highLevel_dBFS &&
                       config.lowLevel_dBFS < config.targetLevel_dBFS && config.lowLevel_dBFS >= RX_AGC_PEAK_MIN_DBFS &&
                       config.minGain_dB >= RX_AGC_GAIN_MIN_DB && config.minGain_dB <= config.maxGain_dB &&
                       config.maxGain_dB <= RX_AGC_GAIN_MAX_DB && payload.window_us >= RX_AGC_WINDOW_MIN_US &&
                       payload.window_us <= RX_AGC_WINDOW_MAX_US && payload.settle_us <= RX_AGC_SETTLE_MAX_US;
    if (!valid) // the firmware checks them only when it turns the AGC on
        return ReportError(OpStatus::InvalidValue, "Rx AGC: invalid settings");

    if (channels != 0)
    {
        result = Send(payload);
        if (result != OpStatus::Success)
            return result;
    }
    mConfig = config;
    return OpStatus::Success;
}

OpStatus RxAGC_LA9310::Enable(uint8_t channel, bool enable)
{
    if (channel >= RX_AGC_CHANNEL_COUNT)
        return ReportError(OpStatus::InvalidValue, "Rx AGC: invalid channel %i", channel);
    rx_agc_config_payload payload{};
    const OpStatus result = GetCurrentConfig(payload);
    if (result != OpStatus::Success)
        return result;
    const uint32_t channels = enable ? payload.channels | (1u << channel) : payload.channels & ~(1u << channel);
    if (channels == payload.channels)
        return OpStatus::Success; // Configure() and SetTxHold() have already applied the settings
    payload.channels = channels;
    return Send(payload);
}

OpStatus RxAGC_LA9310::GetStatus(uint8_t channel, Status& status)
{
    if (channel >= RX_AGC_CHANNEL_COUNT)
        return ReportError(OpStatus::InvalidValue, "Rx AGC: invalid channel %i", channel);
    rx_agc_status_payload payload{};
    const OpStatus result = fw->GetRxAGCStatus(payload);
    if (result != OpStatus::Success)
        return result;

    const rx_agc_channel_status_payload& ch = payload.channel[channel];
    status = Status{};
    status.enabled = (payload.config.channels >> channel) & 1;
    status.gain_dB = ch.gain_db;
    status.peak_dBFS = 20 * std::log10(ch.peak / 32768.0);
    status.gainChanges = ch.gain_changes;
    status.overloads = ch.overloads;
    return OpStatus::Success;
}

OpStatus RxAGC_LA9310::DisableAll()
{
    rx_agc_status_payload status{};
    const OpStatus result = fw->GetRxAGCStatus(status);
    if (result == OpStatus::NotSupported || (result == OpStatus::Success && status.config.channels == 0))
        return OpStatus::Success;
    if (result != OpStatus::Success)
        return result;
    return Send(rx_agc_config_payload{});
}

OpStatus RxAGC_LA9310::SetTxHold(bool hold)
{
    rx_agc_status_payload status{};
    const OpStatus result = fw->GetRxAGCStatus(status);
    if (result == OpStatus::NotSupported)
        return OpStatus::Success;
    if (result != OpStatus::Success || status.config.channels == 0 || (status.config.tx_hold != 0) == hold)
        return result;
    status.config.tx_hold = hold;
    return Send(status.config);
}

RxAGC_LA9310::Pause::Pause(RxAGC_LA9310& agc)
    : agc(agc)
{
    rx_agc_status_payload status{};
    if (agc.fw->GetRxAGCStatus(status) != OpStatus::Success || status.config.channels == 0)
        return;
    if (agc.Send(rx_agc_config_payload{}) == OpStatus::Success)
        config = status.config;
}

RxAGC_LA9310::Pause::~Pause()
{
    if (config.channels != 0)
        agc.Send(config);
}

} // namespace lime

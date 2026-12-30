#include "IQStreamer.h"

#include "limesuiteng/IOversampler.h"
#include "limesuiteng/IDCCorrector.h"
#include "limesuiteng/IQuadratureErrorCorrector.h"
#include "limesuiteng/IToneGenerator.h"
#include "interface/IRFTiming.h"
#include "chips/LA9310/vspa/VSPA_mailbox.h"
#include "chips/LA9310/LA9310.h"
#include "chips/LA9310/firmware/LA9310_FW_Impl.h"
#include "chips/LA9310/firmware/IQStreamer_DMA.h"
#include "chips/LA9310/firmware/vspa_memorymap.h"
#include "chips/LA9310/firmware/iqplayer_commands.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "utilities/OversampleRatio.h"

#include "chips/LA9310/firmware/la9310_host_if.h"

#include "iqstream_signals.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <chrono>
#include <iterator>
#include <string_view>
#include <string.h>
#include <thread>

#ifndef M_PI // Windows
    #define M_PI 3.1415926535897932384626433832
#endif

using namespace std;

static const uint32_t vspa_cpu_id = 0;
static const uint32_t vspa_mbox_id = 0;

#define VSPA_CCSR 0x1000000

namespace lime {

/// @brief Sends a command to VSPA and checks the returned result code
/// @param response_out output for the mailbox value
static OpStatus VSPACommand(VSPA_mailbox* mailbox, mbox_opc_e opcode, uint32_t loword, uint64_t* response_out = nullptr)
{
    if (!mailbox)
        return OpStatus::NotImplemented;

    const uint32_t hiword = opcode << 24;
    uint64_t response = 0;
    OpStatus status = mailbox->Message(vspa_cpu_id, vspa_mbox_id, (uint64_t(hiword) << 32) | loword, &response);
    if (status != OpStatus::Success)
        return status;

    // VSPA lime_Result codes match OpStatus values
    const OpStatus result = static_cast<OpStatus>(static_cast<int32_t>(response & 0xFFFFFFFF));
    if (result != OpStatus::Success)
        return result;

    if (response_out)
        *response_out = response;
    return OpStatus::Success;
}

LA9310_IQStreamer::LA9310_IQStreamer(std::shared_ptr<LA9310_FW_Impl> fw)
    : fw(fw)
    , tdd_control(nullptr)
    , vspa_ccsr(nullptr)
    , vspa_mailbox(nullptr)
    , rx_qec_params(nullptr)
    , tx_qec_params(nullptr)
    , rx_channel_configs(nullptr)
    , tx_channel_configs(nullptr)
    , stream_origin(nullptr)
    , host_config(nullptr)
    , rxPipeCount(0)
    , txPipeCount(0)
    , rxChannelCount(0)
    , txChannelCount(0)
    , maxDecimationPow2(0)
    , maxInterpolationPow2(0)
    , timestampDelaySupported(false)
    , halfDuplexSupported(false)
    , txDDRMaxChannels(1)
{
    if (!fw->IsVSPAFirmwareLoaded())
        return;

    vspa_mailbox = fw->mailbox;

    vspa_ccsr = reinterpret_cast<volatile vspa_regs*>(uint64_t(fw->pcie->GetBar(LA9310_BAR0).vaddr) + VSPA_CCSR);
    // optional, older firmware does not provide its configuration
    const volatile uint32_t* fw_info_word = reinterpret_cast<const volatile uint32_t*>(fw->GetVSPAHIF(VSPA_MMAP_FW_INFO));
    if (fw_info_word)
    {
        const uint32_t word = *fw_info_word; // a single 32-bit read over PCIe, then decode the bitfields locally
        fw_config_t info;
        std::memcpy(&info, &word, sizeof(info));
        maxDecimationPow2 = info.max_decimation_exponent;
        maxInterpolationPow2 = info.max_interpolation_exponent;
        rxPipeCount = info.rx_pipe_count;
        txPipeCount = info.tx_pipe_count;
        rxChannelCount = info.rx_channel_count;
        txChannelCount = info.tx_channel_count;
        timestampDelaySupported = info.channel_delay;
        halfDuplexSupported = info.half_duplex;
        rxPacked12 = info.rx_packed12;
        rxDCTrackingSupported = info.rx_dc_tracking;
        pipeConfigSupported = info.pipe_config;
        ncoSupported = info.nco;
        txIdleZero = info.tx_idle_zero;
        txDDRMaxChannels = std::max<uint8_t>(1, info.tx_ddr_max_channels);
    }

    // Host DMA interfaces of the pipes. Firmware with per pipe arrays no longer publishes the per lane entries.
    volatile vspa_dma_hif_t* rx_hdma = reinterpret_cast<volatile vspa_dma_hif_t*>(fw->GetVSPAHIF(VSPA_PIPE_RX_DMA_ARRAY));
    volatile dma_tcd_fifo_t* rx_outputs = reinterpret_cast<volatile dma_tcd_fifo_t*>(fw->GetVSPAHIF(VSPA_PIPE_RX_OUTPUT_ARRAY));
    for (uint32_t i = 0; i < std::size(rx_dma); ++i)
    {
        volatile vspa_dma_hif_t* ptr = nullptr;
        volatile dma_tcd_fifo_t* output_blocks = nullptr;
        if (rx_hdma)
        {
            if (i >= rxPipeCount)
                break;
            ptr = &rx_hdma[i];
            output_blocks = rx_outputs ? &rx_outputs[i] : nullptr;
        }
        else
        {
            ptr = reinterpret_cast<volatile vspa_dma_hif_t*>(fw->GetVSPAHIF(VSPA_MMAP_RXDMA_LANE0 + i));
            // optional, older firmware does not provide output blocks
            output_blocks = reinterpret_cast<volatile dma_tcd_fifo_t*>(fw->GetVSPAHIF(VSPA_MMAP_RXDDR_OUTPUT_LANE0 + i));
        }
        if (ptr)
            rx_dma[i] = std::make_shared<IQStreamer_DMA>(IQStreamer_DMA::DMA_FROM_DEVICE, ptr, vspa_ccsr, fw->pcie, output_blocks);
    }
    volatile vspa_dma_hif_t* tx_hdma = reinterpret_cast<volatile vspa_dma_hif_t*>(fw->GetVSPAHIF(VSPA_PIPE_TX_DMA_ARRAY));
    if (!tx_hdma)
        tx_hdma = reinterpret_cast<volatile vspa_dma_hif_t*>(fw->GetVSPAHIF(VSPA_MMAP_TXDMA_LANE0));
    if (tx_hdma)
        tx_dma = std::make_shared<IQStreamer_DMA>(IQStreamer_DMA::DMA_TO_DEVICE, tx_hdma, vspa_ccsr, fw->pcie);
    tdd_control = reinterpret_cast<volatile tx_tdd_config_t*>(fw->GetVSPAHIF(VSPA_MMAP_TX_TDD_CONFIG));

    if (fw_info_word)
    {

        // optional, older firmware sets QEC through a mailbox command, which is no longer supported
        rx_qec_params = reinterpret_cast<volatile vspa_qec_params_t*>(fw->GetVSPAHIF(VSPA_CHANNEL_RX_QEC_ARRAY));
        tx_qec_params = reinterpret_cast<volatile vspa_qec_params_t*>(fw->GetVSPAHIF(VSPA_CHANNEL_TX_QEC_ARRAY));
        // optional, older firmware sets oversampling through mailbox commands, which are no longer supported
        rx_channel_configs = reinterpret_cast<volatile vspa_channel_config_t*>(fw->GetVSPAHIF(VSPA_CHANNEL_RX_CONFIG_ARRAY));
        tx_channel_configs = reinterpret_cast<volatile vspa_channel_config_t*>(fw->GetVSPAHIF(VSPA_CHANNEL_TX_CONFIG_ARRAY));
    }
    // optional, older firmware does not expose its stream origin
    stream_origin = reinterpret_cast<const volatile uint32_t*>(fw->GetVSPAHIF(VSPA_MMAP_STREAM_ORIGIN));
    // optional, older firmware is given its values through mailbox commands
    host_config = reinterpret_cast<volatile vspa_host_config_t*>(fw->GetVSPAHIF(VSPA_MMAP_HOST_CONFIG));
    pipeConfigSupported = pipeConfigSupported && host_config;
    ncoSupported = ncoSupported && host_config;
}

OpStatus LA9310_IQStreamer::PipelineEnable(uint32_t rxmask, uint32_t txmask, bool enable)
{
    if (!vspa_ccsr)
        return OpStatus::NotImplemented;

    // VSPA has signals for 4 Rx lanes and 1 Tx lane, other mask bits are ignored
    uint32_t flags = 0;
    for (int lane = 0; lane < 4; ++lane)
    {
        if (rxmask & (1 << lane))
            flags |= (enable ? HTV_SIGNAL_RXLANE0_PRIME : HTV_SIGNAL_RXLANE0_ABORT) << lane;
    }
    if (txmask & 0x1)
        flags |= enable ? HTV_SIGNAL_TXLANE0_PRIME : HTV_SIGNAL_TXLANE0_ABORT;
    if (flags == 0)
        return OpStatus::Success;

    HostToVCPU_Flag(flags);

    // VSPA clears the flags after it has primed/aborted the lanes
    const chrono::milliseconds timeout(100);
    const auto t1 = chrono::steady_clock::now();
    while (vspa_ccsr->host_vcpu_flags0 & flags)
    {
        if (chrono::steady_clock::now() - t1 > timeout)
            return OpStatus::Timeout;
    }
    return OpStatus::Success;
}

void LA9310_IQStreamer::HostToVCPU_Flag(uint32_t mask)
{
    vspa_ccsr->host_vcpu_flags0 = mask; // bit writes to flags get OR'ed, can be cleared only by VCPU
}

volatile vspa_pipe_config_t* LA9310_IQStreamer::GetPipeConfig(TRXDir dir, uint32_t pipe) const
{
    if (!pipeConfigSupported)
        return nullptr;
    if (dir == TRXDir::Tx)
        return pipe < std::min<uint32_t>(txPipeCount, 1) ? &host_config->tx_pipe : nullptr;
    return pipe < std::min<uint32_t>(rxPipeCount, VSPA_HOST_CONFIG_RX_PIPES) ? &host_config->rx_pipe[pipe] : nullptr;
}

// VSPA DMEM is accessed in 32-bit words, the config is read and written as a whole one
template<class T> static void UpdatePipeConfig(volatile vspa_pipe_config_t* dest, T&& change)
{
    static_assert(sizeof(vspa_pipe_config_t) == sizeof(uint32_t));
    volatile uint32_t* const ptr = reinterpret_cast<volatile uint32_t*>(dest);
    uint32_t word = *ptr;
    vspa_pipe_config_t value;
    std::memcpy(&value, &word, sizeof(value));
    change(value);
    std::memcpy(&word, &value, sizeof(word));
    *ptr = word;
    (void)*ptr; // read back: the write has reached the VSPA before the pipe is primed through another register
}

/// @brief Selects the VSPA channel streamed on the pipe. VSPA configures the channel's AXIQ FIFO and DMA by itself.
/// The pipe must not be streaming, and has to be primed (PipelineEnable()) after.
OpStatus LA9310_IQStreamer::SetPipelineChannel(lime::TRXDir dir, uint32_t pipe, uint32_t channel)
{
    // older firmware without channel counts in fw_info streams VSPA_TX0 only, and has no Tx channel select
    if (dir == TRXDir::Tx && txChannelCount == 0)
        return channel == VSPA_TX0 ? OpStatus::Success : OpStatus::NotSupported;
    if (dir == TRXDir::Tx && (pipe >= txPipeCount || channel >= txChannelCount))
        return OpStatus::InvalidValue;

    if (pipeConfigSupported)
    {
        // the firmware does not check the values
        volatile vspa_pipe_config_t* config = GetPipeConfig(dir, pipe);
        if (!config || channel >= (dir == TRXDir::Tx ? txChannelCount : rxChannelCount))
            return OpStatus::InvalidValue;
        UpdatePipeConfig(config, [channel](vspa_pipe_config_t& value) { value.channel = channel; });
        return OpStatus::Success;
    }

    const uint32_t loword = (pipe & 0xFF) | ((channel & 0xFF) << 8);
    return VSPACommand(vspa_mailbox.get(), dir == TRXDir::Tx ? MBOX_OPC_TX_CHAN_SELECT : MBOX_OPC_RX_CHAN_SELECT, loword);
}

/// @brief Sets the format of the pipe's samples in host memory. The pipe must not be streaming, and has to be primed after.
OpStatus LA9310_IQStreamer::SetPipelineSampleFormat(lime::TRXDir dir, uint32_t pipe, DataFormat format)
{
    iq_sample_format_e vspa_format;
    switch (format)
    {
    case DataFormat::I16:
        vspa_format = IQ_SAMPLE_FORMAT_I16;
        break;
    case DataFormat::I12:
        vspa_format = IQ_SAMPLE_FORMAT_I12;
        break;
    default:
        return OpStatus::NotSupported;
    }

    if (pipeConfigSupported)
    {
        volatile vspa_pipe_config_t* config = GetPipeConfig(dir, pipe);
        if (!config)
            return OpStatus::InvalidValue;
        UpdatePipeConfig(config, [vspa_format](vspa_pipe_config_t& value) { value.sample_format = vspa_format; });
        return OpStatus::Success;
    }

    uint32_t hiword = MBOX_OPC_SET_SAMPLE_FORMAT << 24;
    uint32_t loword = pipe & 0xFF;
    loword |= (vspa_format & 0xFF) << 8;
    if (dir == TRXDir::Tx)
        loword |= 1 << 16;

    uint64_t value = (uint64_t(hiword) << 32) | loword;
    uint64_t response = 0;
    OpStatus status = fw->mailbox->Message(vspa_cpu_id, vspa_mbox_id, value, &response);
    if (status != OpStatus::Success)
        return status;

    return response == 0 ? OpStatus::Success : OpStatus::Error;
}

// VSPA DMEM is accessed in 32-bit words, the channel config's bitfields are read and written as a whole word
static vspa_channel_config_t ReadChannelConfig(const volatile vspa_channel_config_t* src)
{
    const uint32_t word = *reinterpret_cast<const volatile uint32_t*>(src);
    vspa_channel_config_t value;
    std::memcpy(&value, &word, sizeof(value));
    return value;
}

static void WriteChannelConfig(volatile vspa_channel_config_t* dest, const vspa_channel_config_t& value)
{
    uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    *reinterpret_cast<volatile uint32_t*>(dest) = word;
}

/// @brief Oversampling of a VSPA channel, written directly into the firmware's channel config. Pipes use it as they
/// stream the channel, so it must be set while the channel is not streaming.
class LA9310_Oversampler : public IOversampler
{
  public:
    /// @param config the channel's config in VSPA memory, nullptr if the firmware does not provide it (no oversampling)
    /// @param max_oversample_pow2 largest oversampling the VSPA firmware supports in this direction
    LA9310_Oversampler(volatile vspa_channel_config_t* config, uint8_t max_oversample_pow2)
        : config(config)
        , maxOversamplePow2(config ? max_oversample_pow2 : 0)
    {
    }

    virtual ~LA9310_Oversampler() {}
    OpStatus SetOversample(uint32_t ratio) override
    {
        if (ratio == 0)
            return OpStatus::InvalidValue;
        if (ratio > GetMaxOversample())
            return OpStatus::OutOfRange;
        if (!config)
            return OpStatus::Success; // ratio 1, nothing to configure
        // VSPA firmware can only do power of 2 ratios
        vspa_channel_config_t value = ReadChannelConfig(config);
        value.oversample_exponent = OversampleRatioToPow2(ratio);
        WriteChannelConfig(config, value);
        return OpStatus::Success;
    }
    uint32_t GetOversample() override
    {
        if (!config)
            return 1;
        const uint32_t oversample_pow2 = ReadChannelConfig(config).oversample_exponent;
        return 1u << std::min<uint32_t>(oversample_pow2, maxOversamplePow2);
    }
    uint32_t GetMaxOversample() override { return 1u << maxOversamplePow2; }

  private:
    volatile vspa_channel_config_t* const config;
    const uint8_t maxOversamplePow2;
};

std::shared_ptr<IOversampler> LA9310_IQStreamer::GetOversampler(TRXDir dir, uint32_t channel)
{
    if (!vspa_mailbox)
        return nullptr;
    volatile vspa_channel_config_t* config = nullptr;
    if (dir == TRXDir::Rx && rx_channel_configs && channel < rxChannelCount)
        config = &rx_channel_configs[channel];
    else if (dir == TRXDir::Tx && tx_channel_configs && channel < txChannelCount)
        config = &tx_channel_configs[channel];
    return std::make_shared<LA9310_Oversampler>(config, dir == TRXDir::Rx ? maxDecimationPow2 : maxInterpolationPow2);
}

OpStatus LA9310_IQStreamer::SetConverterClockDivider(bool enabled)
{
    const auto apply = [enabled](volatile vspa_channel_config_t* configs, uint8_t count) {
        for (uint8_t ch = 0; configs && ch < count; ++ch)
        {
            vspa_channel_config_t value = ReadChannelConfig(&configs[ch]);
            value.clock_divider_disabled = enabled ? 0 : 1;
            WriteChannelConfig(&configs[ch], value);
        }
    };
    apply(rx_channel_configs, rxChannelCount);
    apply(tx_channel_configs, txChannelCount);
    return OpStatus::Success;
}

OpStatus LA9310_IQStreamer::SetTxDDRChannels(uint8_t count, uint8_t multiBurstMask)
{
    count = std::clamp<uint8_t>(count, 1, txDDRMaxChannels);
    for (uint8_t ch = 0; tx_channel_configs && ch < txChannelCount; ++ch)
    {
        vspa_channel_config_t value = ReadChannelConfig(&tx_channel_configs[ch]);
        value.tx_ddr_multi_burst = multiBurstMask & 1;
        if (txDDRMaxChannels > 1) // older firmware has these bits reserved
        {
            value.tx_ddr_extra_channels = count - 1;
            value.tx_ddr_multi_burst_extra = (multiBurstMask >> 1) & 0x7;
        }
        WriteChannelConfig(&tx_channel_configs[ch], value);
    }
    return OpStatus::Success;
}

OpStatus LA9310_IQStreamer::SetRxHalfDuplex(bool enabled)
{
    if (!halfDuplexSupported || !rx_channel_configs)
        return enabled ? OpStatus::NotSupported : OpStatus::Success;
    for (uint8_t ch = 0; ch < rxChannelCount; ++ch)
    {
        vspa_channel_config_t value = ReadChannelConfig(&rx_channel_configs[ch]);
        value.half_duplex = enabled ? 1 : 0;
        WriteChannelConfig(&rx_channel_configs[ch], value);
    }
    return OpStatus::Success;
}

// The VSPA firmware's filter cascades (firmware/limesdr-micro/vspa/Sources/{decimation,interpolation}): x4 stages while
// at least 4 remains of a cascade's ratio, then a x2 stage, in cascades of at most x16. Decimation runs the x16 cascades
// first, interpolation runs the remainder first. Stage delays in half samples:
// - decimation, of the stage's input: both kernels filter with the same symmetric 8 taps (7 inputs of history), x2
//   output n from inputs 2n-7..2n (centered 3.5 inputs before 2n), x4 sums two such x2 filter outputs (inputs 4n-7..4n+2,
//   centered 2.5 inputs before 4n).
// - interpolation, of the stage's output: linear phase prototypes of 16 * L taps, centered (16 * L - 1) / 2 outputs after
//   an input sample's first output.
// Keep in step with the firmware's kernels and filter taps.
static constexpr uint32_t vspaCascadeMaxPow2 = 4;
static constexpr uint32_t decimatorX2DelayHalfSamples = 7;
static constexpr uint32_t decimatorX4DelayHalfSamples = 5;
static constexpr uint32_t InterpolatorDelayHalfSamples(uint32_t stagePow2)
{
    return (16u << stagePow2) - 1;
}

double LA9310_IQStreamer::GetOversamplerDelay(TRXDir dir, uint32_t oversample)
{
    const uint32_t pow2 = OversampleRatioToPow2(std::max(1u, oversample));
    std::vector<uint32_t> cascades; // ratio of each cascade, as power of 2, in the order they run
    for (uint32_t remaining = pow2; remaining > 0;)
    {
        const uint32_t cascade = std::min(remaining, vspaCascadeMaxPow2);
        cascades.push_back(cascade);
        remaining -= cascade;
    }
    if (dir == TRXDir::Tx)
        std::reverse(cascades.begin(), cascades.end());

    uint32_t delay = 0; // half converter samples
    uint32_t done = 0; // ratio applied before the stage, as power of 2
    for (uint32_t cascade : cascades)
    {
        for (uint32_t remaining = cascade; remaining > 0;)
        {
            const uint32_t stagePow2 = remaining >= 2 ? 2 : 1;
            if (dir == TRXDir::Rx)
                delay += (stagePow2 == 2 ? decimatorX4DelayHalfSamples : decimatorX2DelayHalfSamples) << done;
            done += stagePow2;
            if (dir == TRXDir::Tx)
                delay += InterpolatorDelayHalfSamples(stagePow2) << (pow2 - done);
            remaining -= stagePow2;
        }
    }
    return delay / 2.0;
}

OpStatus LA9310_IQStreamer::SetTimestampDelay(TRXDir dir, uint32_t channel, double converterSamples)
{
    if (!timestampDelaySupported)
        return OpStatus::Success;
    volatile vspa_channel_config_t* config = nullptr;
    if (dir == TRXDir::Rx && rx_channel_configs && channel < rxChannelCount)
        config = &rx_channel_configs[channel];
    else if (dir == TRXDir::Tx && tx_channel_configs && channel < txChannelCount)
        config = &tx_channel_configs[channel];
    if (!config)
        return OpStatus::InvalidValue;

    vspa_channel_config_t value = ReadChannelConfig(config);
    // with the converter clock divider disabled a PHY timer tick is two converter samples
    const double ticks = std::round(std::max(0.0, converterSamples) / (value.clock_divider_disabled ? 2 : 1));
    value.delay_phyticks = static_cast<uint32_t>(std::min(ticks, 65535.0));
    WriteChannelConfig(config, value);
    return OpStatus::Success;
}

// Comparator 10 is kept capturing by the M4 firmware (timer64), its value register follows the PHY timer
static constexpr uint8_t phytimer_running_comparator = 10;

bool LA9310_IQStreamer::ReadStreamOrigin(uint32_t* originPhyticks) const
{
    if (!stream_origin)
        return false;
    *originPhyticks = *stream_origin;
    return true;
}

uint32_t LA9310_IQStreamer::ReadPhyTimer()
{
    return fw->phytimer.GetTimerControl(phytimer_running_comparator).ReadCounter();
}

void LA9310_IQStreamer::ConfigureStreamClock(TRXDir dir, uint32_t channel, double sampleRate)
{
    volatile vspa_channel_config_t* config = nullptr;
    if (dir == TRXDir::Rx && rx_channel_configs && channel < rxChannelCount)
        config = &rx_channel_configs[channel];
    else if (dir == TRXDir::Tx && tx_channel_configs && channel < txChannelCount)
        config = &tx_channel_configs[channel];
    // older firmware, without channel configs: no oversampling, timestamps count PHY timer ticks
    vspa_channel_config_t value{};
    if (config)
        value = ReadChannelConfig(config);

    std::lock_guard<std::mutex> lock(streamClock.mutex);
    StreamClock& c = streamClock;
    c.running = false;
    c.oversampleExponent = value.oversample_exponent;
    c.dividerDisabled = value.clock_divider_disabled;
    c.ticksPerSecond = std::ldexp(sampleRate, c.oversampleExponent - c.dividerDisabled);
}

void LA9310_IQStreamer::StartStreamClock(uint32_t originPhyticks)
{
    std::lock_guard<std::mutex> lock(streamClock.mutex);
    StreamClock& c = streamClock;
    c.origin = originPhyticks;
    c.ticks = 0;
    c.timestamp = 0;
    c.readTime = std::chrono::steady_clock::now();
    c.running = true;
    UpdateStreamClock();
}

void LA9310_IQStreamer::StopStreamClock()
{
    std::lock_guard<std::mutex> lock(streamClock.mutex);
    if (!streamClock.running)
        return;
    UpdateStreamClock();
    streamClock.running = false;
}

bool LA9310_IQStreamer::IsStreamClockRunning()
{
    std::lock_guard<std::mutex> lock(streamClock.mutex);
    return streamClock.running;
}

void LA9310_IQStreamer::UpdateStreamClock()
{
    StreamClock& c = streamClock;
    const uint32_t phytime = ReadPhyTimer() - c.origin;
    const auto now = std::chrono::steady_clock::now();
    // The PHY timer wraps around every 2^32 ticks (70 s with 122.88 MHz converters). The host clock tells how far it
    // has gone since the last read, however long ago that was: take the 64 bit value nearest to that estimate with the
    // same low bits.
    const double elapsed = std::chrono::duration<double>(now - c.readTime).count();
    const int64_t estimate = c.ticks + static_cast<int64_t>(elapsed * c.ticksPerSecond);
    c.ticks = estimate + static_cast<int32_t>(phytime - static_cast<uint32_t>(estimate));
    c.readTime = now;
    // negative until the stream origin, which is a little ahead of the start command, or at the next PPS
    if (c.ticks > 0)
        c.timestamp = (static_cast<uint64_t>(c.ticks) << c.dividerDisabled) >> c.oversampleExponent;
}

uint64_t LA9310_IQStreamer::GetHardwareTimestamp()
{
    std::lock_guard<std::mutex> lock(streamClock.mutex);
    if (streamClock.running)
        UpdateStreamClock();
    return streamClock.timestamp;
}

int64_t LA9310_IQStreamer::GetTxScheduleHorizon()
{
    // A quarter of the PHY timer period, which also covers the firmware's ambiguity with the clock divider disabled,
    // less a margin for the host's estimate of the stream origin and the firmware's timestamp delay compensation
    constexpr int64_t horizonTicks = (int64_t{ 1 } << 30) - (int64_t{ 1 } << 24);
    std::lock_guard<std::mutex> lock(streamClock.mutex);
    return (horizonTicks << streamClock.dividerDisabled) >> streamClock.oversampleExponent;
}

// VSPA DMEM is accessed in 32-bit words
static void WriteVSPAFloat(volatile float* dest, float value)
{
    uint32_t word;
    std::memcpy(&word, &value, sizeof(word));
    *reinterpret_cast<volatile uint32_t*>(dest) = word;
}

static float ReadVSPAFloat(const volatile float* src)
{
    const uint32_t word = *reinterpret_cast<const volatile uint32_t*>(src);
    float value;
    std::memcpy(&value, &word, sizeof(value));
    return value;
}

/// @brief Digital DC offset of a VSPA channel, applied by the QEC kernel of the pipe streaming the channel
class VSPA_DC_Offset : public IDCCorrector
{
  public:
    /// @param params the channel's QEC parameters in VSPA memory, nullptr if the firmware does not provide them
    VSPA_DC_Offset(volatile vspa_qec_params_t* params)
        : params(params)
    {
    }

    OpStatus Enabled(bool enable) override
    {
        if (!params)
            return OpStatus::NotSupported;
        return enable ? OpStatus::Success : OpStatus::NotSupported;
    }
    TriState IsEnabled() override { return params ? TriState::Enabled : TriState::Disabled; }

    OpStatus SetDCOffset(complex16_t offset) override
    {
        OpStatus status = SetDCI(offset.real());
        if (status != OpStatus::Success)
            return status;
        return SetDCQ(offset.imag());
    }

    OpStatus SetDCI(int16_t offset) override
    {
        if (!params)
            return OpStatus::NotSupported;
        WriteVSPAFloat(&params->dc_offset_i, offset / 32768.0f);
        return OpStatus::Success;
    }
    OpStatus SetDCQ(int16_t offset) override
    {
        if (!params)
            return OpStatus::NotSupported;
        WriteVSPAFloat(&params->dc_offset_q, offset / 32768.0f);
        return OpStatus::Success;
    }

    complex16_t GetDCOffset() override
    {
        if (!params)
            return complex16_t(0, 0);
        return complex16_t(static_cast<int16_t>(std::lround(ReadVSPAFloat(&params->dc_offset_i) * 32768.0f)),
            static_cast<int16_t>(std::lround(ReadVSPAFloat(&params->dc_offset_q) * 32768.0f)));
    }

    lime::Range<float> GetRange() override { return lime::Range<float>(-16384, 16383, 1.0); }

    IDCCorrector::Type GetType() const { return IDCCorrector::Type::Digital; }

  private:
    volatile vspa_qec_params_t* const params;
};

volatile vspa_qec_params_t* LA9310_IQStreamer::GetQECParams(TRXDir dir, uint32_t channel) const
{
    if (dir == TRXDir::Rx)
        return (rx_qec_params && channel < rxChannelCount) ? &rx_qec_params[channel] : nullptr;
    return (tx_qec_params && channel < txChannelCount) ? &tx_qec_params[channel] : nullptr;
}

std::shared_ptr<IDCCorrector> LA9310_IQStreamer::GetRxDCCorrector(uint32_t channel)
{
    return std::make_shared<VSPA_DC_Offset>(GetQECParams(TRXDir::Rx, channel));
}

std::shared_ptr<IDCCorrector> LA9310_IQStreamer::GetTxDCCorrector(uint32_t channel)
{
    return std::make_shared<VSPA_DC_Offset>(GetQECParams(TRXDir::Tx, channel));
}

uint32_t LA9310_IQStreamer::GetRxDCTrackingWindow(double adcRate)
{
    // The firmware's range. Far longer than a 5G symbol (35.7 us at 30 kHz subcarrier spacing), so the correction is
    // practically constant over a symbol and only affects the subcarrier at DC.
    constexpr double minLog2 = 12;
    constexpr double maxLog2 = 22;
    constexpr double windowSeconds = 10e-3;
    if (!(adcRate > 0))
        return static_cast<uint32_t>(maxLog2);
    return static_cast<uint32_t>(std::clamp(std::round(std::log2(adcRate * windowSeconds)), minLog2, maxLog2));
}

uint32_t LA9310_IQStreamer::GetRxDCTracking(uint32_t channel) const
{
    const volatile vspa_qec_params_t* params = GetQECParams(TRXDir::Rx, channel);
    return (rxDCTrackingSupported && params) ? params->dc_tracking_log2 : 0;
}

OpStatus LA9310_IQStreamer::SetRxDCTrackingTxHold(bool enabled)
{
    if (!rxDCTrackingSupported || !rx_qec_params)
        return enabled ? OpStatus::NotSupported : OpStatus::Success;
    for (uint8_t ch = 0; ch < rxChannelCount; ++ch)
        rx_qec_params[ch].dc_tracking_tx_hold = enabled ? 1 : 0;
    return OpStatus::Success;
}

OpStatus LA9310_IQStreamer::SetRxDCTracking(uint32_t channel, uint32_t windowLog2)
{
    volatile vspa_qec_params_t* params = GetQECParams(TRXDir::Rx, channel);
    if (!rxDCTrackingSupported || !params)
        return windowLog2 == 0 ? OpStatus::Success : OpStatus::NotSupported;

    const bool wasEnabled = params->dc_tracking_log2 != 0;
    params->dc_tracking_log2 = windowLog2;
    if (windowLog2 == 0 && wasEnabled)
    {
        // The firmware may still be updating the offset with the buffer it was processing, a few microseconds
        std::this_thread::sleep_for(chrono::milliseconds(1));
        return GetRxDCCorrector(channel)->SetDCOffset(complex16_t(0, 0));
    }
    return OpStatus::Success;
}

/// @brief IQ gain and phase imbalance correction of a VSPA channel, applied by the QEC kernel of the pipe streaming the
/// channel
class VSPA_QEC : public IQuadratureErrorCorrector
{
  public:
    /// @param params the channel's QEC parameters in VSPA memory, nullptr if the firmware does not provide them
    VSPA_QEC(volatile vspa_qec_params_t* params, lime::TRXDir dir)
        : params(params)
        , dir(dir)
    {
    }

    virtual ~VSPA_QEC() {}

    // The VSPA IQ correction can not be bypassed
    OpStatus Enabled(bool enable) override
    {
        if (!params)
            return OpStatus::NotSupported;
        return enable ? OpStatus::Success : OpStatus::NotSupported;
    }
    TriState IsEnabled() override { return params ? TriState::Enabled : TriState::Disabled; }
    OpStatus SetImbalance(float iq_gain_imb, float phase_imb_deg) override
    {
        if (!params)
            return OpStatus::NotSupported;

        // i' = i * ci;  q' = q * cq + i * ci2q
        float ci, ci2q, cq;
        if (dir == TRXDir::Rx)
        {
            float gamma = pow(10.0, (iq_gain_imb / 20.0));
            float theta_z = phase_imb_deg * (M_PI / 180.0);
            ci = 1.0 / gamma;
            ci2q = std::tan(theta_z) / gamma;
            cq = 1.0 / std::cos(theta_z);
        }
        else
        {
            float alpha = pow(10.0, (iq_gain_imb / 20.0));
            float phi_z = phase_imb_deg * (M_PI / 180.0);

            ci = 1.0 / std::cos(phi_z);
            ci2q = -std::tan(phi_z) / alpha;
            cq = 1.0 / alpha;
        }

        // ftaps {unused, ci2q, ci, cq}. Each tap is a single word write, a buffer processed meanwhile can get a
        // mix of old and new taps.
        WriteVSPAFloat(&params->ftaps[1], ci2q);
        WriteVSPAFloat(&params->ftaps[2], ci);
        WriteVSPAFloat(&params->ftaps[3], cq);
        return OpStatus::Success;
    }

    lime::Range<float> GetGainRange() override { return lime::Range(-3.0f, 3.0f, 1.0f / 512); }

    lime::Range<float> GetPhaseRange() override { return lime::Range(-22.5f, 22.5f, 45.0f / 1024); }

    OpStatus SetPhaseCorrection(float phase_imb_deg) override
    {
        float gain = 0, phase = 0;
        OpStatus status = GetImbalance(gain, phase);
        if (status != OpStatus::Success)
            return status;
        return SetImbalance(gain, phase_imb_deg);
    }
    OpStatus SetGainCorrection(float iq_gain_imb) override
    {
        float gain = 0, phase = 0;
        OpStatus status = GetImbalance(gain, phase);
        if (status != OpStatus::Success)
            return status;
        return SetImbalance(iq_gain_imb, phase);
    }

    /// @brief Reads the taps back from VSPA memory and inverts SetImbalance()
    OpStatus GetImbalance(float& iq_gain_imb, float& phase_imb_deg) override
    {
        if (!params)
            return OpStatus::NotSupported;

        const float ci2q = ReadVSPAFloat(&params->ftaps[1]);
        const float ci = ReadVSPAFloat(&params->ftaps[2]);
        const float cq = ReadVSPAFloat(&params->ftaps[3]);

        float gain_db, phase_rad;
        if (dir == TRXDir::Rx)
        {
            // ci = 1/gamma, ci2q = tan(theta)/gamma, cq = 1/cos(theta)
            if (!(ci > 0))
                return OpStatus::Error;
            gain_db = -20.0 * std::log10(ci);
            phase_rad = std::atan2(ci2q, ci);
        }
        else
        {
            // ci = 1/cos(phi), ci2q = -tan(phi)/alpha, cq = 1/alpha
            if (!(cq > 0))
                return OpStatus::Error;
            gain_db = -20.0 * std::log10(cq);
            phase_rad = std::atan2(-ci2q, cq);
        }
        iq_gain_imb = gain_db;
        phase_imb_deg = phase_rad * (180.0 / M_PI);
        return OpStatus::Success;
    }

  private:
    volatile vspa_qec_params_t* const params;
    const lime::TRXDir dir;
};

std::shared_ptr<IQuadratureErrorCorrector> LA9310_IQStreamer::GetRxQEC(uint32_t channel)
{
    return std::make_shared<VSPA_QEC>(GetQECParams(TRXDir::Rx, channel), TRXDir::Rx);
}

std::shared_ptr<IQuadratureErrorCorrector> LA9310_IQStreamer::GetTxQEC(uint32_t channel)
{
    return std::make_shared<VSPA_QEC>(GetQECParams(TRXDir::Tx, channel), TRXDir::Tx);
}

volatile int32_t* LA9310_IQStreamer::GetNCOWord(TRXDir dir, uint32_t channel) const
{
    if (!ncoSupported)
        return nullptr;
    if (dir == TRXDir::Tx)
        return channel < std::min<uint32_t>(txChannelCount, VSPA_HOST_CONFIG_TX_CHANNELS) ? &host_config->tx_nco_freq[channel]
                                                                                          : nullptr;
    return channel < std::min<uint32_t>(rxChannelCount, VSPA_HOST_CONFIG_RX_CHANNELS) ? &host_config->rx_nco_freq[channel]
                                                                                      : nullptr;
}

OpStatus LA9310_IQStreamer::SetNCOFrequencyWord(TRXDir dir, uint32_t channel, int32_t freqWord)
{
    volatile int32_t* const word = GetNCOWord(dir, channel);
    if (!word)
        return freqWord == 0 ? OpStatus::Success : OpStatus::NotSupported;
    *word = freqWord;
    return OpStatus::Success;
}

std::optional<int32_t> LA9310_IQStreamer::GetNCOFrequencyWord(TRXDir dir, uint32_t channel) const
{
    const volatile int32_t* const word = GetNCOWord(dir, channel);
    if (!word)
        return std::nullopt;
    return *word;
}

class VSPA_Tone : public IToneGenerator
{
  private:
    typedef struct ToneState {
        float amplitude;
        uint32_t phase;
        uint32_t freq_bin;
    } tone_state_t;

  public:
    VSPA_Tone(std::shared_ptr<VSPA_mailbox> mailbox, lime::TRXDir dir, volatile void* hif)
        : mailbox(mailbox)
        , dir(dir)
    {
        state = reinterpret_cast<volatile tone_state_t*>(hif);
    }

    virtual ~VSPA_Tone() {}

    virtual OpStatus Enabled(bool enabled)
    {
        if (enabled || !state)
            return SendEnable(enabled);

        // The DAC keeps outputting its last sample when it stops. Stopped in the middle of the tone that is a strong
        // carrier at the Tx LO, so let the buffers already generated play out and stop after samples of zero.
        const float amplitude = state->amplitude;
        state->amplitude = 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const OpStatus status = SendEnable(false);
        state->amplitude = amplitude;
        return status;
    }

    virtual OpStatus SetAmplitude(double amplitude)
    {
        if (!state)
            return OpStatus::NotSupported;

        state->amplitude = amplitude;
        return OpStatus::Success;
    }
    virtual OpStatus SetFrequency(double freq_weigth)
    {
        if (!state)
            return OpStatus::NotSupported;

        if (freq_weigth < -0.5 || freq_weigth > 0.5)
            return OpStatus::OutOfRange;
        // signed frequency control word, a full turn is 2^32. Negative weights wrap to two's complement
        const int64_t fcw = std::llround(freq_weigth * 4294967296.0);
        state->freq_bin = static_cast<uint32_t>(fcw);
        return OpStatus::Success;
    }

  private:
    OpStatus SendEnable(bool enabled)
    {
        const uint32_t hiword = MBOX_OPC_SINGLE_TONE_TX << 24;
        const uint32_t loword = enabled ? (1 << 16) : 0;
        return mailbox->Message(vspa_cpu_id, vspa_mbox_id, (uint64_t(hiword) << 32) | loword);
    }

    std::shared_ptr<VSPA_mailbox> mailbox;
    volatile tone_state_t* state;
    const lime::TRXDir dir;
};

std::shared_ptr<IToneGenerator> LA9310_IQStreamer::GetTxToneGenerator(uint32_t pipeline)
{
    volatile void* tone_hif = fw->GetVSPAHIF(VSPA_MMAP_TX_TONE_LANE0);
    if (!tone_hif)
        return nullptr;

    return std::make_shared<VSPA_Tone>(fw->mailbox, TRXDir::Tx, tone_hif);
}

// Tx burst timing of the VSPA PHY timer comparators. Offsets are in PHY timer ticks relative to the burst start/end.
// The VSPA reads the values each time it schedules a burst edge, so changes apply from the next burst on.
class VSPA_TxRFTiming : public IRFTiming
{
  public:
    VSPA_TxRFTiming(LA9310_IQStreamer* iqstreamer)
        : iqstreamer(iqstreamer)
    {
    }

    TRXDir GetDirection() const override { return TRXDir::Tx; }

    std::vector<ControlDescriptor> GetControls() const override
    {
        const std::vector<std::string> paTriggers(std::begin(paTriggerNames), std::end(paTriggerNames));
        const std::vector<std::string> rfSwitchTriggers(std::begin(rfSwitchTriggerNames), std::end(rfSwitchTriggerNames));
        return {
            { "dac"s, "DAC DMA allowed (CH5_TX_ALLOWED)"s, lime::Range<int32_t>(INT16_MIN, INT16_MAX), true, false, {} },
            { "pa"s, "PA enable (RFCTL_5)"s, lime::Range<int32_t>(INT8_MIN, INT8_MAX), false, true, paTriggers },
            { "tx_en"s, "LMS7002M TX_EN (RFCTL_4)"s, lime::Range<int32_t>(INT8_MIN, INT8_MAX), false, true, rfSwitchTriggers },
        };
    }

    OpStatus GetControl(const std::string& name, Control& control) override
    {
        volatile tx_tdd_config_t* tdd = iqstreamer->tdd_control;
        if (!tdd)
            return OpStatus::NotSupported;

        if (name == "dac"s)
        {
            control.start = { tdd->dac_allowed, "high"s };
            control.end = { tdd->dac_allowed, "low"s };
        }
        else if (name == "pa"s)
        {
            control.start = { tdd->pa_on, ToTrigger(paTriggerNames, tdd->pa_on_comparator_out) };
            control.end = { tdd->pa_off, ToTrigger(paTriggerNames, tdd->pa_off_comparator_out) };
        }
        else if (name == "tx_en"s)
        {
            control.start = { tdd->rf_sw_on, ToTrigger(rfSwitchTriggerNames, tdd->rf_sw_on_comparator_out) };
            control.end = { tdd->rf_sw_off, ToTrigger(rfSwitchTriggerNames, tdd->rf_sw_off_comparator_out) };
        }
        else
            return OpStatus::InvalidValue;
        return OpStatus::Success;
    }

    OpStatus SetControl(const std::string& name, const Control& control) override
    {
        volatile tx_tdd_config_t* tdd = iqstreamer->tdd_control;
        if (!tdd)
            return OpStatus::NotSupported;

        if (name == "dac"s)
        {
            if (control.start.offset != control.end.offset || !InRange(control.start.offset, INT16_MIN, INT16_MAX))
                return OpStatus::OutOfRange;
            tdd->dac_allowed = control.start.offset;
            return OpStatus::Success;
        }

        if (name != "pa"s && name != "tx_en"s)
            return OpStatus::InvalidValue;
        if (!InRange(control.start.offset, INT8_MIN, INT8_MAX) || !InRange(control.end.offset, INT8_MIN, INT8_MAX))
            return OpStatus::OutOfRange;
        uint16_t startOut, endOut;
        const TriggerNames& names = name == "pa"s ? paTriggerNames : rfSwitchTriggerNames;
        if (!ParseTrigger(names, control.start.trigger, startOut) || !ParseTrigger(names, control.end.trigger, endOut))
            return OpStatus::InvalidValue;

        if (name == "pa"s)
        {
            tdd->pa_on = control.start.offset;
            tdd->pa_off = control.end.offset;
            tdd->pa_on_comparator_out = startOut;
            tdd->pa_off_comparator_out = endOut;
        }
        else
        {
            tdd->rf_sw_on = control.start.offset;
            tdd->rf_sw_off = control.end.offset;
            tdd->rf_sw_on_comparator_out = startOut;
            tdd->rf_sw_off_comparator_out = endOut;
        }
        return OpStatus::Success;
    }

  private:
    static bool InRange(int32_t value, int32_t min, int32_t max) { return value >= min && value <= max; }

    // Indexed by VSPA ePhyTimerComparatorTrigger: 0 = no change, 1 = output 0, 2 = output 1, 3 = toggle
    using TriggerNames = const char* const[4];
    static constexpr TriggerNames paTriggerNames = { "nochange", "low", "high", "toggle" };
    // RFCTL_0 drives the Tx band switch: output 1 selects Band1, output 0 selects Band2
    static constexpr TriggerNames rfSwitchTriggerNames = { "nochange", "low", "high", "toggle" };

    static bool ParseTrigger(const TriggerNames& triggerNames, const std::string& text, uint16_t& comparatorOut)
    {
        for (uint16_t i = 0; i < std::size(triggerNames); ++i)
        {
            const std::string_view name(triggerNames[i]);
            const auto equalNoCase = [](unsigned char a, unsigned char b) { return std::tolower(a) == std::tolower(b); };
            if (std::equal(text.begin(), text.end(), name.begin(), name.end(), equalNoCase))
            {
                comparatorOut = i;
                return true;
            }
        }
        return false;
    }

    static std::string ToTrigger(const TriggerNames& triggerNames, uint16_t comparatorOut)
    {
        return comparatorOut < std::size(triggerNames) ? triggerNames[comparatorOut] : triggerNames[0];
    }

    LA9310_IQStreamer* iqstreamer;
};

std::shared_ptr<IRFTiming> LA9310_IQStreamer::GetTxRFTiming()
{
    if (!txRFTiming)
        txRFTiming = std::make_shared<VSPA_TxRFTiming>(this);
    return txRFTiming;
}

const complex32f_t* LA9310_IQStreamer::CalcFFT(uint32_t channel, uint32_t fcw)
{
    // VSPA measures on pipe 0, selecting the channel there by itself
    uint64_t value = 0;
    uint32_t hiword = MBOX_OPC_RX_FFT << 24 | (channel & 0x3);
    uint32_t loword = fcw;

    value = (uint64_t(hiword) << 32) | loword;
    uint64_t response = 0;
    OpStatus status = fw->mailbox->Message(vspa_cpu_id, vspa_mbox_id, value, &response);
    if (status != OpStatus::Success)
        return nullptr;

    // An error reply has no address, its status is in the low word. Older firmware returns the address in both words.
    const uint32_t data_addr = (response >> 32);
    if (data_addr == 0)
        return nullptr;
    uint8_t* vspa_base_addr = reinterpret_cast<uint8_t*>(fw->pcie->GetBar(LA9310_BAR2).vaddr) + 0x400000;
    // The firmware's result: the DFT, then the PHY time its capture started
    const volatile uint8_t* result = vspa_base_addr + data_addr;
    float sum[2];
    uint32_t startPhytime;
    for (int i = 0; i < 2; ++i)
        sum[i] = reinterpret_cast<const volatile float*>(result)[i];
    startPhytime = *reinterpret_cast<const volatile uint32_t*>(result + 2 * sizeof(float));

    // The firmware's mixer counts its phase from the capture start, at the ADC rate: rotate the result by the phase the
    // mixer would have at the capture start if it counted from the PHY timer's origin (in 2^32 per turn, exact while it
    // wraps).
    vspa_channel_config_t config{};
    if (rx_channel_configs && channel < rxChannelCount)
        config = ReadChannelConfig(&rx_channel_configs[channel]);
    const uint32_t adcFcw = static_cast<uint32_t>(static_cast<int32_t>(fcw) >> config.oversample_exponent);
    const uint32_t firstSample = startPhytime << config.clock_divider_disabled;
    const uint32_t phase = adcFcw * firstSample;
    const double angle = -2 * M_PI * std::ldexp(static_cast<double>(phase), -32);
    dftResult = complex32f_t(sum[0], sum[1]) * complex32f_t(std::cos(angle), std::sin(angle));
    return &dftResult;
}

void LA9310_IQStreamer::ClearProxyDataBuffer()
{
    if (!host_config)
        return;
    host_config->proxy_address = 0;
    (void)host_config->proxy_address; // read back: the write has reached the VSPA before the buffer is freed
}

OpStatus LA9310_IQStreamer::SetProxyDataBuffer(DMA_Buffer buffer)
{
    if (host_config)
    {
        host_config->proxy_address = buffer.endpoint_pa();
        return OpStatus::Success;
    }

    uint64_t value = 0;
    uint32_t hiword = MBOX_OPC_PROXY_OFFSET << 24;
    value = (uint64_t(hiword) << 32) | buffer.endpoint_pa();
    uint64_t response = 0;
    OpStatus status = fw->mailbox->Message(vspa_cpu_id, vspa_mbox_id, value, &response);
    if (status != OpStatus::Success)
        return status;

    return response == 0 ? OpStatus::Success : OpStatus::Error;
}

} // namespace lime

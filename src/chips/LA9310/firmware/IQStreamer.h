#ifndef LIME_LA9310_IQPLAYER_H
#define LIME_LA9310_IQPLAYER_H

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "limesuiteng/OpStatus.h"
#include "limesuiteng/complex.h"
#include "limesuiteng/config.h"
#include "limesuiteng/types.h"

#include "comms/DMA_Buffer.h"

#include "chips/LA9310/firmware/la9310_host_if.h"

struct vspa_regs;
struct vspa_qec_params;
struct vspa_channel_config;
struct vspa_host_config;
struct vspa_pipe_config;

namespace lime {

class IOversampler;
class IDCCorrector;
class IQuadratureErrorCorrector;
class IToneGenerator;
class IRFTiming;
class LA9310_PCIe;
class LA9310_FW_Impl;
class IQStreamer_DMA;
class VSPA_mailbox;

typedef enum {
    VSPA_RO0,
    VSPA_RO1,
    VSPA_RX0,
    VSPA_RX1,
} e_rx_channel;

typedef enum {
    VSPA_TX0,
} e_tx_channel;

/// @brief Maps API Tx channel index to VSPA channel. The VSPA has a single Tx channel, which streams both API channels.
/// @throws std::out_of_range for invalid channel index
inline e_tx_channel ApiToVSPATxChannel(uint32_t channel)
{
    static constexpr std::array<e_tx_channel, 2> api_to_vspa = { VSPA_TX0, VSPA_TX0 };
    return api_to_vspa.at(channel);
}

/// @brief Maps API Rx channel index to VSPA channel
/// @throws std::out_of_range for invalid channel index
inline e_rx_channel ApiToVSPARxChannel(uint32_t channel)
{
    static constexpr std::array<e_rx_channel, 4> api_to_vspa = { VSPA_RX0, VSPA_RX1, VSPA_RO0, VSPA_RO1 };
    return api_to_vspa.at(channel);
}

typedef struct TxTDD_Config {
    int16_t dac_allowed;
    int16_t pa_on : 8;
    int16_t pa_off : 8;
    int16_t rf_sw_on : 8;
    int16_t rf_sw_off : 8;
    uint16_t rf_sw_on_comparator_out : 2;
    uint16_t rf_sw_off_comparator_out : 2;
    uint16_t pa_on_comparator_out : 2;
    uint16_t pa_off_comparator_out : 2;
} tx_tdd_config_t;

class LIME_API LA9310_IQStreamer
{
  public:
    LA9310_IQStreamer(std::shared_ptr<LA9310_FW_Impl> fw);

    OpStatus PipelineEnable(uint32_t rxmask, uint32_t txmask, bool enable);

    /// @param channel VSPA channel, e_rx_channel for Rx, e_tx_channel for Tx. The pipe must not be streaming.
    /// The channel and the sample format apply from the next PipelineEnable(true) of the pipe on.
    OpStatus SetPipelineChannel(TRXDir dir, uint32_t pipe, uint32_t channel);
    OpStatus SetPipelineSampleFormat(TRXDir dir, uint32_t pipe, DataFormat format);

    /// @param channel VSPA channel, e_rx_channel for Rx, e_tx_channel for Tx
    /// @return nullptr if VSPA firmware is not loaded. With older firmware, without per channel configs, the returned
    /// oversampler supports only ratio 1.
    std::shared_ptr<IOversampler> GetOversampler(TRXDir dir, uint32_t channel);
    /// @brief Tells the firmware whether the ADC/DAC clock dividers (converters at half of DCS_CLK) are enabled, for its
    /// timestamp to PHY timer conversion. Applies to all channels, set it while not streaming. No-op for older firmware.
    OpStatus SetConverterClockDivider(bool enabled);
    /// @return How many DMA channels the firmware can read Tx samples on (SetTxDDRChannels()). Only its high rate build
    /// (limesdr-micro-iqplayer-hr, no oversampling) has more than one.
    uint8_t GetTxDDRMaxChannels() const { return txDDRMaxChannels; }
    /// @return Whether the firmware makes the DAC output zeros between Tx bursts (fw_config_t::tx_idle_zero). With older
    /// firmware the host has to start and end the bursts with zeros.
    bool IsTxIdleZero() const { return txIdleZero; }
    /// @return How many VSPA channels the firmware has in the direction (e_rx_channel/e_tx_channel values below it),
    /// 0 for firmware older than per channel configs and QEC.
    uint8_t GetChannelCount(TRXDir dir) const { return dir == TRXDir::Rx ? rxChannelCount : txChannelCount; }
    /// @brief How the firmware reads Tx samples from host memory: on how many DMA channels, in turn, and which of them
    /// use multi-burst reads (vspa_channel_config_t::tx_ddr_extra_channels, tx_ddr_multi_burst(_extra)). Applies to all
    /// Tx channels from the next stream start.
    /// @param count DMA channels, clamped to 1..GetTxDDRMaxChannels()
    /// @param multiBurstMask Bit n: channel n reads with multi-burst DMA
    OpStatus SetTxDDRChannels(uint8_t count, uint8_t multiBurstMask);
    /// @return Whether the firmware supports Rx half duplex (SetRxHalfDuplex())
    bool IsHalfDuplexSupported() const { return halfDuplexSupported; }
    /// @brief The firmware writes Rx samples packed to 12 bits (fw_config_t::rx_packed12 has the layout), it
    /// can't stream Tx.
    bool IsRxPacked12() const { return rxPacked12; }
    /// @brief Rx half duplex (vspa_channel_config_t::half_duplex): the firmware drops the Rx samples that overlap Tx
    /// transmission windows instead of writing them to host memory, which leaves its DMA write engine to the DAC while
    /// transmitting. The transfer that is being filled at a gap completes early, the first one after the gap is flagged
    /// IQSTREAM_HALF_DUPLEX_GAP.
    /// Applies to all Rx channels, set it while not streaming.
    /// @return NotSupported if the firmware does not support it and enabled is true
    OpStatus SetRxHalfDuplex(bool enabled);
    /// @brief Group delay of the VSPA firmware's decimation (Rx) or interpolation (Tx) filters, in converter (ADC/DAC)
    /// samples. Rx: a decimated sample's response is centered this much before the ADC sample its timestamp counts it
    /// at. Tx: the response to a sample is centered this much after its first interpolated output.
    /// @param oversample Power of 2 ratio, 1 for none
    static double GetOversamplerDelay(TRXDir dir, uint32_t oversample);
    /// @return Whether the firmware compensates the delays of SetTimestampDelay()
    bool IsTimestampDelaySupported() const { return timestampDelaySupported; }
    /// @brief Sets the delay the firmware compensates in a channel's timestamps (vspa_channel_config_t::delay_phyticks).
    /// Rx: rx_allowed rises this much after the stream origin, set it to the delay from the RF input to where the
    /// channel's samples are timestamped. Tx: samples are fed this much before their timestamp, set it to the delay from
    /// the DAC path's input to the RF output. Rounded to PHY timer ticks, which depend on the converter clock divider:
    /// set it after SetConverterClockDivider(), while the channel is not streaming. No-op for older firmware.
    /// @param dir Rx: channel is e_rx_channel, Tx: e_tx_channel
    /// @param converterSamples The delay in ADC (Rx) or DAC (Tx) samples, negative values are clamped to 0
    OpStatus SetTimestampDelay(TRXDir dir, uint32_t channel, double converterSamples);
    /// Digital DC offset and IQ imbalance correction of a VSPA channel (e_rx_channel for Rx, 0 for Tx). They apply to
    /// whichever pipe streams the channel. The returned objects report NotSupported for older firmware.
    /// @param channel e_rx_channel for Rx, e_tx_channel for Tx
    std::shared_ptr<IDCCorrector> GetRxDCCorrector(uint32_t channel);
    std::shared_ptr<IDCCorrector> GetTxDCCorrector(uint32_t channel);
    /// @brief Rx DC offset tracking in the VSPA firmware (vspa_qec_params_t::dc_tracking_log2), off by default. While it is
    /// on, the firmware updates the channel's digital DC offset itself, do not set it through GetRxDCCorrector().
    /// Turning it off clears the DC offset.
    /// @param channel e_rx_channel
    /// @param windowLog2 log2 of the averaging window in ADC samples, see GetRxDCTrackingWindow(). 0 turns it off.
    /// @return NotSupported for older firmware
    OpStatus SetRxDCTracking(uint32_t channel, uint32_t windowLog2);
    /// @brief Stops the Rx DC offset tracking of all channels during Tx transmission windows (bursts): the last offset
    /// stays applied and is not updated. For TDD, where the transmitter's leakage would bias it. LimeSDR_Micro turns it on
    /// when Rx and Tx are tuned to the same frequency. With continuous Tx the offset would never be updated.
    /// @return NotSupported for older firmware
    OpStatus SetRxDCTrackingTxHold(bool enabled);
    /// @return log2 of the channel's averaging window in ADC samples, 0 if tracking is off or not supported
    uint32_t GetRxDCTracking(uint32_t channel) const;
    /// @return log2 of the default averaging window in ADC samples: the power of 2 closest to 10 ms
    static uint32_t GetRxDCTrackingWindow(double adcRate);
    std::shared_ptr<IQuadratureErrorCorrector> GetRxQEC(uint32_t channel);
    std::shared_ptr<IQuadratureErrorCorrector> GetTxQEC(uint32_t channel);
    /// @brief Shifts the spectrum of a channel's stream (vspa_host_config_t::rx_nco_freq, tx_nco_freq), can be changed while
    /// streaming.
    /// @param channel e_rx_channel for Rx, e_tx_channel for Tx
    /// @param freqWord The shift as a fraction of the converter (ADC/DAC) sample rate * 2^32, positive is up, 0 is off
    /// @return NotSupported for older firmware, unless freqWord is 0
    OpStatus SetNCOFrequencyWord(TRXDir dir, uint32_t channel, int32_t freqWord);
    /// @return The channel's frequency word, nullopt for older firmware
    std::optional<int32_t> GetNCOFrequencyWord(TRXDir dir, uint32_t channel) const;
    std::shared_ptr<IToneGenerator> GetTxToneGenerator(uint32_t pipeline);
    std::shared_ptr<IRFTiming> GetTxRFTiming();

    /// @brief Measures one frequency with a 512 sample Hann windowed DFT of an Rx channel's ADC samples.
    /// The result's phase is referenced to the PHY timer's origin rather than the capture start, so a tone coherent with
    /// the sample clock keeps its phase from one call to the next (firmware that does not report the capture start
    /// leaves only the power meaningful, and the phase at fcw 0).
    /// @param fcw frequency as a fraction of the channel's sample rate, times 2^32
    /// @return the DFT bin, valid until the next call, or nullptr on failure
    const complex32f_t* CalcFFT(uint32_t channel, uint32_t fcw);

    void HostToVCPU_Flag(uint32_t mask);

    /// @brief Configures the stream clock for the next stream: its timestamps count the samples of a VSPA channel, from
    /// the stream origin. Stops the clock, it runs again from StartStreamClock().
    /// @param dir Rx: channel is e_rx_channel, Tx: e_tx_channel
    /// @param sampleRate The channel's sample rate, only used to unwrap the 32 bit PHY timer
    void ConfigureStreamClock(TRXDir dir, uint32_t channel, double sampleRate);
    /// @brief Starts the stream clock at the stream origin, timestamp 0.
    /// @param originPhyticks The PHY timer at the stream origin, as given to or taken by the firmware's stream start
    void StartStreamClock(uint32_t originPhyticks);
    /// @brief Stops the stream clock, GetHardwareTimestamp() keeps returning its last value.
    void StopStreamClock();
    /// @return Whether the stream clock runs (between StartStreamClock() and StopStreamClock())
    bool IsStreamClockRunning();
    /// @return The current PHY timer value
    uint32_t ReadPhyTimer();
    /// @brief Reads the PHY timer value at stream timestamp 0 of the current or last stream, as the firmware took or was
    /// given it at the stream start (VSPA_MMAP_STREAM_ORIGIN). Valid once the stream start command has replied.
    /// @return false if the firmware does not expose it (older firmware)
    bool ReadStreamOrigin(uint32_t* originPhyticks) const;
    /// @brief The current stream time: the PHY timer, unwrapped to 64 bits, converted to samples of the channel given to
    /// ConfigureStreamClock(), counted from the stream origin. The same time base as the Rx and Tx sample timestamps.
    /// 0 before the first stream start and until the stream origin, frozen while the clock is stopped.
    uint64_t GetHardwareTimestamp();
    /// @brief The firmware converts the Tx timestamps into the 32 bit PHY timer, it can only tell those apart that are
    /// within half its period (2^31 ticks) of the current time, a quarter (2^30 ticks) with the converter clock divider
    /// disabled. A timestamp further ahead must not be submitted yet.
    /// @return How far ahead of GetHardwareTimestamp() a Tx timestamp can be submitted, in samples
    int64_t GetTxScheduleHorizon();

    std::shared_ptr<IQStreamer_DMA> rx_dma[4];
    std::shared_ptr<IQStreamer_DMA> tx_dma;
    std::shared_ptr<LA9310_FW_Impl> fw;

    volatile tx_tdd_config_t* tdd_control;

    /// @brief Gives the firmware the host buffer that it posts its counters (proxy_data_t) to.
    OpStatus SetProxyDataBuffer(lime::DMA_Buffer buffer);
    /// @brief The firmware stops posting its counters. Older firmware can't be told to, it posts only while streaming.
    void ClearProxyDataBuffer();

  private:
    /// @return the channel's QEC parameters in VSPA memory, nullptr if the firmware does not have them or no such channel
    volatile vspa_qec_params* GetQECParams(TRXDir dir, uint32_t channel) const;
    /// @return the pipe's config in VSPA memory, nullptr if the firmware does not have it or no such pipe
    volatile vspa_pipe_config* GetPipeConfig(TRXDir dir, uint32_t pipe) const;
    /// @return the channel's NCO frequency word in VSPA memory, nullptr if the firmware does not have it or no such channel
    volatile int32_t* GetNCOWord(TRXDir dir, uint32_t channel) const;

    volatile vspa_regs* vspa_ccsr; ///< set only if VSPA firmware is loaded
    std::shared_ptr<IRFTiming> txRFTiming;
    std::shared_ptr<VSPA_mailbox> vspa_mailbox; ///< set only if VSPA firmware is loaded
    volatile vspa_qec_params* rx_qec_params; ///< per channel, nullptr for older firmware
    volatile vspa_qec_params* tx_qec_params;
    volatile vspa_channel_config* rx_channel_configs; ///< per channel, nullptr for older firmware
    complex32f_t dftResult; ///< CalcFFT()'s result
    volatile vspa_channel_config* tx_channel_configs;
    const volatile uint32_t* stream_origin; ///< VSPA_MMAP_STREAM_ORIGIN, nullptr for older firmware
    volatile vspa_host_config* host_config; ///< VSPA_MMAP_HOST_CONFIG, nullptr for older firmware
    uint8_t rxPipeCount; ///< from the firmware's fw_info
    uint8_t txPipeCount;
    uint8_t rxChannelCount; ///< from the firmware's fw_info
    uint8_t txChannelCount;
    uint8_t maxDecimationPow2; ///< from the firmware's fw_info
    uint8_t maxInterpolationPow2;
    bool timestampDelaySupported; ///< from the firmware's fw_info
    bool halfDuplexSupported; ///< from the firmware's fw_info
    bool rxPacked12 = false; ///< from the firmware's fw_info
    bool rxDCTrackingSupported = false; ///< from the firmware's fw_info
    bool txIdleZero = false; ///< from the firmware's fw_info
    bool pipeConfigSupported = false; ///< host_config has the pipes' channel and sample format
    bool ncoSupported = false; ///< host_config has the channels' NCO frequencies
    uint8_t txDDRMaxChannels; ///< from the firmware's fw_info

    /// @brief Host side 64 bit stream time from the 32 bit PHY timer
    struct StreamClock {
        std::mutex mutex;
        bool running{ false };
        uint32_t origin{ 0 }; ///< PHY timer at timestamp 0
        uint8_t oversampleExponent{ 0 }; ///< of the channel the timestamps count samples of
        uint8_t dividerDisabled{ 0 }; ///< one PHY timer tick is 2^dividerDisabled converter samples
        double ticksPerSecond{ 0 };
        int64_t ticks{ 0 }; ///< PHY timer ticks since the origin at the last read, unwrapped
        std::chrono::steady_clock::time_point readTime; ///< of the last read
        uint64_t timestamp{ 0 }; ///< samples since the origin at the last read
    };
    StreamClock streamClock;
    void UpdateStreamClock(); ///< called with streamClock.mutex held, while it runs
};

} // namespace lime

#endif // LIME_LA9310_IQPLAYER_H

#ifndef LIME_LA9310_IQPLAYER_H
#define LIME_LA9310_IQPLAYER_H

#include <array>
#include <memory>
#include <mutex>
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
    /// @brief How the firmware reads Tx samples from host memory: on how many DMA channels, in turn, and which of them
    /// use multi-burst reads (vspa_channel_config_t::tx_ddr_extra_channels, tx_ddr_multi_burst(_extra)). Applies to all
    /// Tx channels from the next stream start.
    /// @param count DMA channels, clamped to 1..GetTxDDRMaxChannels()
    /// @param multiBurstMask Bit n: channel n reads with multi-burst DMA
    OpStatus SetTxDDRChannels(uint8_t count, uint8_t multiBurstMask);
    /// @return Whether the firmware supports Rx half duplex (SetRxHalfDuplex())
    bool IsHalfDuplexSupported() const { return halfDuplexSupported; }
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
    std::shared_ptr<IQuadratureErrorCorrector> GetRxQEC(uint32_t channel);
    std::shared_ptr<IQuadratureErrorCorrector> GetTxQEC(uint32_t channel);
    std::shared_ptr<IToneGenerator> GetTxToneGenerator(uint32_t pipeline);
    std::shared_ptr<IRFTiming> GetTxRFTiming();

    const complex32f_t* CalcFFT(uint32_t channel, uint32_t fcw);

    void HostToVCPU_Flag(uint32_t mask);

    uint64_t GetHardwareTimestamp();

    std::shared_ptr<IQStreamer_DMA> rx_dma[4];
    std::shared_ptr<IQStreamer_DMA> tx_dma;
    std::shared_ptr<LA9310_FW_Impl> fw;

    volatile tx_tdd_config_t* tdd_control;

    OpStatus SetProxyDataBuffer(lime::DMA_Buffer buffer);

  private:
    /// @return the channel's QEC parameters in VSPA memory, nullptr if the firmware does not have them or no such channel
    volatile vspa_qec_params* GetQECParams(TRXDir dir, uint32_t channel) const;

    volatile vspa_regs* vspa_ccsr; ///< set only if VSPA firmware is loaded
    std::shared_ptr<IRFTiming> txRFTiming;
    std::shared_ptr<VSPA_mailbox> vspa_mailbox; ///< set only if VSPA firmware is loaded
    volatile vspa_qec_params* rx_qec_params; ///< per channel, nullptr for older firmware
    volatile vspa_qec_params* tx_qec_params;
    volatile vspa_channel_config* rx_channel_configs; ///< per channel, nullptr for older firmware
    volatile vspa_channel_config* tx_channel_configs;
    uint8_t rxPipeCount; ///< from the firmware's fw_info
    uint8_t txPipeCount;
    uint8_t rxChannelCount; ///< from the firmware's fw_info
    uint8_t txChannelCount;
    uint8_t maxDecimationPow2; ///< from the firmware's fw_info
    uint8_t maxInterpolationPow2;
    bool timestampDelaySupported; ///< from the firmware's fw_info
    bool halfDuplexSupported; ///< from the firmware's fw_info
    uint8_t txDDRMaxChannels; ///< from the firmware's fw_info
};

} // namespace lime

#endif // LIME_LA9310_IQPLAYER_H

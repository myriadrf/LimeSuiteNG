#ifndef LIME_VSPA_MEMORYMAP_H
#define LIME_VSPA_MEMORYMAP_H

#include <stdint.h>

// Firmware's configuration memory spaces.
// Firmware directly uses raw data from these locations and does not do any validation.
// Host is fully responsible for data validity and ensuring when it can modify these values.
// (i.e don't change channel configurations while their data stream is active)
// Data processing values like filter taps and other variables can be changed during streaming,
// but multi word values migth be utilized for processing mid change, as host accesses memory in 32bit words.
// Values whose changes requires VSPA reaction should use commands.

typedef enum {
    VSPA_MMAP_NONE = 0,
    VSPA_MMAP_L1_TRACE,
    VSPA_MMAP_ADC0,
    VSPA_MMAP_ADC1,
    VSPA_MMAP_ADC2,
    VSPA_MMAP_ADC3,
    VSPA_MMAP_RXDMA_LANE0,
    VSPA_MMAP_RXDMA_LANE1,
    VSPA_MMAP_RXDMA_LANE2,
    VSPA_MMAP_RXDMA_LANE3,
    VSPA_MMAP_DAC,
    VSPA_MMAP_TXDMA_LANE0,
    VSPA_MMAP_STATS,
    VSPA_MMAP_STATS2,
    VSPA_MMAP_TX_TONE_LANE0,
    VSPA_MMAP_VSPA_CORE_STATS,
    VSPA_MMAP_TX_TDD_CONFIG,
    VSPA_MMAP_RXDDR_OUTPUT_LANE0,
    VSPA_MMAP_RXDDR_OUTPUT_LANE1,
    VSPA_MMAP_RXDDR_OUTPUT_LANE2,
    VSPA_MMAP_RXDDR_OUTPUT_LANE3,
    VSPA_MMAP_FW_INFO,
    VSPA_MMAP_PHYTIME_SCHED,
    VSPA_PIPE_RX_DMA_ARRAY,
    VSPA_PIPE_TX_DMA_ARRAY,
    VSPA_PIPE_RX_AXIQ_CONFIG_ARRAY, // unused, VSPA configures the AXIQ of the pipe's channel
    VSPA_PIPE_TX_AXIQ_CONFIG_ARRAY, // unused
    VSPA_CHANNEL_TX_QEC_ARRAY,
    VSPA_CHANNEL_RX_QEC_ARRAY,
    VSPA_CHANNEL_RX_CONFIG_ARRAY,
    VSPA_CHANNEL_TX_CONFIG_ARRAY,
    VSPA_PIPE_RX_OUTPUT_ARRAY, // dma_tcd_fifo_t per Rx pipe, completed TCDs
    // uint32_t, read only: the PHY timer value at stream timestamp 0 of the current or last stream. Set by
    // MBOX_OPC_STREAM_START before it replies, the host reads it after the reply. Absent in older firmware.
    VSPA_MMAP_STREAM_ORIGIN,
    // vspa_host_config_t, written by the host. Older firmware is given its values with mailbox commands instead.
    VSPA_MMAP_HOST_CONFIG,
} e_vspa_feature;

typedef struct {
    uint32_t feature;
    uint32_t address;
} vspa_feature_t;

// IQ imbalance and DC offset correction of a channel, VSPA_CHANNEL_RX/TX_QEC_ARRAY, indexed by e_rx_channel for Rx and
// Tx channel for Tx. Written by host, used by the vspa-lib txiqcomp kernel on every buffer of whichever pipe streams the
// channel; its first 24 bytes are the kernel's structTXIQCompParams, copied to a DMEM line aligned work config before
// each use. Changes take effect on the next buffer, which may see a partially written update.
//   i' = dc_offset_i + i * ftaps[2]
//   q' = dc_offset_q + q * ftaps[3] + i * ftaps[1]
// Passthrough: dc_offset 0, ftaps {0, 0, 1, 1}.
typedef struct vspa_qec_params {
    float dc_offset_i; // added to I, 1.0 is full scale
    float dc_offset_q; // added to Q
    float ftaps[4]; // {0 (unused), ci2q, ci, cq}
    // Rx only: DC offset tracking, 0 = off (default). Otherwise log2 of the averaging window in ADC samples, 12..22: the
    // firmware integrates the corrected samples of every ADC buffer and updates dc_offset_i/q itself, starting from their
    // value at the stream's start. The host must not write them meanwhile. A first order loop, the window is its time
    // constant: it removes a notch of ADC rate / (2pi * window) to each side of DC. Requires fw_config_t::rx_dc_tracking.
    uint32_t dc_tracking_log2;
    // Rx only: when not 0, tracking stops during Tx transmission windows: ADC buffers that overlap one do not change
    // dc_offset_i/q, which still applies to them. For TDD, where the transmitter's leakage would bias the average. Not for
    // continuous Tx, a single endless window: the offset would not be updated, except while the window's start is 2^31 to
    // 2^32 PHY timer ticks ago. Pads the struct to 32 bytes, the array stride host uses.
    uint32_t dc_tracking_tx_hold;
} vspa_qec_params_t;
#ifdef __cplusplus
static_assert(sizeof(vspa_qec_params_t) == 32, "host indexes the VSPA array with the same stride");
#endif

// Persistent parameters of a channel, VSPA_CHANNEL_RX/TX_CONFIG_ARRAY, indexed by e_rx_channel for Rx and Tx channel for
// Tx. Used directly by whichever pipe streams the channel, so change them only while that pipe is not streaming.
typedef struct vspa_channel_config {
    uint32_t oversample_exponent : 4; // decimation (Rx) or interpolation (Tx) as power of 2, 0..max_*_exponent of fw_info
    uint32_t clock_divider_disabled : 1;
    // Tx only: read host DDR with multi-burst DMA (DMAC_MBRE). A single-burst read waits for each burst's PCIe
    // completion and tops out at about 214 MB/s (53 MS/s), too slow for e.g. 61.44 MS/s. Off by default: multi-burst
    // reads made burst ends late at 30.72 MS/s. Set by the host above a sample rate threshold.
    uint32_t tx_ddr_multi_burst : 1;
    // Timestamp delay compensation, in PHY timer ticks (two converter samples with clock_divider_disabled), computed by
    // the host (fw_config_t::channel_delay). Rx: rx_allowed is raised this much after the stream origin, so the ADC
    // samples whose response the decimation filters center on a timestamp are the ones received at that time, and Rx
    // timestamp 0 is still the stream origin. Tx: each sample is fed to the DAC path this much before its timestamp's
    // time, so that the interpolation filters and the front end put it on air at that time. Read by the firmware at
    // stream start (Rx) and for every Tx host buffer.
    uint32_t delay_phyticks : 16;
    // Rx only: half duplex, the firmware drops the ADC buffers that overlap a Tx transmission window instead of writing
    // them to the host, so that the single DMA write engine serves only the DAC while transmitting. The host buffer that
    // is being filled at the gap is completed early, flagged IQSTREAM_TRUNCATED, the next one starts with the timestamp
    // after the gap and is flagged IQSTREAM_HALF_DUPLEX_GAP. Requires fw_config_t::half_duplex.
    uint32_t half_duplex : 1;
    // Tx only: read host DDR on this many DMA channels plus one, in turn, for more reads in flight. One channel's reads
    // are latency bound below the rate 153.6 MS/s needs, even with multi-burst reads. At most
    // fw_config_t::tx_ddr_max_channels, read at stream start (Tx prime).
    uint32_t tx_ddr_extra_channels : 2;
    // Tx only: the extra channels (bit 0: the second one) that also read with multi-burst DMA, if tx_ddr_multi_burst
    // (which applies to the first channel). Multi-burst reads take more than their round robin share of the DMA
    // engines, which can starve the ADC reads.
    uint32_t tx_ddr_multi_burst_extra : 3;
    uint32_t reserved : 3;
} vspa_channel_config_t;
#ifdef __cplusplus
static_assert(sizeof(vspa_channel_config_t) == 4, "host indexes the VSPA array with the same stride");
#endif

// What a pipe streams. Read when the pipe is primed (HTV_SIGNAL_RX/TXLANEn_PRIME), so changes apply from the next prime on,
// and must be made while the pipe is stopped. The firmware does not check the values. The host writes it as a whole word.
typedef struct vspa_pipe_config {
    uint16_t channel; // e_rx_channel for Rx, Tx channel for Tx, below fw_config_t::rx/tx_channel_count
    uint16_t sample_format; // iq_sample_format_e, of the host's samples
} vspa_pipe_config_t;

// Written by the host, VSPA_MMAP_HOST_CONFIG
#define VSPA_HOST_CONFIG_RX_PIPES 2 // the most any build has
#define VSPA_HOST_CONFIG_RX_CHANNELS 4
#define VSPA_HOST_CONFIG_TX_CHANNELS 1
typedef struct vspa_host_config {
    // LA9310 address of the host's proxy_data_t buffer, where the firmware posts its counters. 0 (default) = none, nothing
    // is posted.
    uint32_t proxy_address;
    // The rest requires fw_config_t::pipe_config
    vspa_pipe_config_t tx_pipe;
    vspa_pipe_config_t rx_pipe[VSPA_HOST_CONFIG_RX_PIPES]; // by default pipe N streams VSPA_RX0 + N
    // The rest requires fw_config_t::nco
    // Frequency shift of a channel's samples (indexed by e_rx_channel for Rx, Tx channel for Tx), done by the VSPA at the
    // converter rate: Rx before the decimation, Tx after the interpolation. Fraction of the ADC/DAC sample rate * 2^32,
    // positive shifts the spectrum up, 0 (default) turns the NCO off. Applied to stream data only, not to the Rx DFT and the
    // Tx tone. May be written while streaming, takes effect on the next converter buffer.
    // The mixer's phase is the frequency times the sample's time since the stream origin, so it is continuous over gaps and
    // restarts, and returns to the same value when a frequency is set again, but jumps when the frequency changes.
    int32_t rx_nco_freq[VSPA_HOST_CONFIG_RX_CHANNELS];
    int32_t tx_nco_freq[VSPA_HOST_CONFIG_TX_CHANNELS];
} vspa_host_config_t;
#ifdef __cplusplus
static_assert(sizeof(vspa_host_config_t) == 36, "the layout is shared with the firmware");
#endif

// Firmware build configuration (VSPA_MMAP_FW_INFO), read only
typedef struct fw_config {
    uint32_t rx_pipe_count : 4;
    uint32_t tx_pipe_count : 2;
    // vspa_host_config_t has the channels' NCO frequencies. 0 in older firmware, where this was the top bit of
    // tx_pipe_count. An older host then reads more Tx pipes, which is harmless: it uses only the first. (Not taken from
    // tx_channel_count: it writes the QEC parameters of as many channels.)
    uint32_t nco : 1;
    // The DAC outputs zeros between Tx bursts: the firmware clears a burst's first sample and transmits zeros after its
    // last. The host has to clear the rest of the last 512-sample block of a burst, which is read whole. 0 in older
    // firmware, where this was the top bit of tx_pipe_count.
    uint32_t tx_idle_zero : 1;
    uint32_t max_decimation_exponent : 4;
    uint32_t max_interpolation_exponent : 4;
    uint32_t rx_channel_count : 4; // 0 in firmware older than per channel QEC
    uint32_t tx_channel_count : 4;
    uint32_t channel_delay : 1; // applies vspa_channel_config_t::delay_phyticks, 0 in older firmware
    uint32_t half_duplex : 1; // supports vspa_channel_config_t::half_duplex, 0 in older firmware
    uint32_t tx_ddr_max_channels : 3; // Tx host DDR read channels, vspa_channel_config_t::tx_ddr_extra_channels, 0 = 1
    // Rx samples are written to the host packed to 12 bits: blocks of 768 samples in 2304 bytes, comp16_12b layout (the
    // 16-bit words of 18 DMEM lines of 64: the top 12 bits of the first 576 samples, their low 4 bits carry the last
    // 192 samples' 12 bits). Rx only, Tx streaming unsupported.
    uint32_t rx_packed12 : 1;
    uint32_t rx_dc_tracking : 1; // supports vspa_qec_params_t::dc_tracking_log2, 0 in older firmware
    // vspa_host_config_t has the pipes' channel and sample format, 0 in older firmware, which has commands to set them
    uint32_t pipe_config : 1;
} fw_config_t;

#endif

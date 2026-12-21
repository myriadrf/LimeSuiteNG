#ifndef LIME_LA9310_H
#define LIME_LA9310_H

#include <string>
#include <memory>
#include <span>
#include <vector>

#include "PHYTimer.h"

#include "limesuiteng/OpStatus.h"

#include "comms/DMA_Buffer.h"

namespace lime {

class LA9310_PCIe;
class VSPA_mailbox;

typedef enum {
    MBOX_OPC_EMPTY_0, // 0x0
    MBOX_OPC_SINGLE_TONE_TX, // 0x1
    MBOX_OPC_SINGLE_TONE_RX, // 0x2
    MBOX_OPC_DCOC, // 0x3
    MBOX_OPC_BW_CAL, // 0x4
    MBOX_OPC_IQ_MOD_TX, // 0x5
    MBOX_OPC_IQ_MOD_RX, // 0x6
    MBOX_OPC_MSI, // 0x7
    MBOX_OPC_EMPTY_3, // 0x8, was IQ_CORR: QEC is written through VSPA_CHANNEL_RX/TX_QEC_ARRAY
    MBOX_OPC_EMPTY_1, // 0x9
    MBOX_OPC_EMPTY_2, // 0xA
    MBOX_OPC_TX_DCO_CORR, // 0xB
    MBOX_OPC_OVERLAY_BASE, // 0xC
    MBOX_OPC_RX_CHAN_SELECT, // 0xD
    MBOX_OPC_RX_DCO_CORR, // 0xE
    MBOX_OPC_GET_STATS_COUNT, // 0xF
    MBOX_OPC_DONE_SWRESET, // 0x10
    MBOX_OPC_PROXY_OFFSET, // 0x11

    MBOX_OPC_TX_AXIQ, // 0x12
    MBOX_OPC_TX_PTR_RST, // 0x13

    MBOX_OPC_TX_HOST_FIFO_CONFIG,
    MBOX_OPC_EMPTY_4, // was TX_CONFIGURE, // oversampling is written through VSPA_CHANNEL_RX/TX_CONFIG_ARRAY
    MBOX_OPC_TX_CONTROL,
    MBOX_OPC_TX_BURST_LENGTH,

    MBOX_OPC_RX_HOST_FIFO_CONFIG,
    MBOX_OPC_EMPTY_5, // was RX_CONFIGURE
    MBOX_OPC_RX_CONTROL,
    MBOX_OPC_RX_BURST_LENGTH,
    MBOX_OPC_RX_PREPARE,

    MBOX_OPC_GET_FEATURES_MAP,
    MBOX_OPC_TX_DMA_SUBMIT,
    MBOX_OPC_RX_DMA_SUBMIT,
    MBOX_OPC_RX_FFT,
    MBOX_OPC_ADC_CAPTURE,

    MBOX_OPC_STREAM_START,
    MBOX_OPC_TRACE_RESET,
    MBOX_OPC_SET_SAMPLE_FORMAT,
    MBOX_OPC_EMPTY_6, // was RX_GET_CONFIG
    MBOX_OPC_EMPTY_7, // was TX_GET_CONFIG
    MBOX_OPC_TX_CHAN_SELECT,
} mbox_opc_e;

/// LA9310 hardware components representation
class LIME_API LA9310
{
  private:
    std::shared_ptr<LA9310_PCIe> pcie;

  public:
    LA9310(std::shared_ptr<LA9310_PCIe> port);
    ~LA9310();

    void GetADCDACRates(uint8_t* adc_rate_mask, uint8_t* dac_rate_mask);
    /// @brief Whether an M4 firmware has completed the boot handshake (scratch register LA9310_BOOT_HSHAKE_SCRATCH_REG).
    bool IsM4CoreProgrammed();
    /// @brief Whether RCW has completed. The M4 firmware completes it in its reset handshake, when the platform
    /// switches from the PCIe clock, so a firmware has run (and may still run) if it's complete. The VSPA must not
    /// be accessed until then.
    bool IsRCWComplete() const { return IsClockEnabled(); }

    /// @brief Boots the Arm M4 core, which has to be waiting for a firmware image.
    OpStatus LoadM4Firmware(std::span<const char> firmware);
    OpStatus LoadVSPAFirmware(std::span<const char> firmware);
    bool IsVSPAFirmwareLoaded() const;

    PHYTimer phytimer;

    std::shared_ptr<VSPA_mailbox> mailbox;

    OpStatus ResetVCPU();

    /// @brief LA9310 Thermal Monitoring Unit sensor sites.
    enum class TemperatureSite : uint8_t {
        VSPA = 0, ///< next to the VSPA
        DCS = 1, ///< near the ADC/DAC (DCS)
    };
    /// @brief Reads the last measurement of an on-chip temperature sensor (1 °C steps, 0-125 °C range).
    /// The M4 firmware calibrates the TMU and keeps both sites monitored (tmuInit()).
    /// @param site The sensor to read.
    /// @param celsius Receives the temperature.
    /// @return Error if the TMU is not monitoring (no M4 firmware has run) or the reading is not valid
    /// (out of the sensor's range, or the first measurement is still pending).
    OpStatus GetTemperature(TemperatureSite site, double& celsius) const;

  private:
    bool IsClockEnabled() const;
};

} // namespace lime

#endif // LIME_LA9310_H

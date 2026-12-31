#pragma once

#include "limesuiteng/OpStatus.h"

#include "chips/LA9310/LA9310.h"

#include <chrono>
#include <span>
#include <string>
#include <stdint.h>

struct la9310_sw_cmd_desc;
struct gps_status_payload;
struct ppsdo_status_payload;
struct spi_speed_payload;
struct spi_speed_status_payload;
struct i2c_speed_payload;
struct i2c_speed_status_payload;
struct uart_speed_payload;
struct uart_speed_status_payload;
struct sx_frequency_status_payload;
struct lms7002m_poll_payload;
struct lms7002m_poll_status_payload;
struct rx_agc_config_payload;
struct rx_agc_status_payload;

namespace lime {

class LA9310_PCIe;

class LIME_API LA9310_FW_Impl : public LA9310
{
  public:
    LA9310_FW_Impl(std::shared_ptr<LA9310_PCIe> pcie);

    bool CheckFirmwareAlive();
    OpStatus EnterFirmwareReloadMode();

    OpStatus SetSystemClock(double clk_hz, uint8_t adc_rate_mask, uint8_t dac_rate_mask);
    uint32_t GetReferenceClock();
    OpStatus SetReferenceClock(uint32_t clk_hz, bool external);

    OpStatus ResetHardwareTime();
    uint64_t GetHardwareTime();

    void* GetVSPAHIF(uint32_t type);

    OpStatus DigitalLoopback(bool enable);
    OpStatus EnablePPSDO(bool enable);
    OpStatus GetPPSDOStatus(ppsdo_status_payload& status);
    /// @param tolerance_ppb Frequency error tolerated by each measurement window, 0 for firmware defaults.
    OpStatus ConfigurePPSDO(uint32_t tolerance_ppb);

    OpStatus GetGPSStatus(gps_status_payload& status);
    /// Sends a sentence to the GPS module, body without '$' and checksum, e.g. "PMTK161,0".
    OpStatus SendGPSSentence(const std::string& body);

    /// @brief Checks whether the OTP (EEPROM identification page) is permanently write protected.
    /// @return OpStatus::NotSupported if the firmware does not implement the check.
    OpStatus GetOTPLockStatus(bool& locked);

    /// @brief Makes the firmware read again the data it keeps from the EEPROM (LMS7002M VCO CSW models), call it after
    /// changing that data in the EEPROM.
    /// @param vcoCswModels Bit per lms7002m_vco_csw_model_id, set for the models the firmware loaded from the EEPROM.
    /// @return OpStatus::NotSupported if the firmware does not implement the command.
    OpStatus ReloadEEPROMData(uint32_t& vcoCswModels);

    /// @brief Bus speed settings, for testing: each sets the bus speed and reads back the resulting settings.
    /// Fields of the request that are LIME_M4_BUS_KEEP stay as they are, all zero only reads the settings
    /// (m4_commands.h describes the payloads).
    /// @return OpStatus::NotSupported if the firmware does not implement the command, the firmware's result otherwise.
    /// @{
    /// LMS7002M SPI speed and sample point
    OpStatus SetSPISpeed(const spi_speed_payload& request, spi_speed_status_payload& status);
    /// I2C bus speed
    OpStatus SetI2CSpeed(const i2c_speed_payload& request, i2c_speed_status_payload& status);
    /// GPS UART baud rate, also switches the GPS module. The link is detected again after the command returns.
    OpStatus SetUARTSpeed(const uart_speed_payload& request, uart_speed_status_payload& status);
    /// @}

    /// @brief Tunes an LMS7002M synthesizer on the M4 (LIME_M4_SET_FREQUENCY_SX): the same as
    /// LMS7002M_SDRDevice::SetFrequency(), with the firmware's VCO CSW models, without the SPI round trips to the host.
    /// @param status Optional, the selected VCO and CSW and the M4's timing.
    /// @param fractionNotSupported Optional, set to true if the firmware implements the command only for whole Hz and
    /// frequency_hz is not. The function returns OpStatus::NotSupported then.
    /// @return OpStatus::NotSupported if the firmware does not implement the command, the firmware's result otherwise.
    OpStatus SetFrequencySX(
        bool isTx, double frequency_hz, sx_frequency_status_payload* status = nullptr, bool* fractionNotSupported = nullptr);

    /// @brief For testing: writes LMS7002M registers on the M4, then records the changes of one register over time
    /// (LIME_M4_LMS7002M_POLL, m4_commands.h describes the payloads).
    /// @return OpStatus::NotSupported if the firmware does not implement the command, the firmware's result otherwise.
    OpStatus LMS7002MPoll(const lms7002m_poll_payload& request, lms7002m_poll_status_payload& status);

    /// @brief Rx AGC of the M4 (LIME_M4_RX_AGC_CONFIG, m4_commands.h describes the payloads).
    /// @return OpStatus::NotSupported, without an error report, if the firmware does not implement the command, the
    /// firmware's result otherwise.
    /// @{
    OpStatus ConfigureRxAGC(const rx_agc_config_payload& config, rx_agc_status_payload& status);
    OpStatus GetRxAGCStatus(rx_agc_status_payload& status);
    /// @}

    // private:
    OpStatus WaitForResponse();
    /// @brief The M4 firmware's host command descriptor, null (and logs an error) if the firmware doesn't provide it.
    /// @param forReload Only for checking and reloading the firmware, then legacy firmware's descriptor is accepted too.
    volatile la9310_sw_cmd_desc* CommandDescriptor(bool forReload = false);
    std::shared_ptr<LA9310_PCIe> pcie;
};

} // namespace lime
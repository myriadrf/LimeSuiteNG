#include "LA9310_FW_Impl.h"

#include <assert.h>
#include <string.h>

#include <chrono>
#include <thread>

#include "m4_commands.h"

#include "comms/PCIe/LA9310_PCIe.h"
#include "chips/LA9310/firmware/m4_events.h"
#include "chips/LA9310/firmware/IQStreamer_DMA.h"
#include "chips/LA9310/firmware/la9310_host_if.h"

#include "limesuiteng/Logger.h"

using namespace std;

namespace lime {

static_assert(sizeof(gps_status_payload) <= sizeof(la9310_sw_cmd_desc::data));
static_assert(sizeof(gps_send_payload) <= sizeof(la9310_sw_cmd_desc::data));
static_assert(sizeof(rx_agc_status_payload) <= sizeof(la9310_sw_cmd_desc::data));

// The command descriptor is device memory, access it in 32-bit words.
template<class T> static void ReadCommandData(volatile la9310_sw_cmd_desc& desc, T& out)
{
    uint32_t words[LA9310_SW_CMD_DATA_SIZE];
    for (size_t i = 0; i < (sizeof(T) + 3) / 4; ++i)
        words[i] = desc.data[i];
    memcpy(&out, words, sizeof(T));
}

template<class T> static void WriteCommandData(volatile la9310_sw_cmd_desc& desc, const T& in)
{
    uint32_t words[LA9310_SW_CMD_DATA_SIZE]{};
    memcpy(words, &in, sizeof(T));
    for (size_t i = 0; i < (sizeof(T) + 3) / 4; ++i)
        desc.data[i] = words[i];
}

LA9310_FW_Impl::LA9310_FW_Impl(std::shared_ptr<LA9310_PCIe> pcie)
    : LA9310(pcie)
    , pcie(pcie)
{
}

volatile la9310_sw_cmd_desc* LA9310_FW_Impl::CommandDescriptor(bool forReload)
{
    volatile la9310_sw_cmd_desc* desc = forReload ? pcie->GetReloadCommandDescriptor() : pcie->GetCommandDescriptor();
    if (!desc)
        lime::error("LA9310 M4: firmware is not running or has no host command interface");
    return desc;
}

OpStatus LA9310_FW_Impl::WaitForResponse()
{
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    // OpStatus status = pcie->WaitEvent(M4_EVENT::HOST_COMMAND_DONE, chrono::milliseconds(500));
    // if (status != OpStatus::Success)
    // {
    //     lime::error("LA9310_PCIe: RunControlCommand IRQ timeout\n");
    //     // still go check the command status
    // }
    // else
    // {
    //     status = pcie->ClearEvents((1 << M4_EVENT::HOST_COMMAND_DONE));
    //     if (status != OpStatus::Success)
    //     {
    //         lime::error("LA9310_PCIe: RunControlCommand failed clear IRQ\n");
    //         // return status;
    //     }
    // }

    auto t1 = chrono::high_resolution_clock::now();
    while (desc->status == LA9310_SW_CMD_STATUS_POSTED || desc->status == LA9310_SW_CMD_STATUS_IN_PROGRESS)
    {
        auto t2 = chrono::high_resolution_clock::now();
        if (chrono::duration_cast<chrono::milliseconds>(t2 - t1) > chrono::milliseconds(1000))
        {
            lime::error("LA9310 M4 timeout\n");
            return OpStatus::Timeout;
        }
    }

    if (desc->status == LA9310_SW_CMD_STATUS_DONE)
    {
        int32_t status = desc->data[0];
        return status == int32_t(OpStatus::Success) ? OpStatus::Success : OpStatus::Error;
    }
    return OpStatus::Error;
}

bool LA9310_FW_Impl::CheckFirmwareAlive()
{
    // also works with firmware that predates the host interface table, so that it can be replaced
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return false;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor(true);
    if (!desc)
        return false;

    lime::debug("LA9310 CheckFirmwareAlive");
    uint32_t pattern = 0x55aa55aa;

    desc->cmd = LIME_M4_HEARTHBEAT;
    desc->data[0] = pattern;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    auto t1 = chrono::high_resolution_clock::now();
    while (desc->status == LA9310_SW_CMD_STATUS_POSTED || desc->status == LA9310_SW_CMD_STATUS_IN_PROGRESS)
    {
        auto t2 = chrono::high_resolution_clock::now();
        if (chrono::duration_cast<chrono::milliseconds>(t2 - t1) > chrono::milliseconds(1000))
        {
            lime::error("LA9310 CheckFirmwareAlive timeout");
            return false;
        }
    }

    if (desc->status == LA9310_SW_CMD_STATUS_DONE)
        return desc->data[0] == ~pattern;
    return false;
}

OpStatus LA9310_FW_Impl::EnterFirmwareReloadMode()
{
    // also works with firmware that predates the host interface table, so that it can be replaced
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor(true);
    if (!desc)
        return OpStatus::NotConnected;

    lime::debug("LA9310 EnterFirmwareReloadMode");
    desc->cmd = LIME_M4_BOOTLOADER;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    auto t1 = chrono::high_resolution_clock::now();
    while (desc->status == LA9310_SW_CMD_STATUS_POSTED || desc->status == LA9310_SW_CMD_STATUS_IN_PROGRESS)
    {
        auto t2 = chrono::high_resolution_clock::now();
        if (chrono::duration_cast<chrono::milliseconds>(t2 - t1) > chrono::milliseconds(1000))
        {
            lime::error("LA9310 M4 timeout\n");
            return OpStatus::Timeout;
        }
    }

    if (desc->status == LA9310_SW_CMD_STATUS_DONE)
    {
        // Firmware reports this just before it jumps to the bootloader, which clears the boot header and the boot stage register
        std::this_thread::sleep_for(chrono::milliseconds(1));
        return OpStatus::Success;
    }
    return OpStatus::Error;
}

OpStatus LA9310_FW_Impl::SetSystemClock(double clk_hz, uint8_t adc_rate_mask, uint8_t dac_rate_mask)
{
    if (!(clk_hz > 0 && clk_hz < 4e9)) // the conversion to fixed point would overflow
        return ReportError(OpStatus::OutOfRange, "LA9310 M4: invalid system clock %f Hz", clk_hz);
    const uint64_t clk_q20 = static_cast<uint64_t>(clk_hz * (1 << 20) + 0.5);

    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    if (clk_hz < 20e6)
        lime::error("LA9310 system clock should not be set <20MHz, that introduces a chance for DMA to get stuck.");
    lime::info("LA9310 M4 SetSystemClock %f\n", clk_hz);
    desc->cmd = LIME_M4_SET_SYSTEM_CLOCK_FREQUENCY;
    desc->data[0] = static_cast<uint32_t>(clk_q20 >> 20);
    // older firmware ignores the fraction
    desc->data[1] = adc_rate_mask | (static_cast<uint32_t>(clk_q20 & 0xFFFFF) << LIME_M4_SYSTEM_CLOCK_FRAC_SHIFT);
    desc->data[2] = dac_rate_mask;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    return WaitForResponse();
}

uint32_t LA9310_FW_Impl::GetReferenceClock()
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return 0;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return 0;

    desc->cmd = LIME_M4_GET_REFERENCE_CLOCK_FREQUENCY;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    auto t1 = chrono::high_resolution_clock::now();
    while (desc->status == LA9310_SW_CMD_STATUS_POSTED || desc->status == LA9310_SW_CMD_STATUS_IN_PROGRESS)
    {
        auto t2 = chrono::high_resolution_clock::now();
        if (chrono::duration_cast<chrono::milliseconds>(t2 - t1) > chrono::milliseconds(100))
        {
            lime::error("LA9310_PCIe: GetReferenceClock timeout\n");
            break;
        }
    }

    if (desc->status == LA9310_SW_CMD_STATUS_DONE)
    {
        const uint32_t frequency = desc->data[0];
        return frequency;
    }
    else
        return 0;
}

OpStatus LA9310_FW_Impl::SetReferenceClock(uint32_t clk_hz, bool external)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    lime::info("LA9310 SetReferenceClock %u ext:%i\n", clk_hz, external);
    desc->cmd = LIME_M4_SET_REFERENCE_CLOCK_FREQUENCY;
    desc->data[0] = clk_hz;
    desc->data[1] = external ? 1 : 0;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    return WaitForResponse();
}

OpStatus LA9310_FW_Impl::ResetHardwareTime()
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_HARDWARE_COUNTER_RESET;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;
    return WaitForResponse();
}

uint64_t LA9310_FW_Impl::GetHardwareTime()
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return 0;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return 0;

    desc->cmd = LIME_M4_HARDWARE_COUNTER_GET;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    auto t1 = chrono::high_resolution_clock::now();
    while (desc->status == LA9310_SW_CMD_STATUS_POSTED || desc->status == LA9310_SW_CMD_STATUS_IN_PROGRESS)
    {
        auto t2 = chrono::high_resolution_clock::now();
        if (chrono::duration_cast<chrono::milliseconds>(t2 - t1) > chrono::milliseconds(1000))
        {
            lime::error("LA9310_PCIe: ScheduleTimerEvent timeout\n");
            break;
        }
    }

    if (desc->status == LA9310_SW_CMD_STATUS_DONE)
    {
        volatile uint64_t* counter64 = reinterpret_cast<volatile uint64_t*>(&desc->data[0]);
        return *counter64;
    }
    return 0;
}

void* LA9310_FW_Impl::GetVSPAHIF(uint32_t f)
{
    typedef struct {
        uint32_t feature;
        uint32_t address;
    } vspa_feature_t;

    uint8_t* base_addr = reinterpret_cast<uint8_t*>(pcie->GetBar(LA9310_BAR2).vaddr) + 0x400000;
    const vspa_feature_t* row = reinterpret_cast<const vspa_feature_t*>(base_addr);

    for (int i = 0; i < 256; ++i)
    {
        if (row[i].feature == 0)
            return NULL; // end of table

        if (row[i].feature == f)
            return (base_addr + (row[i].address << 1)); // row address is in VSPA halfwords, convert to bytes
    }
    return NULL;
}

OpStatus LA9310_FW_Impl::DigitalLoopback(bool enable)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_DIGITAL_LOOPBACK;
    desc->data[0] = enable ? 1 : 0;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    return WaitForResponse();
}

OpStatus LA9310_FW_Impl::EnablePPSDO(bool enable)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_PPSDO_CTRL;
    desc->data[0] = enable ? 1 : 0;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus status = WaitForResponse();
    if (status != OpStatus::Success)
        return status;

    const int32_t result = static_cast<int32_t>(desc->data[0]);
    if (result != 0)
    {
        lime::error("LA9310 M4: failed to %s PPSDO (%i)", enable ? "enable" : "disable", result);
        return OpStatus::Error;
    }
    return OpStatus::Success;
}

OpStatus LA9310_FW_Impl::GetPPSDOStatus(ppsdo_status_payload& status)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_PPSDO_GET_STATUS;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus result = WaitForResponse();
    if (result != OpStatus::Success)
        return result;
    ReadCommandData(*desc, status);
    return OpStatus::Success;
}

OpStatus LA9310_FW_Impl::ConfigurePPSDO(uint32_t tolerance_ppb)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    ppsdo_config_payload payload{};
    payload.tolerance_ppb = tolerance_ppb;

    desc->cmd = LIME_M4_PPSDO_CONFIG;
    WriteCommandData(*desc, payload);
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus status = WaitForResponse();
    if (status != OpStatus::Success)
        return status;

    const int32_t result = static_cast<int32_t>(desc->data[0]);
    if (result != 0)
    {
        lime::error("LA9310 M4: failed to configure PPSDO (%i)", result);
        return OpStatus::Error;
    }
    return OpStatus::Success;
}

OpStatus LA9310_FW_Impl::GetGPSStatus(gps_status_payload& status)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_GPS_GET_STATUS;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus result = WaitForResponse();
    if (result != OpStatus::Success)
        return result;
    ReadCommandData(*desc, status);
    return OpStatus::Success;
}

OpStatus LA9310_FW_Impl::SendGPSSentence(const std::string& body)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    gps_send_payload payload{};
    if (body.size() >= sizeof(payload.body))
        return OpStatus::InvalidValue;
    memcpy(payload.body, body.data(), body.size());

    desc->cmd = LIME_M4_GPS_SEND;
    WriteCommandData(*desc, payload);
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus status = WaitForResponse();
    if (status == OpStatus::Error)
    {
        // lime_Result and OpStatus share values
        const int32_t result = static_cast<int32_t>(desc->data[0]);
        if (result != 0)
        {
            lime::error("LA9310 M4: GPS send \"%s\" failed (%i)", body.c_str(), result);
            return static_cast<OpStatus>(result);
        }
    }
    return status;
}

OpStatus LA9310_FW_Impl::GetOTPLockStatus(bool& locked)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_OTP_GET_LOCK_STATUS;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus status = WaitForResponse();
    if (status == OpStatus::Error)
        return ReportError(OpStatus::NotSupported, "LA9310 M4: firmware does not support the OTP lock status check");
    if (status != OpStatus::Success)
        return status;

    otp_lock_status_payload response{};
    ReadCommandData(*desc, response);
    // lime_Result and OpStatus share values
    const int32_t result = static_cast<int32_t>(response.result);
    if (result != 0)
        return ReportError(static_cast<OpStatus>(result), "LA9310 M4: failed to read the OTP lock status");
    locked = response.locked != 0;
    return OpStatus::Success;
}

OpStatus LA9310_FW_Impl::ReloadEEPROMData(uint32_t& vcoCswModels)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    desc->cmd = LIME_M4_EEPROM_RELOAD;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    OpStatus status = WaitForResponse();
    if (status == OpStatus::Error)
        return ReportError(OpStatus::NotSupported, "LA9310 M4: firmware does not support reloading the EEPROM data");
    if (status != OpStatus::Success)
        return status;

    eeprom_reload_payload response{};
    ReadCommandData(*desc, response);
    // lime_Result and OpStatus share values
    const int32_t result = static_cast<int32_t>(response.result);
    if (result != 0)
        return ReportError(static_cast<OpStatus>(result), "LA9310 M4: failed to reload the EEPROM data");
    vcoCswModels = response.vco_csw_models;
    return OpStatus::Success;
}

// Runs a command whose response starts with the lime_Result
// @param optional Do not report an error if the firmware does not know the command
template<class Request, class Response>
static OpStatus RunResultCommand(
    LA9310_FW_Impl& fw, uint32_t cmd, const char* name, const Request& request, Response& response, bool optional = false)
{
    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*fw.pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = fw.CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    WriteCommandData(*desc, request);
    desc->cmd = cmd;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    // WaitForResponse() also reports a done command with a failed result as an error, only an error status means
    // the firmware doesn't know the command
    OpStatus result = fw.WaitForResponse();
    if (result == OpStatus::Error && desc->status != LA9310_SW_CMD_STATUS_DONE)
    {
        if (optional)
            return OpStatus::NotSupported;
        return ReportError(OpStatus::NotSupported, "LA9310 M4: firmware does not support the %s command", name);
    }
    if (result != OpStatus::Success && result != OpStatus::Error)
        return result;

    ReadCommandData(*desc, response);
    // lime_Result and OpStatus share values
    return static_cast<OpStatus>(static_cast<int32_t>(response.result));
}

OpStatus LA9310_FW_Impl::SetSPISpeed(const spi_speed_payload& request, spi_speed_status_payload& status)
{
    return RunResultCommand(*this, LIME_M4_SPI_SPEED, "SPI speed", request, status);
}

OpStatus LA9310_FW_Impl::SetI2CSpeed(const i2c_speed_payload& request, i2c_speed_status_payload& status)
{
    return RunResultCommand(*this, LIME_M4_I2C_SPEED, "I2C speed", request, status);
}

OpStatus LA9310_FW_Impl::SetUARTSpeed(const uart_speed_payload& request, uart_speed_status_payload& status)
{
    return RunResultCommand(*this, LIME_M4_UART_SPEED, "UART speed", request, status);
}

OpStatus LA9310_FW_Impl::ConfigureRxAGC(const rx_agc_config_payload& config, rx_agc_status_payload& status)
{
    return RunResultCommand(*this, LIME_M4_RX_AGC_CONFIG, "Rx AGC", config, status, true);
}

OpStatus LA9310_FW_Impl::GetRxAGCStatus(rx_agc_status_payload& status)
{
    return RunResultCommand(*this, LIME_M4_RX_AGC_GET_STATUS, "Rx AGC status", uint32_t{ 0 }, status, true);
}

OpStatus LA9310_FW_Impl::SetFrequencySX(
    bool isTx, double frequency_hz, sx_frequency_status_payload* status, bool* fractionNotSupported)
{
    if (fractionNotSupported)
        *fractionNotSupported = false;
    if (!(frequency_hz > 0 && frequency_hz < 1e12)) // the conversion to fixed point would overflow
        return ReportError(OpStatus::OutOfRange, "LA9310 M4: invalid %s LO frequency %f Hz", isTx ? "Tx" : "Rx", frequency_hz);
    const uint64_t frequency_q20 = static_cast<uint64_t>(frequency_hz * (1 << 20) + 0.5);

    // one command at a time, the descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return OpStatus::NotConnected;
    volatile la9310_sw_cmd_desc* desc = CommandDescriptor();
    if (!desc)
        return OpStatus::NotConnected;

    const sx_frequency_payload request{ isTx ? 1u : 0u, static_cast<uint32_t>(frequency_q20 & 0xFFFFF), frequency_q20 >> 20 };
    WriteCommandData(*desc, request);
    desc->cmd = LIME_M4_SET_FREQUENCY_SX;
    desc->status = LA9310_SW_CMD_STATUS_POSTED;

    // WaitForResponse() also reports a done command with a failed result as an error, only an error status means
    // the firmware doesn't know the command
    OpStatus result = WaitForResponse();
    if (result == OpStatus::Error && desc->status != LA9310_SW_CMD_STATUS_DONE)
        return OpStatus::NotSupported; // the caller falls back to tuning from the host, no error report
    if (result != OpStatus::Success && result != OpStatus::Error)
        return result;

    sx_frequency_status_payload response{};
    ReadCommandData(*desc, response);
    if (status)
        *status = response;
    // lime_Result and OpStatus share values
    const int32_t lime_result = static_cast<int32_t>(response.result);
    // firmware from before frequency_frac requires the field to be 0. The rest of the request is always valid.
    if (request.frequency_frac != 0 && lime_result == static_cast<int32_t>(OpStatus::InvalidValue))
    {
        if (fractionNotSupported)
            *fractionNotSupported = true;
        return OpStatus::NotSupported;
    }
    if (lime_result != 0)
        return ReportError(
            static_cast<OpStatus>(lime_result), "LA9310 M4: failed to set %s LO to %.3f Hz", isTx ? "Tx" : "Rx", frequency_hz);
    return OpStatus::Success;
}

OpStatus LA9310_FW_Impl::LMS7002MPoll(const lms7002m_poll_payload& request, lms7002m_poll_status_payload& status)
{
    static_assert(sizeof(lms7002m_poll_payload) <= sizeof(la9310_sw_cmd_desc::data));
    static_assert(sizeof(lms7002m_poll_status_payload) <= sizeof(la9310_sw_cmd_desc::data));
    return RunResultCommand(*this, LIME_M4_LMS7002M_POLL, "LMS7002M poll", request, status);
}

} // namespace lime

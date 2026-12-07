#include "comms/PCIe/LA9310_ControlCommandsPipe.h"

#include "comms/PCIe/LA9310_PCIe.h"
#include "limesuiteng/Logger.h"
#include "chips/LA9310/firmware/m4_commands.h"
#include "chips/LA9310/firmware/m4_events.h"
#include "chips/LA9310/firmware/la9310_host_if.h"

#include <chrono>
#include <cstring>

using namespace lime;

LA9310_ControlCommandsPipe::LA9310_ControlCommandsPipe(std::shared_ptr<LA9310_PCIe> port)
    : port(port)
{
}

int LA9310_ControlCommandsPipe::Write(const uint8_t* data, std::size_t length, int timeout_ms)
{
    return -1;
}

int LA9310_ControlCommandsPipe::Read(uint8_t* data, std::size_t length, int timeout_ms)
{
    return -1;
}

OpStatus LA9310_ControlCommandsPipe::RunControlCommand(uint8_t* request, uint8_t* response, size_t length, int timeout_ms)
{
    constexpr size_t maxWords = LA9310_SW_CMD_DATA_SIZE;
    if (length > maxWords * sizeof(uint32_t))
        return OpStatus::InvalidValue;

    // the command descriptor is shared by every program that uses the device
    const LimePCIe::InterfaceClaim claim(*port, PCIeInterface::Control);
    if (!claim)
        return claim.Status();
    volatile la9310_sw_cmd_desc* desc = port->GetCommandDescriptor();
    if (!desc)
        return ReportError(OpStatus::NotConnected,
            "%s: the M4 firmware is not running or has no host command interface",
            port->GetPathName().c_str());

    // whole 32 bit words, a partial last one is padded with zeroes
    const size_t words = (length + sizeof(uint32_t) - 1) / sizeof(uint32_t);
    uint32_t packet[maxWords]{};
    memcpy(packet, request, length);

    desc->cmd = LIME_M4_LMS64C_PACKET;
    for (size_t i = 0; i < words; ++i)
        desc->data[i] = packet[i];

    const auto start = std::chrono::steady_clock::now();
    desc->status = LA9310_SW_CMD_STATUS_POSTED;
    OpStatus status = port->SendSignal(LA9310_SIGNALS::HOST_COMMAND_POSTED);
    if (status != OpStatus::Success)
        return ReportError(status, "%s: failed to post the control command", port->GetPathName().c_str());

    while (desc->status == LA9310_SW_CMD_STATUS_POSTED || desc->status == LA9310_SW_CMD_STATUS_IN_PROGRESS)
    {
        if (std::chrono::steady_clock::now() - start > std::chrono::milliseconds(timeout_ms))
            return ReportError(
                OpStatus::Timeout, "%s: control command 0x%02X timeout", port->GetPathName().c_str(), packet[0] & 0xFF);
    }

    for (size_t i = 0; i < words; ++i)
        packet[i] = desc->data[i];
    memcpy(response, packet, length);
    return desc->status == LA9310_SW_CMD_STATUS_DONE ? OpStatus::Success : OpStatus::Error;
}

OpStatus LA9310_ControlCommandsPipe::RunControlCommand(uint8_t* data, size_t length, int timeout_ms)
{
    return RunControlCommand(data, data, length, timeout_ms);
}

#include "comms/PCIe/LimePCIe_ControlCommandsPipe.h"

#include "limesuiteng/Logger.h"
#include "drivers/linux/limepcie/litepcie/litepcie_ioctl.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

using namespace lime;

namespace {
constexpr size_t PacketWords = LITEPCIE_CONTROL_SIZE / sizeof(uint32_t);

/// @brief Whole 32 bit words of a packet of the given length, a partial last one is padded with zeroes.
constexpr size_t Words(size_t length)
{
    return (length + sizeof(uint32_t) - 1) / sizeof(uint32_t);
}
} // namespace

LimePCIe_ControlCommandsPipe::LimePCIe_ControlCommandsPipe(std::shared_ptr<LimePCIe> port)
    : port(port)
    , csrMapping()
{
}

LimePCIe_ControlCommandsPipe::~LimePCIe_ControlCommandsPipe()
{
    LimePCIe::UnmapResource(csrMapping);
}

volatile uint32_t* LimePCIe_ControlCommandsPipe::Registers()
{
    if (!csrMapping.vaddr)
    {
        PCIeResourceInfo csr;
        if (port->FindResource("bar0", csr) != OpStatus::Success || csr.size < LITEPCIE_CONTROL_CSR_OFFSET + LITEPCIE_CONTROL_SIZE)
        {
            lime::error("%s: the device has no control registers", port->GetPathName().c_str());
            return nullptr;
        }
        if (port->MapResource(csr, csrMapping) != OpStatus::Success)
            return nullptr;
    }
    return reinterpret_cast<volatile uint32_t*>(static_cast<uint8_t*>(csrMapping.vaddr) + LITEPCIE_CONTROL_CSR_OFFSET);
}

OpStatus LimePCIe_ControlCommandsPipe::WaitResponse(volatile uint32_t* regs, int timeout_ms)
{
    // Most responses come within microseconds, poll without sleeping at first, but don't burn the CPU on slow ones
    const auto start = std::chrono::steady_clock::now();
    const auto deadline = start + std::chrono::milliseconds(std::max(timeout_ms, 0));
    while ((regs[0] & LITEPCIE_CONTROL_STATUS_MASK) == 0)
    {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
            return OpStatus::Timeout;
        if (now - start < std::chrono::microseconds(200))
            std::this_thread::yield();
        else
            std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    return OpStatus::Success;
}

OpStatus LimePCIe_ControlCommandsPipe::RunControlCommand(uint8_t* request, uint8_t* response, size_t length, int timeout_ms)
{
    if (length > LITEPCIE_CONTROL_SIZE)
        return OpStatus::InvalidValue;

    const LimePCIe::InterfaceClaim claim(*port, PCIeInterface::Control);
    if (!claim)
        return claim.Status();
    volatile uint32_t* regs = Registers();
    if (!regs)
        return OpStatus::NotSupported;

    uint32_t packet[PacketWords]{};
    memcpy(packet, request, length);
    for (size_t i = 0; i < Words(length); ++i)
        regs[i] = packet[i];

    if (WaitResponse(regs, timeout_ms) != OpStatus::Success)
        return ReportError(OpStatus::Timeout, "%s: control command 0x%02X timeout", port->GetPathName().c_str(), packet[0] & 0xFF);

    for (size_t i = 0; i < Words(length); ++i)
        packet[i] = regs[i];
    memcpy(response, packet, length);
    return OpStatus::Success;
}

OpStatus LimePCIe_ControlCommandsPipe::RunControlCommand(uint8_t* data, size_t length, int timeout_ms)
{
    return RunControlCommand(data, data, length, timeout_ms);
}

int LimePCIe_ControlCommandsPipe::Write(const uint8_t* data, std::size_t length, int timeout_ms)
{
    if (length > LITEPCIE_CONTROL_SIZE)
        return -1;
    const LimePCIe::InterfaceClaim claim(*port, PCIeInterface::Control, std::chrono::milliseconds(timeout_ms));
    volatile uint32_t* regs = claim ? Registers() : nullptr;
    if (!regs)
        return -1;
    uint32_t packet[PacketWords]{};
    memcpy(packet, data, length);
    for (size_t i = 0; i < Words(length); ++i)
        regs[i] = packet[i];
    return length;
}

int LimePCIe_ControlCommandsPipe::Read(uint8_t* data, std::size_t length, int timeout_ms)
{
    if (length > LITEPCIE_CONTROL_SIZE)
        return -1;
    memset(data, 0, length);
    const LimePCIe::InterfaceClaim claim(*port, PCIeInterface::Control, std::chrono::milliseconds(timeout_ms));
    volatile uint32_t* regs = claim ? Registers() : nullptr;
    if (!regs)
        return -1;
    if (WaitResponse(regs, timeout_ms) != OpStatus::Success)
        ReportError(OpStatus::Timeout, "CMD %02X Read timeout", regs[0] & 0xFF);
    uint32_t packet[PacketWords]{};
    for (size_t i = 0; i < Words(length); ++i)
        packet[i] = regs[i];
    memcpy(data, packet, length);
    return length;
}

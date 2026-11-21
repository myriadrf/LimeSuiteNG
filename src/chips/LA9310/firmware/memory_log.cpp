#include "memory_log.h"

#include "comms/PCIe/LA9310_PCIe.h"
#include "drivers/linux/la9310_limesdr/common_headers/la9310_host_if.h"
#include "limesuiteng/Logger.h"

namespace lime {

LA9310_MemoryLog::LA9310_MemoryLog(std::shared_ptr<LA9310_PCIe> port)
    : port(port)
{
}

OpStatus LA9310_MemoryLog::Read(std::string& log)
{
    if (!port)
        return OpStatus::NotConnected;

    volatile MemoryLog_hif* hif =
        static_cast<volatile MemoryLog_hif*>(port->FindM4HostInterface(LA9310_HIF_MEMORY_LOG, sizeof(MemoryLog_hif)));
    if (!hif)
        return OpStatus::NotSupported;

    const uint32_t size = hif->buffer_size;
    if (size == 0)
        return OpStatus::Success;
    const volatile char* buffer = static_cast<const volatile char*>(port->M4AddressToHost(hif->buffer_addr, size));
    if (!buffer)
        return ReportError(OpStatus::InvalidValue,
            "LA9310 memory log buffer @ 0x%08X, size %u is not in mapped memory",
            static_cast<uint32_t>(hif->buffer_addr),
            size);

    const uint32_t produced = hif->produced;
    uint32_t consumed = hif->host_consumed;
    if (produced >= size || consumed >= size)
        consumed = produced; // corrupted positions, skip to the latest

    // An overflow isn't detectable: messages older than one buffer's length are lost
    const uint32_t count = (produced + size - consumed) % size;
    log.reserve(log.size() + count);
    for (uint32_t i = 0; i < count; ++i)
    {
        const char c = buffer[consumed];
        if (c != '\0')
            log.push_back(c);
        consumed = (consumed + 1) % size;
    }
    hif->host_consumed = consumed;
    return OpStatus::Success;
}

} // namespace lime

#include "LA9310_PCIe.h"

#include "limesuiteng/Logger.h"

#include <assert.h>
#include <cstddef>
#include <errno.h>
#include <atomic>
#include <iostream>
#include <cerrno>
#include <cstring>
#include <thread>
#include "protocols/LMS64CProtocol.h"
#include "chips/LA9310/firmware/m4_commands.h"
#include "chips/LA9310/firmware/m4_events.h"

#include "chips/LA9310/firmware/la9310_host_if.h"

#ifdef __unix__
    #include <unistd.h>
    #include <fcntl.h>
    #include <poll.h>
    #include <sys/mman.h>
    #include <sys/ioctl.h>
#endif

#if 0 // print debug messages
    #define printf_dbg_log(...) \
        do \
        { \
            printf(__VA_ARGS__); \
        } while (0)
#else
    #define printf_dbg_log(format, ...)
#endif

using namespace std;
using namespace lime;
using namespace std::literals::string_literals;

LA9310_PCIe::LA9310_PCIe()
    : LimePCIe()
    , commandDescriptor(nullptr)
    , reloadCommandDescriptor(nullptr)
    , resourceIndex{}
{
}

LA9310_PCIe::~LA9310_PCIe()
{
    Close();
}

OpStatus LA9310_PCIe::Open(const std::filesystem::path& deviceFilename, uint32_t flags)
{
    OpStatus status = LimePCIe::Open(deviceFilename, flags);
    if (status != OpStatus::Success)
        return status;
    if (GetBackend() != Backend::LA9310)
    {
        lime::error("LA9310_PCIe: %s is not an LA9310 device", deviceFilename.c_str());
        LimePCIe::Close();
        return OpStatus::NotSupported;
    }

    static constexpr std::array<const char*, LA9310_BAR_COUNT> barNames{
        LA9310_RESOURCE_BAR0, LA9310_RESOURCE_BAR1, LA9310_RESOURCE_BAR2
    };
    for (int bar = 0; bar < LA9310_BAR_COUNT; ++bar)
    {
        PCIeResourceInfo resource;
        status = FindResource(barNames[bar], resource);
        if (status == OpStatus::Success)
            status = MapResource(resource, mapped_ranges[bar]);
        if (status != OpStatus::Success)
        {
            lime::error("LA9310_PCIe: %s: can't map %s", deviceFilename.c_str(), barNames[bar]);
            Close();
            return status;
        }
        resourceIndex[bar] = resource.index;
    }

    // not an error, the M4 firmware might not be loaded yet
    ReinitHostInterface();

    // ClearEvents(0xFFFFFFFF);

    return OpStatus::Success;
}

void LA9310_PCIe::Close()
{
    for (mmaped_resource& resource : mapped_ranges)
        UnmapResource(resource);
    commandDescriptor = nullptr;
    reloadCommandDescriptor = nullptr;

    LimePCIe::Close();
}

mmaped_resource LA9310_PCIe::GetBar(LA9310_Bar bar) const
{
    return mapped_ranges.at(bar);
}

OpStatus LA9310_PCIe::SendSignal(uint32_t bitIndex)
{
    auto csr = GetCSRAccess(LA9310_BAR0);
    return csr->iowrite32(bitIndex, 0x1FC0000); // MSIIR
}

volatile void* LA9310_PCIe::M4AddressToHost(uint32_t address, size_t size) const
{
    struct M4Memory {
        uint32_t address;
        LA9310_Bar bar;
    };
    static constexpr std::array<M4Memory, 2> memories{ {
        { 0x1F800000, LA9310_BAR1 }, // TCML
        { 0x20000000, LA9310_BAR2 }, // TCMU
    } };

    for (const M4Memory& memory : memories)
    {
        const mmaped_resource& resource = mapped_ranges[memory.bar];
        if (!resource.vaddr || address < memory.address)
            continue;
        const size_t offset = address - memory.address;
        if (offset >= resource.size || size > resource.size - offset)
            continue;
        return static_cast<volatile uint8_t*>(resource.vaddr) + offset;
    }
    return nullptr;
}

static_assert(offsetof(la9310_legacy_hif, hif_ver) == 0x4, "legacy host interface layout");
static_assert(offsetof(la9310_legacy_hif, sw_cmd_desc) == 0x240, "legacy host interface layout");
static_assert(sizeof(la9310_legacy_hif) == 808, "legacy host interface layout");

static constexpr size_t DCR_SCRATCHRW_offset = 0x1E00000 + 0x200;

volatile void* LA9310_PCIe::FindM4HostInterface(uint32_t type, size_t size)
{
    const mmaped_resource& ccsr = mapped_ranges[LA9310_BAR0];
    if (!ccsr.vaddr || ccsr.size < DCR_SCRATCHRW_offset + 32 * sizeof(uint32_t))
        return nullptr;
    const volatile uint32_t* scratch =
        reinterpret_cast<const volatile uint32_t*>(static_cast<const uint8_t*>(ccsr.vaddr) + DCR_SCRATCHRW_offset);

    // Firmware that predates the table has LA9310_LEGACY_HIF_OFFSET in this register, it's not an M4 address
    const uint32_t tableAddress = scratch[LA9310_SCRATCH_HIF_TABLE_ADDR];
    if (tableAddress == 0)
        return nullptr;

    // the table ends with a LA9310_HIF_NONE entry
    for (size_t i = 0; i < LA9310_HIF_TABLE_MAX_ENTRIES; ++i)
    {
        const volatile la9310_hif_entry* entry = static_cast<const volatile la9310_hif_entry*>(
            M4AddressToHost(tableAddress + i * sizeof(la9310_hif_entry), sizeof(la9310_hif_entry)));
        if (!entry)
            return nullptr;
        const uint32_t entryType = entry->type;
        if (entryType == LA9310_HIF_NONE)
            break;
        if (entryType == type)
            return M4AddressToHost(entry->address, size);
    }
    return nullptr;
}

volatile la9310_sw_cmd_desc* LA9310_PCIe::FindLegacyCommandDescriptor()
{
    const mmaped_resource& ccsr = mapped_ranges[LA9310_BAR0];
    const mmaped_resource& tcml = mapped_ranges[LA9310_BAR1];
    if (!ccsr.vaddr || ccsr.size < DCR_SCRATCHRW_offset + 32 * sizeof(uint32_t) || !tcml.vaddr ||
        tcml.size < LA9310_LEGACY_HIF_OFFSET + sizeof(la9310_legacy_hif))
        return nullptr;
    const volatile uint32_t* scratch =
        reinterpret_cast<const volatile uint32_t*>(static_cast<const uint8_t*>(ccsr.vaddr) + DCR_SCRATCHRW_offset);
    volatile la9310_legacy_hif* hif =
        reinterpret_cast<volatile la9310_legacy_hif*>(static_cast<uint8_t*>(tcml.vaddr) + LA9310_LEGACY_HIF_OFFSET);

    // The same checks as the host software that predates the host interface table
    if (scratch[LA9310_SCRATCH_LEGACY_HIF_SIZE] < sizeof(la9310_legacy_hif) || hif->hif_ver != LA9310_LEGACY_HIF_VERSION)
        return nullptr;
    return &hif->sw_cmd_desc;
}

OpStatus LA9310_PCIe::ReinitHostInterface()
{
    commandDescriptor =
        static_cast<volatile la9310_sw_cmd_desc*>(FindM4HostInterface(LA9310_HIF_COMMAND, sizeof(la9310_sw_cmd_desc)));
    // Firmware that predates the table can still be checked and reloaded
    reloadCommandDescriptor = commandDescriptor ? commandDescriptor : FindLegacyCommandDescriptor();
    return commandDescriptor ? OpStatus::Success : OpStatus::NotSupported;
}

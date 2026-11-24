#include "M4_loader.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <thread>

#include "limesuiteng/Logger.h"
#include "protocols/LMSBoards.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "drivers/linux/la9310_limesdr/common_headers/la9310_host_if.h"
#include "drivers/linux/la9310_limesdr/common_headers/la9310_pci_def.h"

namespace lime {

namespace {

static_assert(sizeof(M4_BootHeader) == 8 * sizeof(uint32_t), "it's written to the device as is");

constexpr uint32_t BOOT_PREAMBLE = 0xAA55AA55;
constexpr uint32_t TCML_ADDRESS = 0x1F800000;
constexpr size_t MAX_IMAGE_SIZE = 0x20000; // TCML size

constexpr uint32_t BOOT_FLAG_BYPASS_PLUGIN = 1u << 16;
constexpr uint32_t BOOT_FLAG_BYPASS_EDMA = 1u << 0; // Boot code copies the image using memcpy

// CCSR (BAR0) offsets
constexpr uint32_t DCR_offset = 0x1E00000;
constexpr uint32_t SCRATCHRW_offset = DCR_offset + 0x200;
constexpr uint32_t BOOT_STAGE_offset = SCRATCHRW_offset + LA9310_BOOT_HSHAKE_SCRATCH_REG * sizeof(uint32_t);
constexpr uint32_t AMBA_ERROR_RESPONSE_offset = PCIE_RHOM_DBI_BASE + AMBA_ERROR_RESPONSE_DEFAULT_OFF;
// TCMU (BAR2) offset of the boot header that the boot code polls for
constexpr uint32_t BOOT_HEADER_offset = 0x0;

constexpr auto BOOT_STAGE_TIMEOUT = std::chrono::milliseconds(1000); // usually M4 responds in <40ms

OpStatus InvalidImage(const char* reason)
{
    lime::error("Arm M4 firmware image is invalid: %s", reason);
    return OpStatus::InvalidValue;
}

template<typename T> volatile T* Register(const mmaped_region& bar, size_t offset)
{
    if (!bar.vaddr || offset + sizeof(T) > bar.size)
        return nullptr;
    return reinterpret_cast<volatile T*>(static_cast<uint8_t*>(bar.vaddr) + offset);
}

bool IsInsideImage(std::span<const char> image, uint32_t offset, uint32_t size)
{
    return offset <= image.size() && size <= image.size() - offset;
}

// Firmware metadata wire format, Arm M4 firmware include/firmware_metadata.h
constexpr uint32_t FIRMWARE_METADATA_MAGIC = 0x4154454D; // "META" when read as bytes
constexpr size_t FIRMWARE_METADATA_offset = sizeof(M4_BootHeader); // right after the boot header
constexpr size_t FIRMWARE_METADATA_FIELD_HEADER_SIZE = 4; // uint16_t type, uint16_t next_field_offset

enum FirmwareMetadataType : uint16_t {
    FIRMWARE_METADATA_END = 0,
    FIRMWARE_METADATA_GIT_REVISION = 1,
    FIRMWARE_METADATA_PRODUCT_ID = 2,
    FIRMWARE_METADATA_VERSION = 3,
    FIRMWARE_METADATA_DESCRIPTION = 4,
};

template<typename T> T ReadLE(std::span<const char> data, size_t offset)
{
    T value{};
    std::memcpy(&value, data.data() + offset, sizeof(T));
    return value;
}

OpStatus InvalidMetadata(const char* reason)
{
    lime::warning("Arm M4 firmware metadata is malformed: %s", reason);
    return OpStatus::InvalidValue;
}

} // namespace

std::string M4_FirmwareMetadata::ToString() const
{
    std::string text;
    auto append = [&text](const std::string& field) {
        if (!text.empty())
            text += ", ";
        text += field;
    };
    if (description)
        append("\"" + *description + "\"");
    if (version)
    {
        const auto& v = *version;
        append("version " + std::to_string(v[0]) + "." + std::to_string(v[1]) + "." + std::to_string(v[2]) + "." +
               std::to_string(v[3]));
    }
    if (gitRevision)
    {
        char hash[16];
        std::snprintf(hash, sizeof(hash), "%08x", *gitRevision);
        append(std::string("git revision ") + (*gitRevision ? hash : "unknown"));
    }
    if (productId)
        append("product ID " + std::to_string(*productId) + " (" + std::string(GetDeviceName(static_cast<eLMS_DEV>(*productId))) +
               ")");
    if (text.empty())
        text = "no fields";
    return text;
}

OpStatus ParseM4FirmwareMetadata(std::span<const char> image, std::optional<M4_FirmwareMetadata>& metadata)
{
    metadata.reset();

    // A raw binary has no boot header, so there's no metadata after it either
    if (image.size() < FIRMWARE_METADATA_offset + sizeof(uint32_t) || ReadLE<uint32_t>(image, 0) != BOOT_PREAMBLE)
        return OpStatus::Success;
    if (ReadLE<uint32_t>(image, FIRMWARE_METADATA_offset) != FIRMWARE_METADATA_MAGIC)
        return OpStatus::Success;

    M4_FirmwareMetadata result;
    size_t offset = FIRMWARE_METADATA_offset + sizeof(uint32_t);
    while (true)
    {
        if (!IsInsideImage(image, offset, FIRMWARE_METADATA_FIELD_HEADER_SIZE))
            return InvalidMetadata("field list is truncated");

        const uint16_t type = ReadLE<uint16_t>(image, offset);
        const uint16_t nextFieldOffset = ReadLE<uint16_t>(image, offset + sizeof(uint16_t));
        if (type == FIRMWARE_METADATA_END)
            break;

        // Every field but the last one has to move forward, which also guarantees the loop ends
        if (nextFieldOffset < FIRMWARE_METADATA_FIELD_HEADER_SIZE || nextFieldOffset % 4 != 0)
            return InvalidMetadata("field has an invalid size");
        if (!IsInsideImage(image, offset, nextFieldOffset))
            return InvalidMetadata("field is out of bounds");

        const std::span<const char> data =
            image.subspan(offset + FIRMWARE_METADATA_FIELD_HEADER_SIZE, nextFieldOffset - FIRMWARE_METADATA_FIELD_HEADER_SIZE);
        switch (type)
        {
        case FIRMWARE_METADATA_GIT_REVISION:
            if (data.size() < sizeof(uint32_t))
                return InvalidMetadata("git revision field is too short");
            result.gitRevision = ReadLE<uint32_t>(data, 0);
            break;
        case FIRMWARE_METADATA_PRODUCT_ID:
            if (data.size() < sizeof(uint16_t))
                return InvalidMetadata("product ID field is too short");
            result.productId = ReadLE<uint16_t>(data, 0);
            break;
        case FIRMWARE_METADATA_VERSION: {
            if (data.size() < 4)
                return InvalidMetadata("version field is too short");
            std::array<uint8_t, 4> version;
            std::memcpy(version.data(), data.data(), version.size());
            result.version = version;
            break;
        }
        case FIRMWARE_METADATA_DESCRIPTION: {
            const auto end = std::find(data.begin(), data.end(), '\0');
            if (end == data.end())
                return InvalidMetadata("description is not terminated");
            result.description = std::string(data.begin(), end);
            break;
        }
        default:
            // Field types added after this reader was written are skipped
            break;
        }
        offset += nextFieldOffset;
    }

    metadata = std::move(result);
    return OpStatus::Success;
}

OpStatus VerifyM4FirmwareMetadata(std::span<const char> image, uint16_t expectedProductId, bool force)
{
    std::optional<M4_FirmwareMetadata> metadata;
    if (ParseM4FirmwareMetadata(image, metadata) != OpStatus::Success)
        return OpStatus::Success; // already warned, the image may still boot

    if (!metadata)
    {
        lime::debug("Arm M4 firmware image has no metadata");
        return OpStatus::Success;
    }

    lime::info("Arm M4 firmware: %s", metadata->ToString().c_str());

    if (metadata->productId && *metadata->productId != expectedProductId)
    {
        const std::string productName(GetDeviceName(static_cast<eLMS_DEV>(*metadata->productId)));
        const std::string expectedName(GetDeviceName(static_cast<eLMS_DEV>(expectedProductId)));
        if (!force)
        {
            lime::error("Arm M4 firmware is built for product ID %u (%s), but the device is product ID %u (%s)",
                *metadata->productId,
                productName.c_str(),
                expectedProductId,
                expectedName.c_str());
            return OpStatus::InvalidValue;
        }
        lime::warning("Arm M4 firmware is built for product ID %u (%s), but the device is product ID %u (%s), forced to use it",
            *metadata->productId,
            productName.c_str(),
            expectedProductId,
            expectedName.c_str());
    }
    return OpStatus::Success;
}

OpStatus ParseM4Firmware(std::span<const char> image, M4_BootHeader& header)
{
    if (image.empty())
        return InvalidImage("empty file");
    if (image.size() > MAX_IMAGE_SIZE)
        return InvalidImage("firmware image larger than TCML");

    uint32_t preamble = 0;
    if (image.size() >= sizeof(preamble))
        std::memcpy(&preamble, image.data(), sizeof(preamble));

    if (preamble == BOOT_PREAMBLE)
    {
        if (image.size() < sizeof(header))
            return InvalidImage("boot header is truncated");
        std::memcpy(&header, image.data(), sizeof(header));
        if (!IsInsideImage(image, header.bl_src_offset, header.bl_size))
            return InvalidImage("firmware source offset is out of bounds");
        if (header.plugin_size && !IsInsideImage(image, header.plugin_offset, header.plugin_size))
            return InvalidImage("plugin source offset is out of bounds");
    }
    else
    {
        header.preamble = BOOT_PREAMBLE;
        header.plugin_size = 0;
        header.plugin_offset = 0;
        header.bl_size = image.size();
        header.bl_src_offset = 0;
        header.bl_dest = TCML_ADDRESS;
        header.bl_entry = TCML_ADDRESS;
        header.reserved = BOOT_FLAG_BYPASS_PLUGIN;
    }

    header.reserved |= BOOT_FLAG_BYPASS_EDMA;
    return OpStatus::Success;
}

OpStatus ParseM4BootImage(std::span<const char> image, size_t maxSize, M4_BootHeader& header)
{
    if (image.empty())
        return InvalidImage("empty file");

    uint32_t preamble = 0;
    if (image.size() >= sizeof(preamble))
        std::memcpy(&preamble, image.data(), sizeof(preamble));
    if (preamble != BOOT_PREAMBLE)
        return InvalidImage("missing boot header");

    if (image.size() > maxSize)
    {
        lime::error("Arm M4 boot image is invalid: %zu bytes do not fit in %zu bytes of memory", image.size(), maxSize);
        return OpStatus::OutOfRange;
    }

    OpStatus status = ParseM4Firmware(image, header);
    if (status != OpStatus::Success)
        return status;

    if (header.bl_size == 0)
        return InvalidImage("boot header has no firmware");
    return OpStatus::Success;
}

M4_loader::M4_loader(std::shared_ptr<LA9310_PCIe> port)
    : port(port)
{
    const mmaped_region ccsr = port->GetBar(LA9310_WINDOW_BAR0);
    const mmaped_region tcmu = port->GetBar(LA9310_WINDOW_BAR2);

    bootStage = Register<uint32_t>(ccsr, BOOT_STAGE_offset);
    ambaErrorResponse = Register<uint32_t>(ccsr, AMBA_ERROR_RESPONSE_offset);
    bootHeader = Register<M4_BootHeader>(tcmu, BOOT_HEADER_offset);
}

OpStatus M4_loader::WaitForBootStage(uint32_t stage)
{
    const auto deadline = std::chrono::steady_clock::now() + BOOT_STAGE_TIMEOUT;
    uint32_t value = *bootStage;
    while (value < stage)
    {
        if (std::chrono::steady_clock::now() >= deadline)
        {
            lime::error("Arm M4 firmware boot timeout, boot stage %u, expected %u", value, stage);
            return OpStatus::Timeout;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        value = *bootStage;
    }
    return OpStatus::Success;
}

OpStatus M4_loader::VerifyHostInterface()
{
    // The firmware has published its host interface table by now
    if (port->ReinitHostInterface() != OpStatus::Success)
    {
        lime::error("Arm M4 firmware is not compatible, it doesn't provide a host command interface");
        return OpStatus::Error;
    }
    return OpStatus::Success;
}

OpStatus M4_loader::Load(std::span<const char> image)
{
    if (!bootStage || !ambaErrorResponse || !bootHeader)
    {
        lime::error("Arm M4 firmware: device memory is not mapped");
        return OpStatus::NotConnected;
    }

    M4_BootHeader header;
    OpStatus status = ParseM4Firmware(image, header);
    if (status != OpStatus::Success)
        return status;

    // The boot code copies the image into TCML, so it's needed only until the firmware has started.
    // Uncached, so the image needs no cache maintenance on its way to the device.
    DMA_Buffer staging;
    status = port->AllocDMABuffer(image.size(), staging, LA9310_DMAPool::Uncached);
    if (status != OpStatus::Success)
    {
        lime::error("Arm M4 firmware: no DMA memory to stage the image in");
        return status;
    }
    struct FreeStaging {
        LA9310_PCIe& port;
        const DMA_Buffer& buffer;
        ~FreeStaging() { port.FreeDMABuffer(buffer); }
    } freeStaging{ *port, staging };

    std::memcpy(staging.va<void>(), image.data(), image.size());
    status = port->DMA_SyncForDevice(staging);
    if (status != OpStatus::Success)
        return status;

    // The boot code reads the offsets relative to the PCIe outbound window
    const uint32_t windowOffset = staging.endpoint_pa() - PCI_OUTBOUND_WINDOW_BASE_ADDR;
    header.bl_src_offset += windowOffset;
    if (header.plugin_size)
        header.plugin_offset += windowOffset;

    // The image has to be in memory before the boot is initiated. The BARs are mapped uncached, so the register
    // accesses below stay in program order.
    std::atomic_thread_fence(std::memory_order_seq_cst);

    // NXP erratum A-008822
    *ambaErrorResponse = AMBA_ERROR_RESPONSE_DEFAULT_VALUE;

    *bootStage = NONE;

    bootHeader->plugin_size = header.plugin_size;
    bootHeader->plugin_offset = header.plugin_offset;
    bootHeader->bl_src_offset = header.bl_src_offset;
    bootHeader->bl_size = header.bl_size;
    bootHeader->bl_dest = header.bl_dest;
    bootHeader->bl_entry = header.bl_entry;
    bootHeader->reserved = header.reserved;
    // The boot code polls for the preamble, so it has to be written last, this initiates the boot
    bootHeader->preamble = header.preamble;

    // Firmware asks for clock configuration. The host has nothing to configure, and lets the firmware continue.
    status = WaitForBootStage(LA9310_HOST_START_CLOCK_CONFIG);
    if (status != OpStatus::Success)
        return status;
    if (*bootStage < LA9310_HOST_COMPLETE_CLOCK_CONFIG)
        *bootStage = LA9310_HOST_COMPLETE_CLOCK_CONFIG;

    status = WaitForBootStage(LA9310_HOST_START_DRIVER_INIT);
    if (status != OpStatus::Success)
        return status;

    status = VerifyHostInterface();
    if (status != OpStatus::Success)
        return status;

    // The firmware has set up its events interface by now, the driver has to find it
    return port->ReinitEvents();
}

} // namespace lime

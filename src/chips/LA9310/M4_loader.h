#ifndef LIME_M4_loader_H
#define LIME_M4_loader_H

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include "limesuiteng/OpStatus.h"

namespace lime {

class LA9310_PCIe;

/// @brief The boot header that the LA9310 boot code polls for at the start of TCMU.
struct M4_BootHeader {
    uint32_t preamble;
    uint32_t plugin_size;
    uint32_t plugin_offset;
    uint32_t bl_size;
    uint32_t bl_src_offset;
    uint32_t bl_dest;
    uint32_t bl_entry;
    uint32_t reserved;
};

/// @brief Determines the boot header of an Arm M4 firmware image.
/// An image that starts with the boot preamble provides its own header, otherwise the image is a raw binary that runs from TCML.
/// @param image The firmware image.
/// @param header The boot header, its offsets are relative to the start of the image.
/// @return InvalidValue if the image is malformed.
OpStatus ParseM4Firmware(std::span<const char> image, M4_BootHeader& header);

/// @brief Validates an Arm M4 boot image for the boot EEPROM, which the LA9310 boot ROM reads from offset 0.
/// Unlike ParseM4Firmware(), a raw binary is rejected, because the boot ROM needs the image to provide its own boot header.
/// @param image The boot image.
/// @param maxSize The space available for the image.
/// @param header The boot header, its offsets are relative to the start of the image.
/// @return InvalidValue if the image is malformed or has no boot header, OutOfRange if it is larger than maxSize.
OpStatus ParseM4BootImage(std::span<const char> image, size_t maxSize, M4_BootHeader& header);

/// @brief The optional build information that the firmware build places right after the boot header.
/// Its layout is defined by include/firmware_metadata.h of the Arm M4 firmware project. Each field is optional.
struct M4_FirmwareMetadata {
    std::optional<uint16_t> productId; ///< eLMS_DEV board ID the firmware is built for
    std::optional<std::array<uint8_t, 4>> version; ///< major, minor, patch, revision
    std::optional<uint32_t> gitRevision; ///< first 8 hex digits of the commit hash, 0 if unknown
    std::optional<std::string> description;

    /// @brief The fields that are present, as human readable text.
    std::string ToString() const;
};

/// @brief Reads the firmware metadata block of an Arm M4 image.
/// Only an image that provides its own boot header can have the metadata block.
/// @param image The firmware or boot image.
/// @param metadata Set to the metadata when the image has a metadata block, reset otherwise.
/// @return Success if the image has a well formed metadata block or none at all, InvalidValue if the block is malformed.
OpStatus ParseM4FirmwareMetadata(std::span<const char> image, std::optional<M4_FirmwareMetadata>& metadata);

/// @brief Logs the firmware metadata of an Arm M4 image, and checks that the image is built for the expected product.
/// A missing or malformed metadata block is not an error, the image may predate it.
/// @param image The firmware or boot image.
/// @param expectedProductId The eLMS_DEV board ID of the device the image is going to.
/// @param force Accept an image built for a different product, with a warning.
/// @return InvalidValue if the metadata names a different product, unless forced.
OpStatus VerifyM4FirmwareMetadata(std::span<const char> image, uint16_t expectedProductId, bool force = false);

/// @brief Boots the Arm M4 core from a firmware image in the host's memory.
/// The core has to be waiting for a boot header, either after a device reset or after entering the firmware reload mode.
class M4_loader
{
  public:
    M4_loader(std::shared_ptr<LA9310_PCIe> port);

    /// @brief Boots the image and runs the handshake with the started firmware.
    OpStatus Load(std::span<const char> image);

  private:
    OpStatus WaitForBootStage(uint32_t stage);
    OpStatus VerifyHostInterface();

    std::shared_ptr<LA9310_PCIe> port;
    // Device registers and memory, accessed through the mapped BARs. Null if the BAR isn't mapped.
    volatile uint32_t* bootStage; // boot handshake scratch register
    volatile uint32_t* ambaErrorResponse;
    volatile M4_BootHeader* bootHeader;
};

} // namespace lime

#endif

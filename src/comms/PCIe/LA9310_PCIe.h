#ifndef LIME_LA9310_PCIe_lime_H
#define LIME_LA9310_PCIe_lime_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"

#include <cstdint>
#include <filesystem>
#include <vector>
#include <string>
#include <array>

#include "comms/PCIe/LimePCIe.h"
#include "comms/DMA_Buffer.h"

#include "drivers/linux/limepcie/la9310/la9310_ioctl.h"

struct la9310_sw_cmd_desc;

/// @brief The LA9310's BARs, the driver's memory resources LA9310_RESOURCE_BAR0..2 ("bar0".."bar2").
enum LA9310_Bar : uint8_t {
    LA9310_BAR0, ///< CCSR
    LA9310_BAR1, ///< M4 TCML
    LA9310_BAR2, ///< M4 TCMU, VSPA DMEM
    LA9310_BAR_COUNT
};

namespace lime {

/// @brief Class for communicating with an LA9310 based device (the limepcie driver's la9310 backend).
/// The DMA buffers are allocated with LimePCIe::AllocDMABuffer().
class LIME_API LA9310_PCIe : public LimePCIe
{
  public:
    LA9310_PCIe();
    virtual ~LA9310_PCIe();

    /// @brief Opens the specified PCIe device for communications.
    /// @param deviceFilename The filename of the device to open.
    /// @param flags The flags to pass to `open()`.
    /// @return The status of the operation.
    OpStatus Open(const std::filesystem::path& deviceFilename, uint32_t flags) override;

    /// @brief Closes this PCIe device.
    void Close() override;

    /// @brief The mapping of one of the BARs.
    mmaped_resource GetBar(LA9310_Bar bar) const;
    /// @brief Register accesses by the driver (LIMEPCIE_IOCTL_RESOURCE_RW) in one of the BARs, relative to base_offset.
    /// The driver refuses VSPA DMEM accesses before RCW completion.
    std::shared_ptr<PCIe_CSR_Access> GetCSRAccess(LA9310_Bar bar, size_t base_offset = 0)
    {
        return LimePCIe::GetCSRAccess(resourceIndex.at(bar), base_offset);
    }

    OpStatus SendSignal(uint32_t bit);

    /// @brief Looks up an entry of the running M4 firmware's host interface table.
    /// @param type The entry's type (enum la9310_hif_type).
    /// @param size The size of the entry's data, it has to be in mapped device memory.
    /// @return The host address of the entry, null if the firmware isn't running or doesn't provide it.
    volatile void* FindM4HostInterface(uint32_t type, size_t size);
    /// @brief Converts an M4 address in TCML or TCMU to its host address, null if [address, address + size) isn't mapped.
    volatile void* M4AddressToHost(uint32_t address, size_t size) const;
    /// @brief Looks up the M4 firmware's host interface pieces that this port uses, needed after the firmware is (re)loaded.
    /// @return NotSupported if the firmware doesn't provide a host command interface.
    OpStatus ReinitHostInterface();
    /// @brief The M4 firmware's host command descriptor, null if the firmware didn't provide one at the last ReinitHostInterface().
    volatile la9310_sw_cmd_desc* GetCommandDescriptor() const { return commandDescriptor; }
    /// @brief The host command descriptor for checking and reloading the firmware (LIME_M4_HEARTHBEAT, LIME_M4_BOOTLOADER).
    /// Unlike GetCommandDescriptor(), it's also found for firmware that predates the host interface table.
    volatile la9310_sw_cmd_desc* GetReloadCommandDescriptor() const { return reloadCommandDescriptor; }

  private:
    /// @brief The command descriptor of firmware that predates the host interface table (struct la9310_legacy_hif).
    volatile la9310_sw_cmd_desc* FindLegacyCommandDescriptor();

    volatile la9310_sw_cmd_desc* commandDescriptor;
    volatile la9310_sw_cmd_desc* reloadCommandDescriptor;

    std::array<mmaped_resource, LA9310_BAR_COUNT> mapped_ranges;
    std::array<uint32_t, LA9310_BAR_COUNT> resourceIndex; ///< the driver's resource index of each BAR
};

} // namespace lime

#endif // LIME_LA9310_PCIe_lime_H

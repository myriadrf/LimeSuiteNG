#pragma once

#include <cstdint>
#include <fcntl.h>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/Logger.h"
#include "comms/PCIe/LimePCIe.h"
#include "protocols/LMSBoards.h"

namespace lime {

class SDRDevice;

/// @brief A PCI vendor and device ID pair.
struct PCIId {
    uint16_t vendorId; ///< The PCI vendor ID.
    uint16_t deviceId; ///< The PCI device ID.

    bool operator<(const PCIId& rhs) const { return std::tie(vendorId, deviceId) < std::tie(rhs.vendorId, rhs.deviceId); }
};

/// @brief Describes a board that is served by the limepcie driver.
struct PCIeBoardDescriptor {
    std::string name; ///< The name the board's handles get.
    LimePCIe::Backend backend; ///< The driver backend that serves the board.
    eLMS_DEV boardId; ///< The device ID that the board reports in GET_INFO, used to recognize it behind a generic PCI ID.
    std::set<PCIId> pciIds; ///< The PCI IDs that belong to this board only, they identify it without any communication.
    /// Makes the board at handle.addr, returns null (with an error reported) on failure.
    std::function<SDRDevice*(const DeviceHandle& handle)> make;
};

/// @brief The registry entry of a board that the limepcie driver serves under its own PCI IDs.
/// The board is recognized from sysfs alone: a handle with its /dev/limepcie<N> path is made without
/// enumerating or communicating with any device. Enumeration communicates only to read the serial number.
class PCIeBoardFactory : public DeviceRegistryEntry
{
  public:
    /// @param registryName The unique name of the registry entry.
    /// @param board The board description, also made available to the probing factory of its backend.
    PCIeBoardFactory(const std::string& registryName, PCIeBoardDescriptor board);
    ~PCIeBoardFactory() override;

    std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) override;
    std::vector<DeviceHandle> identify(const DeviceHandle& hint) override;
    SDRDevice* make(const DeviceHandle& handle) override;

  private:
    bool Serves(const LimePCIe::DeviceNode& node) const;
    DeviceHandle MakeHandle(const LimePCIe::DeviceNode& node) const;

    const PCIeBoardDescriptor board;
};

/// @brief What a probe found out about a device.
struct PCIeProbeResult {
    eLMS_DEV boardId{ LMS_DEV_UNKNOWN }; ///< The board, LMS_DEV_UNKNOWN if it can't be told.
    std::string serial; ///< The serial number, empty if unknown.
};

/// @brief Asks the device at a limepcie node which board it is.
using PCIeProbe = std::function<OpStatus(const std::string& path, PCIeProbeResult& result)>;

/// @brief The registry entry for the devices of a limepcie backend that have a generic PCI ID (one that no
/// PCIeBoardFactory claims, e.g. the FPGA or SoC vendor's default). Which board it is can only be found by
/// asking the device, then the registered board with that ID makes it. Devices that the probe can't identify
/// are skipped.
class PCIeProbingFactory : public DeviceRegistryEntry
{
  public:
    /// @param registryName The unique name of the registry entry.
    /// @param backend The backend whose devices to probe.
    /// @param probe Identifies a device of the backend.
    PCIeProbingFactory(const std::string& registryName, LimePCIe::Backend backend, PCIeProbe probe);

    std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) override;
    std::vector<DeviceHandle> identify(const DeviceHandle& hint) override;
    SDRDevice* make(const DeviceHandle& handle) override;

  private:
    bool Serves(const LimePCIe::DeviceNode& node) const;
    /// Probes the device, returns the board it is (or null) and fills the handle's name and serial.
    std::shared_ptr<const PCIeBoardDescriptor> Probe(const std::string& path, DeviceHandle& handle) const;

    const LimePCIe::Backend backend;
    const PCIeProbe probe;
};

/// @brief Asks the firmware of the device at a limepcie node for its GET_INFO (board ID and serial number).
/// An LA9310 answers only while its M4 firmware runs.
OpStatus ReadPCIeFirmwareInfo(LimePCIe::Backend backend, const std::string& path, PCIeProbeResult& result);

/// @brief Opens a limepcie device node for a board's make function.
/// @return The opened port, null (with an error reported) on failure.
template<class T> std::shared_ptr<T> OpenPCIeDevice(const DeviceHandle& handle)
{
    auto port = std::make_shared<T>();
    const OpStatus status = port->Open(handle.addr, O_RDWR);
    if (status != OpStatus::Success)
    {
        lime::ReportError(status, "Unable to connect to device using handle (%s)", handle.Serialize().c_str());
        return nullptr;
    }
    return port;
}

} // namespace lime

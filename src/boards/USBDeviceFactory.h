#pragma once

#include <functional>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "comms/USB/IUSB.h"

namespace lime {

/// @brief The base of the registry entries for USB devices, whose handle address is their "vid:pid".
/// It enumerates the devices with the entry's vendor and product IDs, and identifies a "vid:pid" address
/// that has one of them without enumerating anything. The derived class makes the device: a board that has
/// IDs of its own makes it directly, an entry whose IDs several boards share probes it first.
class USBDeviceFactory : public DeviceRegistryEntry
{
  public:
    /// @param name The unique name of the registry entry.
    /// @param ids The vendor and product IDs this entry serves.
    /// @param makeUSB Creates the USB backend that enumerates the devices.
    USBDeviceFactory(const std::string& name, std::set<IUSB::VendorProductId> ids, std::function<std::unique_ptr<IUSB>()> makeUSB);

    std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) override;
    std::vector<DeviceHandle> identify(const DeviceHandle& hint) override;

  protected:
    /// @brief Gets the vendor and product ID from a "vid:pid" handle address, if they are this entry's.
    bool GetIds(const DeviceHandle& handle, IUSB::VendorProductId& id) const;

    const std::set<IUSB::VendorProductId> ids;

  private:
    std::function<std::unique_ptr<IUSB>()> makeUSB;
};

} // namespace lime

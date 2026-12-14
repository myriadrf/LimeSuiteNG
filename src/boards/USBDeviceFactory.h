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

/// @brief The base of the registry entries for USB devices. The handle address of a device is its system address
/// (IUSB::IsSystemAddress()) where the system has one: the usbfs node "/dev/bus/usb/BBB/DDD" on Linux, or "usbfd:N",
/// a usbfs file descriptor that an Android app got from UsbManager. Elsewhere (Windows) it is "vid:pid", which the
/// serial number tells apart. A "vid:pid" address is still accepted everywhere.
/// The entry enumerates the devices with its vendor and product IDs, and identifies a device at a system address or a
/// "vid:pid" address with one of them without communicating with it. The derived class makes the device: a board that
/// has IDs of its own makes it directly, an entry whose IDs several boards share probes it first.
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
    /// @brief Parses a "vid:pid" address.
    static bool ParseIds(const std::string& addr, IUSB::VendorProductId& id);

    /// @brief Gets the vendor and product ID from a "vid:pid" handle address, if they are this entry's.
    bool GetIds(const DeviceHandle& handle, IUSB::VendorProductId& id) const;

    /// @brief Connects to the device of a handle: by its system address, or by "vid:pid" and the serial number.
    static bool Connect(IUSB& usb, const DeviceHandle& handle);

    /// @brief The serial number of the device of a handle: the handle's, or read from the device at its system address
    /// if the handle has none (a handle from identify()).
    std::string GetSerial(const DeviceHandle& handle) const;

    const std::set<IUSB::VendorProductId> ids;

  private:
    std::function<std::unique_ptr<IUSB>()> makeUSB;
};

} // namespace lime

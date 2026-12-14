#include "USBDeviceFactory.h"

#include <cctype>
#include <cstdlib>
#include <string_view>

#include "CommonFunctions.h"

using namespace lime;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

static bool IsUSBMedia(const std::string& media)
{
    return media.empty() || media.find("USB"sv) != std::string::npos;
}

static bool ParseHex16(std::string_view text, uint16_t& value)
{
    if (text.empty() || text.size() > 4)
        return false;
    for (char c : text)
        if (!std::isxdigit(static_cast<unsigned char>(c)))
            return false;
    value = static_cast<uint16_t>(std::strtoul(std::string{ text }.c_str(), nullptr, 16));
    return true;
}

static DeviceHandle MakeHandle(const USBDescriptor& dev, const std::string& addr)
{
    DeviceHandle handle;
    handle.name = dev.product;
    handle.serial = dev.serial;
    handle.addr = addr;
    handle.media = ToString(dev.speed);
    return handle;
}

USBDeviceFactory::USBDeviceFactory(
    const std::string& name, std::set<IUSB::VendorProductId> ids, std::function<std::unique_ptr<IUSB>()> makeUSB)
    : DeviceRegistryEntry(name)
    , ids(std::move(ids))
    , makeUSB(std::move(makeUSB))
{
}

bool USBDeviceFactory::ParseIds(const std::string& addr, IUSB::VendorProductId& id)
{
    const std::string_view text{ addr };
    const auto splitPos = text.find(':');
    if (splitPos == std::string_view::npos)
        return false;
    return ParseHex16(text.substr(0, splitPos), id.vendorId) && ParseHex16(text.substr(splitPos + 1), id.productId);
}

bool USBDeviceFactory::GetIds(const DeviceHandle& handle, IUSB::VendorProductId& id) const
{
    return ParseIds(handle.addr, id) && ids.find(id) != ids.end();
}

bool USBDeviceFactory::Connect(IUSB& usb, const DeviceHandle& handle)
{
    if (IUSB::IsSystemAddress(handle.addr))
        return usb.ConnectByAddress(handle.addr);

    IUSB::VendorProductId id{};
    if (!ParseIds(handle.addr, id))
        return false;
    return usb.Connect(id.vendorId, id.productId, handle.serial.c_str());
}

std::string USBDeviceFactory::GetSerial(const DeviceHandle& handle) const
{
    if (!handle.serial.empty() || !IUSB::IsSystemAddress(handle.addr))
        return handle.serial;

    USBDescriptor dev;
    if (!makeUSB()->DescribeDevice(handle.addr, dev, true))
        return {};
    return dev.serial;
}

std::vector<DeviceHandle> USBDeviceFactory::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    if (!IsUSBMedia(hint.media))
        return handles;

    auto usb = makeUSB();

    // A system address names one device, describe only that one
    if (IUSB::IsSystemAddress(hint.addr))
    {
        USBDescriptor dev;
        if (!usb->DescribeDevice(hint.addr, dev, true) || ids.find({ dev.vid, dev.pid }) == ids.end())
            return handles;
        DeviceHandle handle = MakeHandle(dev, hint.addr);
        if (handle.IsEqualIgnoringEmpty(hint))
            handles.push_back(handle);
        return handles;
    }

    // Another device node (e.g. /dev/limepcie0) is no USB device, don't open the USB devices to find that out
    if (hint.addr.compare(0, 5, "/dev/"s) == 0)
        return handles;

    // The address used to be "vid:pid", and may still be where the system has no address of its own (Windows):
    // such a hint matches the devices with those IDs whatever their address
    DeviceHandle matchHint = hint;
    IUSB::VendorProductId hintIds{};
    const bool idsHint = ParseIds(hint.addr, hintIds);
    if (idsHint)
        matchHint.addr.clear();

    for (const USBDescriptor& dev : usb->enumerateDevices(ids))
    {
        if (ids.find({ dev.vid, dev.pid }) == ids.end())
            continue;
        if (idsHint && (dev.vid != hintIds.vendorId || dev.pid != hintIds.productId))
            continue;

        const std::string addr = dev.address.empty() ? intToHex(dev.vid) + ':' + intToHex(dev.pid) : dev.address;
        DeviceHandle handle = MakeHandle(dev, addr);
        if (handle.IsEqualIgnoringEmpty(matchHint))
            handles.push_back(handle);
    }
    return handles;
}

std::vector<DeviceHandle> USBDeviceFactory::identify(const DeviceHandle& hint)
{
    if (!IsUSBMedia(hint.media))
        return {};

    if (IUSB::IsSystemAddress(hint.addr))
    {
        // The IDs and speed come from what the system keeps about the device; the product name and serial number
        // are read from the device, they stay empty
        USBDescriptor dev;
        if (!makeUSB()->DescribeDevice(hint.addr, dev, false) || ids.find({ dev.vid, dev.pid }) == ids.end())
            return {};
        return { MakeHandle(dev, hint.addr) };
    }

    IUSB::VendorProductId id{};
    if (!GetIds(hint, id))
        return {};

    // "vid:pid" doesn't tell the devices with the same IDs apart, the serial number in the hint does
    DeviceHandle handle;
    handle.addr = hint.addr;
    return { handle };
}

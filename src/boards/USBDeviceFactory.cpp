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

USBDeviceFactory::USBDeviceFactory(
    const std::string& name, std::set<IUSB::VendorProductId> ids, std::function<std::unique_ptr<IUSB>()> makeUSB)
    : DeviceRegistryEntry(name)
    , ids(std::move(ids))
    , makeUSB(std::move(makeUSB))
{
}

bool USBDeviceFactory::GetIds(const DeviceHandle& handle, IUSB::VendorProductId& id) const
{
    const std::string_view addr{ handle.addr };
    const auto splitPos = addr.find(':');
    if (splitPos == std::string_view::npos)
        return false;
    if (!ParseHex16(addr.substr(0, splitPos), id.vendorId) || !ParseHex16(addr.substr(splitPos + 1), id.productId))
        return false;
    return ids.find(id) != ids.end();
}

std::vector<DeviceHandle> USBDeviceFactory::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    if (!IsUSBMedia(hint.media))
        return handles;

    auto usb = makeUSB();
    for (const USBDescriptor& dev : usb->enumerateDevices(ids))
    {
        if (ids.find({ dev.vid, dev.pid }) == ids.end())
            continue;
        DeviceHandle handle;
        handle.name = dev.product;
        handle.serial = dev.serial;
        handle.addr = intToHex(dev.vid) + ':' + intToHex(dev.pid);
        handle.media = ToString(dev.speed);

        if (handle.IsEqualIgnoringEmpty(hint))
            handles.push_back(handle);
    }
    return handles;
}

std::vector<DeviceHandle> USBDeviceFactory::identify(const DeviceHandle& hint)
{
    IUSB::VendorProductId id{};
    if (!IsUSBMedia(hint.media) || !GetIds(hint, id))
        return {};

    // The product name, serial number and speed are in the device's descriptors, they stay empty
    DeviceHandle handle;
    handle.addr = hint.addr;
    return { handle };
}

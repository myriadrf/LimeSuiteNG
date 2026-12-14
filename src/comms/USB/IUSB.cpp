#include "IUSB.h"

#include <cctype>
#include <string>
#include <string_view>

using namespace std::literals::string_view_literals;

namespace lime {

std::string_view ToString(USBSpeed speed)
{
    switch (speed)
    {
    case USBSpeed::USB1_0:
        return "USB1.0"sv;
    case USBSpeed::USB1_1:
        return "USB1.1"sv;
    case USBSpeed::USB2_0:
        return "USB2.0"sv;
    case USBSpeed::USB3_0:
        return "USB3.0"sv;
    case USBSpeed::USB3_1:
        return "USB3.1"sv;
    default:
        return "USB_Unknown";
    }
}

bool IUSB::IsSystemAddress(const std::string& address)
{
    const std::string_view addr{ address };
    if (addr.substr(0, "/dev/bus/usb/"sv.size()) == "/dev/bus/usb/"sv)
        return addr.size() > "/dev/bus/usb/"sv.size();

    constexpr std::string_view fdPrefix{ "usbfd:"sv };
    if (addr.substr(0, fdPrefix.size()) != fdPrefix || addr.size() == fdPrefix.size())
        return false;
    for (char c : addr.substr(fdPrefix.size()))
        if (!std::isdigit(static_cast<unsigned char>(c)))
            return false;
    return true;
}

} // namespace lime

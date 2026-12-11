#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/Logger.h"

#include "LimeRFE_8001P.h"
#include "LimeRFE_8001P_Device.h"

#include <algorithm>
#include <fstream>
#include <filesystem>

using namespace std::literals::string_literals;

namespace lime {

/** @brief Enumerates and opens LimeRFE-8001P boards connected directly over USB (CDC serial port).

  Ports are not probed, enumeration only looks at the USB vendor ID of /dev/ttyACM* ports.
  Any serial port can be opened by giving its path: "media=Serial, addr=/dev/ttyUSB0".
 */
class DeviceFactoryLimeRFE_8001P : public DeviceRegistryEntry
{
  public:
    static constexpr const char* Media = "Serial";
    static constexpr const char* Name = "LimeRFE-8001P";
    // The board's MCU is a Raspberry Pi RP2040
    static constexpr const char* UsbVendorId = "2e8a";

    DeviceFactoryLimeRFE_8001P()
        : DeviceRegistryEntry("LimeRFE_8001P"s)
    {
    }

    std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) override
    {
        std::vector<DeviceHandle> handles;
        if (!hint.media.empty() && hint.media != Media)
            return handles;
        if (!hint.name.empty() && std::string(Name).find(hint.name) == std::string::npos)
            return handles;

        DeviceHandle handle;
        handle.media = Media;
        handle.name = Name;

        // An explicitly given port is taken as is
        if (!hint.addr.empty())
        {
            // Without media=Serial only tty paths, so handles of other boards are not claimed
            if (hint.media == Media || hint.addr.rfind("/dev/tty", 0) == 0)
            {
                handle.addr = hint.addr;
                handles.push_back(handle);
            }
            return handles;
        }

#ifdef __linux__
        namespace fs = std::filesystem;
        std::error_code ec;
        for (const auto& entry : fs::directory_iterator("/sys/class/tty", ec))
        {
            const std::string tty = entry.path().filename().string();
            if (tty.rfind("ttyACM", 0) != 0)
                continue;
            // .../ttyACM<N>/device is the CDC interface, its parent is the USB device
            fs::path usbDevice = fs::canonical(entry.path() / "device", ec).parent_path();
            if (ec)
                continue;
            std::string vendor;
            std::ifstream(usbDevice / "idVendor") >> vendor;
            if (vendor != UsbVendorId)
                continue;
            std::ifstream(usbDevice / "serial") >> handle.serial;
            handle.addr = "/dev/"s + tty;
            if (handle.IsEqualIgnoringEmpty(hint))
                handles.push_back(handle);
            handle.serial.clear();
        }
        std::sort(handles.begin(), handles.end(), [](const DeviceHandle& a, const DeviceHandle& b) { return a.addr < b.addr; });
#endif
        return handles;
    }

    SDRDevice* make(const DeviceHandle& handle) override
    {
        if (handle.addr.empty())
            return nullptr;
        auto board = LimeRFE_8001P::OpenSerial(handle.addr);
        if (!board)
            return nullptr;
        return new LimeRFE_8001P_Device(std::move(board));
    }
};

} // namespace lime

void __loadDeviceFactoryLimeRFE_8001P(void)
{
    static lime::DeviceFactoryLimeRFE_8001P limeRFE_8001PSupport; // self register on initialization
}

#include "LimeSDR.h"

#include <memory>

#include "boards/USBDeviceFactory.h"
#include "comms/USB/FX3/FX3_SerialPort.h"
#include "comms/USB/FX3/FX3.h"
#include "protocols/LMS64C/SPI.h"

using namespace lime;
using namespace std::literals::string_literals;

namespace {

/// @brief The registry entry of the LimeSDR-USB, the only board with these FX3 vendor and product IDs,
/// so it is made without probing.
class DeviceFactoryLimeSDR : public USBDeviceFactory
{
  public:
    DeviceFactoryLimeSDR()
        : USBDeviceFactory("LimeSDR-USB"s, { { 0x04B4, 0x00F1 }, { 0x04B4, 0x00F3 }, { 0x1D50, 0x6108 } }, [] {
            return std::make_unique<FX3>();
        })
    {
    }

    SDRDevice* make(const DeviceHandle& handle) override
    {
        IUSB::VendorProductId id{};
        if (!GetIds(handle, id))
            return nullptr;

        auto usbComms = std::make_shared<FX3>();
        if (!usbComms->Connect(id.vendorId, id.productId, handle.serial.c_str()))
        {
            const std::string reason = "Unable to connect to device using handle ("s + handle.Serialize() + ")"s;
            throw std::runtime_error(reason);
        }

        auto usbPipe = std::make_shared<FX3_SerialPort>(*usbComms);

        // protocol layer
        auto route_lms7002m =
            std::make_shared<LMS64C_SPI>(usbPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);
        auto route_fpga =
            std::make_shared<LMS64C_SPI>(usbPipe, LMS64CProtocol::Command::BRDSPI_WR, LMS64CProtocol::Command::BRDSPI_RD, 0, 0);

        return new LimeSDR(route_lms7002m, route_fpga, usbComms, usbPipe);
    }
};

} // namespace

void __loadLimeSDR(void) //TODO fixme replace with LoadLibrary/dlopen
{
    static DeviceFactoryLimeSDR factory; // self register on initialization
}

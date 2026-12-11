#include "DeviceFactoryFTDI.h"

#include <string_view>

#include "LimeSDR_Mini/LimeSDR_Mini.h"
#include "LimeSDR_Mini/LimeNET_Micro.h"
#include "limesuiteng/DeviceHandle.h"
#include "comms/USB/FT601/FTDI_SerialPort.h"
#include "CommonFunctions.h"
#include "comms/USB/FT601/FT601.h"
#include "protocols/LMS64C/SPI.h"

using namespace lime;
using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

void __loadFTDI(void) // TODO: fixme replace with LoadLibrary/dlopen
{
    static DeviceFactoryFTDI FTDISupport; // Self register on initialization
}

// The FTDI FT601 vendor ID and product ID, which the LimeSDR Mini (v1, v2) and the LimeNET Micro share.
static const std::set<IUSB::VendorProductId> ftdiIds{ { 0x0403, 0x601F } };

DeviceFactoryFTDI::DeviceFactoryFTDI()
    : USBDeviceFactory("FTDI"s, ftdiIds, [] { return std::make_unique<FT601>(); })
{
}

static SDRDevice* make_LimeSDR_Mini(const DeviceHandle& handle, uint16_t vid, uint16_t pid)
{
    auto usbComms = std::make_shared<FT601>();
    if (!usbComms->Connect(vid, pid, handle.serial.c_str()))
    {
        const std::string reason = "Unable to connect to device using handle ("s + handle.Serialize() + ")"s;
        throw std::runtime_error(reason);
    }

    auto usbPipe = std::make_shared<FTDI_SerialPort>(*usbComms);

    // protocol layer
    auto route_lms7002m =
        std::make_shared<LMS64C_SPI>(usbPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);
    auto route_fpga =
        std::make_shared<LMS64C_SPI>(usbPipe, LMS64CProtocol::Command::BRDSPI_WR, LMS64CProtocol::Command::BRDSPI_RD, 0, 0);

    auto board = new LimeSDR_Mini(route_lms7002m, route_fpga, usbComms, usbPipe);
    // LimeSDR-Mini serial number is taken from USB chip's descriptor.
    // TODO: add serial number getter into UnixUsb, and use it inside LimeSDR_mini
    board->SetSerialNumber(handle.serial);
    return board;
}

static SDRDevice* make_LimeNET_Micro(const DeviceHandle& handle, uint16_t vid, uint16_t pid)
{
    auto usbComms = std::make_shared<FT601>();
    if (!usbComms->Connect(vid, pid, handle.serial.c_str()))
    {
        const std::string reason = "Unable to connect to device using handle ("s + handle.Serialize() + ")"s;
        throw std::runtime_error(reason);
    }

    auto usbPipe = std::make_shared<FTDI_SerialPort>(*usbComms);

    // protocol layer
    auto route_lms7002m =
        std::make_shared<LMS64C_SPI>(usbPipe, LMS64CProtocol::Command::LMS7002_WR, LMS64CProtocol::Command::LMS7002_RD, 0, 0);
    auto route_fpga =
        std::make_shared<LMS64C_SPI>(usbPipe, LMS64CProtocol::Command::BRDSPI_WR, LMS64CProtocol::Command::BRDSPI_RD, 0, 0);

    auto board = new LimeNET_Micro(route_lms7002m, route_fpga, usbComms, usbPipe);
    // LimeNET Micro serial number is taken from USB chip's descriptor.
    // TODO: add serial number getter into UnixUsb, and use it inside LimeSDR_mini
    board->SetSerialNumber(handle.serial);
    return board;
}

SDRDevice* DeviceFactoryFTDI::make(const DeviceHandle& handle)
{
    IUSB::VendorProductId id{};
    if (!GetIds(handle, id))
        return nullptr;
    const uint16_t vid = id.vendorId;
    const uint16_t pid = id.productId;

    // The boards share the USB IDs, ask the board what it is
    LMS64CProtocol::FirmwareInfo fw{};
    {
        auto usbComms = std::make_shared<FT601>();
        if (!usbComms->Connect(vid, pid, handle.serial.c_str()))
            return nullptr;
        auto usbPipe = std::make_shared<FTDI_SerialPort>(*usbComms);
        LMS64CProtocol::GetFirmwareInfo(*usbPipe.get(), fw, 0);
    }

    switch (fw.deviceId)
    {
    case LMS_DEV_LIMENET_MICRO:
        return make_LimeNET_Micro(handle, vid, pid);
    case LMS_DEV_LIMESDRMINI:
    case LMS_DEV_LIMESDRMINI_V2:
    default:
        return make_LimeSDR_Mini(handle, vid, pid);
    }
    return nullptr;
}

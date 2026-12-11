#pragma once

#include <cstdint>

#include "USBDeviceFactory.h"

namespace lime {

class DeviceHandle;

/** @brief The registry entry for the FTDI FT601 based boards (LimeSDR Mini, LimeNET Micro). They share the USB
    vendor and product IDs, so the device is asked which board it is (GET_INFO) before it's made. */
class DeviceFactoryFTDI : public USBDeviceFactory
{
  public:
    DeviceFactoryFTDI();
    SDRDevice* make(const DeviceHandle& handle) override;
};

} // namespace lime

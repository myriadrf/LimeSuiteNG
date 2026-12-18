#ifndef LIME_LIMERFE_SERIAL_FACTORY_H
#define LIME_LIMERFE_SERIAL_FACTORY_H

#include <functional>
#include <string>
#include <vector>

#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "LimeRFE_Identify.h"

namespace lime {

class SDRDevice;

/// @brief Describes a LimeRFE family board that is connected to the host directly, through a USB serial port.
struct LimeRFESerialBoardDescriptor {
    std::string name; ///< The name the board's handles get.
    LimeRFE_Product product; ///< The product that the port's USB IDs and the board's identification point to.
    /// Opens the board on the serial port at the path, returns null (with an error logged) on failure.
    std::function<SDRDevice*(const std::string& path)> open;
};

/** @brief The registry entry of a LimeRFE family board, for the serial ports with the USB IDs of its product
  (ListLimeRFESerialPorts()).

  The board is recognized from sysfs alone: a handle with its port's path is made without enumerating or
  opening any port, and enumeration does not open the ports either (opening the LimeRFE's FT232R port resets its
  MCU). The board identifies itself only when it is made. Ports whose USB IDs point to no product are left to
  LimeRFESerialProbingFactory.
 */
class LimeRFESerialFactory : public DeviceRegistryEntry
{
  public:
    /// @param registryName The unique name of the registry entry.
    /// @param board The board description, also made available to LimeRFESerialProbingFactory.
    LimeRFESerialFactory(const std::string& registryName, LimeRFESerialBoardDescriptor board);
    ~LimeRFESerialFactory() override;

    std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) override;
    std::vector<DeviceHandle> identify(const DeviceHandle& hint) override;
    SDRDevice* make(const DeviceHandle& handle) override;

  private:
    DeviceHandle MakeHandle(const LimeRFE_SerialPort& port) const;

    const LimeRFESerialBoardDescriptor board;
};

/** @brief The registry entry for serial ports that the user names, but whose USB IDs point to no LimeRFE product
  (for example another USB serial converter, or a port that isn't on USB).

  Which board it is can only be found by opening the port and asking the board (IdentifyLimeRFE()), then the
  LimeRFESerialFactory registered for that product makes it. Such ports are never enumerated, only a handle with
  the port's address ("addr=/dev/ttyS0", "addr=COM1", or any address with "media=Serial") is probed.
 */
class LimeRFESerialProbingFactory : public DeviceRegistryEntry
{
  public:
    LimeRFESerialProbingFactory();

    std::vector<DeviceHandle> enumerate(const DeviceHandle& hint) override;
    std::vector<DeviceHandle> identify(const DeviceHandle& hint) override;
    SDRDevice* make(const DeviceHandle& handle) override;
};

} // namespace lime

#endif // LIME_LIMERFE_SERIAL_FACTORY_H

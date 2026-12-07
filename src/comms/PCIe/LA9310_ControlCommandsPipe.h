#ifndef LIME_LA9310_CONTROLCOMMANDSPIPE_H
#define LIME_LA9310_CONTROLCOMMANDSPIPE_H

#include "comms/ISerialPort.h"

#include <memory>

namespace lime {

class LA9310_PCIe;

/** @brief The control commands (LMS64C packets) of an LA9310 based device (the limepcie driver's la9310 backend).
 *
 * The packets are run by the M4 firmware, through its host command descriptor (LIME_M4_LMS64C_PACKET). Every
 * transaction holds the device's PCIeInterface::Control claim, so they don't mix with the commands of other programs
 * and threads that use the device. The device has no separate write and read, only RunControlCommand() works.
 */
class LA9310_ControlCommandsPipe : public ISerialPort
{
  public:
    /// @brief Constructs a new pipe for the control commands of a device.
    /// @param port The device, it has to be open.
    explicit LA9310_ControlCommandsPipe(std::shared_ptr<LA9310_PCIe> port);

    /// @brief Not supported, returns -1.
    int Write(const uint8_t* data, std::size_t length, int timeout_ms) override;
    /// @brief Not supported, returns -1.
    int Read(uint8_t* data, std::size_t length, int timeout_ms) override;
    OpStatus RunControlCommand(uint8_t* data, size_t length, int timeout_ms) override;
    OpStatus RunControlCommand(uint8_t* request, uint8_t* response, size_t length, int timeout_ms) override;

  private:
    std::shared_ptr<LA9310_PCIe> port;
};

} // namespace lime

#endif // LIME_LA9310_CONTROLCOMMANDSPIPE_H

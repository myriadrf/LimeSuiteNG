#ifndef LIME_LIMEPCIE_CONTROLCOMMANDSPIPE_H
#define LIME_LIMEPCIE_CONTROLCOMMANDSPIPE_H

#include "comms/ISerialPort.h"
#include "comms/PCIe/LimePCIe.h"

#include <memory>

namespace lime {

/** @brief The control commands (LMS64C packets) of a LitePCIe device (the limepcie driver's litepcie backend).
 *
 * The packets are written to and read from the control registers in the device's CSR window, mapped on their first use.
 * Every transaction holds the device's PCIeInterface::Control claim, so they don't mix with those of other programs and
 * threads that use the device.
 */
class LimePCIe_ControlCommandsPipe : public ISerialPort
{
  public:
    /// @brief Constructs a new pipe for the control commands of a device.
    /// @param port The device, it has to be open.
    explicit LimePCIe_ControlCommandsPipe(std::shared_ptr<LimePCIe> port);
    ~LimePCIe_ControlCommandsPipe() override;

    /// @brief Writes a request. A write and the read of its response aren't one transaction, RunControlCommand() is.
    int Write(const uint8_t* data, std::size_t length, int timeout_ms) override;
    /// @brief Waits for and reads the response of the request written by Write().
    int Read(uint8_t* data, std::size_t length, int timeout_ms) override;
    OpStatus RunControlCommand(uint8_t* data, size_t length, int timeout_ms) override;
    OpStatus RunControlCommand(uint8_t* request, uint8_t* response, size_t length, int timeout_ms) override;

  private:
    /// @brief The control registers, mapped on their first use. Call with PCIeInterface::Control claimed.
    volatile uint32_t* Registers();
    /// @brief Waits for the response of the packet written to the registers.
    static OpStatus WaitResponse(volatile uint32_t* regs, int timeout_ms);

    std::shared_ptr<LimePCIe> port;
    mmaped_resource csrMapping; ///< the CSR window, it holds the control registers
};

} // namespace lime

#endif // LIME_LIMEPCIE_CONTROLCOMMANDSPIPE_H

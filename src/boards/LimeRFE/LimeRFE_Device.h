#ifndef LIME_LIMERFE_DEVICE_H
#define LIME_LIMERFE_DEVICE_H

#include "boards/LimeRFE/LimeRFE_SDRDevice.h"

#include <memory>

namespace lime {

class LimeRFE;

/** @brief The original LimeRFE connected directly over USB, as a device of its own.

  Its controls are reached through the device tree (LimeRFE node). GetTemperature() reads the MCU's sensor,
  LoadConfig()/SaveConfig() take the legacy LimeSuite .ini files.
 */
class LimeRFE_Device : public LimeRFE_SDRDevice
{
  public:
    explicit LimeRFE_Device(std::unique_ptr<LimeRFE> board);
    ~LimeRFE_Device() override;

    LimeRFE* GetBoard() { return mBoard.get(); }

    OpStatus Init() override;
    OpStatus Reset() override;
    double GetTemperature(uint8_t moduleIndex) override;
    OpStatus LoadConfig(uint8_t moduleIndex, const std::string& filename) override;
    OpStatus SaveConfig(uint8_t moduleIndex, const std::string& filename) override;

  private:
    std::unique_ptr<LimeRFE> mBoard;
};

} // namespace lime

#endif // LIME_LIMERFE_DEVICE_H

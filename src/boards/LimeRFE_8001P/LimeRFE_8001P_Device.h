#ifndef LIME_LIMERFE_8001P_DEVICE_H
#define LIME_LIMERFE_8001P_DEVICE_H

#include "boards/LimeRFE/LimeRFE_SDRDevice.h"

#include <memory>

namespace lime {

class LimeRFE_8001P;

/** @brief The LimeRFE-8001P connected directly over USB, as a device of its own.

  Its controls are reached through the device tree (LimeRFE_8001P node, the SC1905, LMS8001 and ADF4002 chips)
  and the SPI() of the chips listed in the descriptor's spiSlaveIds.
 */
class LimeRFE_8001P_Device : public LimeRFE_SDRDevice
{
  public:
    explicit LimeRFE_8001P_Device(std::unique_ptr<LimeRFE_8001P> board);
    ~LimeRFE_8001P_Device() override;

    LimeRFE_8001P* GetBoard() { return mBoard.get(); }

    OpStatus Init() override;
    OpStatus Reset() override;
    OpStatus SPI(uint32_t chipSelect, const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override;
    OpStatus LoadConfig(uint8_t moduleIndex, const std::string& filename) override;
    OpStatus SaveConfig(uint8_t moduleIndex, const std::string& filename) override;

  private:
    std::unique_ptr<LimeRFE_8001P> mBoard;
};

} // namespace lime

#endif // LIME_LIMERFE_8001P_DEVICE_H

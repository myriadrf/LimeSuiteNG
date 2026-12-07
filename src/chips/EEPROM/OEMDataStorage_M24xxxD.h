#ifndef LIME_OEMDATASTORAGE_M24XXXD_H
#define LIME_OEMDATASTORAGE_M24XXXD_H

#include "limesuiteng/OEMDataStorage.h"
#include "chips/EEPROM/EEPROM_I2C.h"

#include <cstdint>
#include <functional>
#include <memory>

namespace lime {

class II2C;

/// @brief OEM data stored in the identification page of an M24xxx-D EEPROM,
/// which can be permanently write protected.
class OEMDataStorage_M24xxxD : public OEMDataStorage
{
  public:
    /// @brief Reads the identification page lock status, sets the argument to true if it is locked.
    typedef std::function<OpStatus(bool& locked)> LockStatusReader;

    /// @param port The I2C bus of the EEPROM.
    /// @param idPageAddress The I2C address of the identification page (memory array address | 0x08).
    /// @param readLockStatus Reads the lock status, IsLocked() returns OpStatus::NotSupported if it is not set.
    /// @param onWritten Called after the OEM data has been written and verified.
    OEMDataStorage_M24xxxD(std::shared_ptr<II2C> port,
        uint16_t idPageAddress,
        LockStatusReader readLockStatus = nullptr,
        std::function<void()> onWritten = nullptr);

    OpStatus Read(OEMData& data) override;
    OpStatus Write(const OEMData& data) override;
    bool IsLockable() const override { return true; }
    OpStatus IsLocked(bool& locked) override;
    OpStatus Lock() override;

  private:
    std::shared_ptr<II2C> port;
    uint16_t idPageAddress;
    EEPROM_I2C idPage;
    LockStatusReader readLockStatus;
    std::function<void()> onWritten;
};

} // namespace lime

#endif // LIME_OEMDATASTORAGE_M24XXXD_H

#include "OEMDataStorage_M24xxxD.h"

#include "limesuiteng/Logger.h"
#include "limesuiteng/OEMData.h"
#include "comms/II2C.h"

#include <utility>

namespace lime {

// M24xxx-D identification page size. Smaller parts have a shorter page, the OEM data needs all 128 bytes.
static constexpr uint32_t idPageSize = OEMData::imageSize;
static constexpr uint32_t idPageWriteSize = 32;

OEMDataStorage_M24xxxD::OEMDataStorage_M24xxxD(
    std::shared_ptr<II2C> port, uint16_t idPageAddress, LockStatusReader readLockStatus, std::function<void()> onWritten)
    : port(port)
    , idPageAddress(idPageAddress)
    , idPage(port, idPageAddress, idPageSize, idPageWriteSize)
    , readLockStatus(std::move(readLockStatus))
    , onWritten(std::move(onWritten))
{
}

OpStatus OEMDataStorage_M24xxxD::Read(OEMData& data)
{
    OEMData::Image image;
    OpStatus status = idPage.Read(0, image.data(), image.size());
    if (status != OpStatus::Success)
        return status;
    return OEMData::Decode(image, data);
}

OpStatus OEMDataStorage_M24xxxD::Write(const OEMData& data)
{
    const OEMData::Image image = data.Encode();
    OpStatus status = idPage.Write(0, image.data(), image.size());
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to write EEPROM identification page, it might be locked");

    OEMData::Image readback;
    status = idPage.Read(0, readback.data(), readback.size());
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to read back EEPROM identification page");
    if (readback != image)
        return ReportError(OpStatus::Error, "EEPROM identification page verification failed, it might be locked");

    if (onWritten)
        onWritten();
    return OpStatus::Success;
}

OpStatus OEMDataStorage_M24xxxD::IsLocked(bool& locked)
{
    // The lock status can only be read with a truncated write that is aborted by a START condition
    // (M24xxx-D datasheet, "Reading the lock status"), which the I2C bus master has to do itself.
    if (!readLockStatus)
        return OpStatus::NotSupported;
    return readLockStatus(locked);
}

OpStatus OEMDataStorage_M24xxxD::Lock()
{
    // M24xxx-D Lock ID instruction: identification page device address, memory address bit 10 set, data bit 1 set
    constexpr uint32_t lockAddress = 0x0400;
    const uint8_t lockData = 0x02;
    OpStatus status = port->I2CWrite(idPageAddress, lockAddress, 2, &lockData, 1);
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to lock EEPROM identification page");
    return OpStatus::Success;
}

} // namespace lime

#ifndef LIMESUITENG_OEMDATASTORAGE_H
#define LIMESUITENG_OEMDATASTORAGE_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"

namespace lime {

struct OEMData;

/// @brief Non-volatile storage of the device's OEM data (board identification and configuration).
class LIME_API OEMDataStorage
{
  public:
    virtual ~OEMDataStorage() = default;

    /// @brief Reads and validates the OEM data.
    /// @param data The storage for the OEM data being read.
    /// @return The @ref lime::OpStatus "status" of operation, OpStatus::InvalidValue if the data is not programmed or corrupted.
    virtual OpStatus Read(OEMData& data) = 0;

    /// @brief Writes the OEM data and verifies it.
    /// @param data The OEM data to write.
    /// @return The @ref lime::OpStatus "status" of operation, OpStatus::Error if the storage is locked.
    virtual OpStatus Write(const OEMData& data) = 0;

    /// @brief Tells whether the storage can be permanently write protected with Lock().
    virtual bool IsLockable() const = 0;

    /// @brief Checks whether the storage is write protected.
    /// @param locked Set to true if the storage is locked.
    /// @return The @ref lime::OpStatus "status" of operation, OpStatus::NotSupported if the storage is not lockable.
    virtual OpStatus IsLocked(bool& locked) = 0;

    /// @brief Permanently write protects the storage. This cannot be undone.
    /// @return The @ref lime::OpStatus "status" of operation, OpStatus::NotSupported if the storage is not lockable.
    virtual OpStatus Lock() = 0;
};

} // namespace lime

#endif // LIMESUITENG_OEMDATASTORAGE_H

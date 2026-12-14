#pragma once

#include <tuple>
#include <cstdint>
#include <string>
#include <vector>
#include <set>
#include "limesuiteng/OpStatus.h"

namespace lime {

enum class USBSpeed : uint8_t {
    Unknown,
    USB1_0, // low speed (1.5MBit/s)
    USB1_1, // full speed (12MBit/s)
    USB2_0, // high speed (480MBit/s)
    USB3_0, // super speed (5000MBit/s)
    USB3_1, // super speed plus (10000MBit/s).
};

std::string_view ToString(USBSpeed speed);

/// @brief The description of a given USB device.
struct USBDescriptor {
    std::string product; ///< The Product Name of the device.
    std::string serial; ///< The serial number of the device.
    uint16_t vid; ///< The Vendor ID of the device.
    uint16_t pid; ///< The Product ID of the device.
    USBSpeed speed;
    /// The system address of the device, which IUSB::ConnectByAddress() accepts: its usbfs node
    /// "/dev/bus/usb/BBB/DDD" on Linux. Empty where the system has no such address.
    std::string address;
};

/// @brief A generic class to communicate with a USB devices.
class IUSB
{
  public:
    /// @brief Structure holding a vendor/product ID combo.
    struct VendorProductId {
        uint16_t vendorId; ///< The Vendor ID of the device.
        uint16_t productId; ///< The Product ID of the device.

        /// @brief The comparison operator (needed for use in std::set)
        /// @param rhs The other VID/PID pair to compare to.
        /// @return True if this element is "smaller" than the other one.
        bool operator<(const VendorProductId& rhs) const
        {
            return std::tie(vendorId, productId) < std::tie(rhs.vendorId, rhs.productId);
        }
    };
    /**
     * @brief Returns list of detected devices descriptors used for connecting to device.
     * @param ids Set of vendor and product IDs to search for
     * @return A list of found USB descriptors
    */
    virtual std::vector<USBDescriptor> enumerateDevices(const std::set<VendorProductId>& ids) = 0;
    virtual ~IUSB() {}

    /**
      @brief Connects to a given USB device.
      @param vid The vendor ID of the device.
      @param pid The product ID of the device.
      @param serial The serial number of the device.
      @return The status of the operation (true on success).
     */
    virtual bool Connect(uint16_t vid, uint16_t pid, const char* serial = nullptr) = 0;

    /**
      @brief Whether the text is a system address of a USB device, which DescribeDevice() and ConnectByAddress()
      take without enumerating the devices (Linux and Android only):
      - "/dev/bus/usb/BBB/DDD": the device's usbfs node, which is opened.
      - "usbfd:N": a usbfs file descriptor that the caller has opened and keeps owning, such as the one an Android app
        gets from UsbDeviceConnection.getFileDescriptor(). It is duplicated, the caller may close it after connecting.
      @param address The text to check.
      @return True if it has the form of a system address.
     */
    static bool IsSystemAddress(const std::string& address);

    /**
      @brief Describes the device at a system address (see IsSystemAddress()). Without its string descriptors, the
      description comes from what the system keeps about the device, without communicating with it.
      @param address The system address of the device.
      @param[out] desc The description of the device.
      @param readStrings Also read the product name and serial number from the device.
      @return True on success, false if the device can't be opened or the system has no such addresses.
     */
    virtual bool DescribeDevice(const std::string& address, USBDescriptor& desc, bool readStrings)
    {
        (void)address;
        (void)desc;
        (void)readStrings;
        return false;
    }

    /**
      @brief Connects to the device at a system address (see IsSystemAddress()), without enumerating the devices.
      @param address The system address of the device.
      @return The status of the operation (true on success).
     */
    virtual bool ConnectByAddress(const std::string& address)
    {
        (void)address;
        return false;
    }

    /**
      @brief Returns whether this instance is connected to a device.
      @return The state of the connection (true = connected).
     */
    virtual bool IsConnected() = 0;

    /** @brief Disconnects from the USB device. */
    virtual void Disconnect() = 0;

    /**
      @brief Transfers data through USB bulk endpoint.
      @param endPointAddress The address to use for the transfer.
      @param data The pointer to the data buffer.
      @param length The length of data being transferred.
      @param timeout_ms The amount of time to wait (in ms) until the transfer is considered failed.
      @return Actual number of bytes transferred.
     */
    virtual int32_t BulkTransfer(uint8_t endPointAddress, uint8_t* data, size_t length, int32_t timeout_ms) = 0;

    /**
      @brief Transfers data through USB control endpoint.
      @param requestType The request type to use in the setup packet.
      @param request The type of request being made.
      @param value The value of the request being made.
      @param index The index of the request being made.
      @param data The pointer to the data buffer.
      @param length The length of data being transferred.
      @param timeout_ms The amount of time to wait (in ms) until the transfer is considered failed.
      @return Actual number of bytes transferred.
     */
    virtual int32_t ControlTransfer(
        int requestType, int request, int value, int index, uint8_t* data, size_t length, int32_t timeout_ms) = 0;

    /**
     * @brief Allocate context for use in asynchronous data transfers.
     * @return Pointer to context.
    */
    virtual void* AllocateAsyncContext() = 0;

    /**
      @brief Begins an asynchronous data transfer through bulk endpoint.
      @param context Pointer to transfer context returned by AllocateAsyncContext
      @param buffer The pointer to the data buffer.
      @param length The length of the data being transferred.
      @param endPointAddr The endpoint address to use for the transfer.
      @return Operation success status.
     */
    virtual OpStatus BeginDataXfer(void* context, uint8_t* buffer, size_t length, uint8_t endPointAddr) = 0;

    /**
      @brief Waits until an asynchronous data transfer finishes.
      @param context The context handle to wait for (used in BeginDataXfer).
      @param timeout_ms The timeout (in ms) to wait for the transfer.
      @return Operation status, OpStatus::Success if transfer completed, or OpStatus::Timeout if not completed withing given time.
     */
    virtual OpStatus WaitForXfer(void* context, int32_t timeout_ms) = 0;

    /**
      @brief Finishes an asynchronous data transfer.
      @param context Pointer to transfer context (used in BeginDataXfer).
      @return The amount of bytes transferred in the transfer.
     */
    virtual size_t FinishDataXfer(void* context) = 0;

    /**
      @brief Aborts asynchronous transfer for given context.
      @param context Pointer to transfer context (used in BeginDataXfer).
     */
    virtual OpStatus AbortXfer(void* context) = 0;

    /**
      @brief Deallocate asynchronous transfer context.
      @param context Pointer to transfer context (retuned by AllocateAsyncContext).
     */
    virtual void FreeAsyncContext(void* context) = 0;

    /**
      @brief Flush any remaining data from the buffers
    */
    virtual void FlushEndpoint() = 0;
};

} // namespace lime

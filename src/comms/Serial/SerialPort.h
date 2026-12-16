#ifndef LIME_SERIALPORT_H
#define LIME_SERIALPORT_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace lime {

/** @brief A serial port (tty) in raw mode: 8 data bits, no parity, 1 stop bit, no flow control.

  Linux and other POSIX systems open a tty device (/dev/ttyUSB0, /dev/ttyACM0, /dev/serial/by-id/...),
  Windows opens a COM port (COM3, or \\.\COM3).

  Opening the port asserts DTR and RTS. USB CDC devices often take DTR as "a host is connected", and some
  boards with an FT232R reset their MCU on the DTR edge.

  The class does no locking: a port is used by one thread at a time.
 */
class LIME_API SerialPort
{
  public:
    /// @brief A serial port of a USB device.
    struct USBPortInfo {
        std::string path; ///< The path to open: /dev/ttyACM0 on Linux, COM3 on Windows
        uint16_t vendorId{}; ///< USB vendor ID of the device
        uint16_t productId{}; ///< USB product ID of the device
        std::string serial; ///< USB serial number of the device, empty if it has none
        std::string description; ///< Description of the port, if the system has one
    };

    /// @brief Lists the serial ports of the USB devices present, without opening them.
    /// Implemented on Linux (sysfs) and Windows (SetupAPI), elsewhere the list is empty.
    /// @return The ports, sorted by path.
    static std::vector<USBPortInfo> ListUSB();

    /// @brief The canonical form of a port path, for comparing paths that may name the same port.
    /// Symbolic links (/dev/serial/by-id/...) are resolved on POSIX systems; on Windows the \\.\ prefix is
    /// dropped and the name is upper cased.
    /// @return The canonical path, empty if the path does not exist (POSIX).
    static std::string CanonicalPath(const std::string& path);

    /// @brief Whether a path has the form of a serial port path on this platform (it isn't checked that the port exists):
    /// /dev/tty*, /dev/serial/*, /dev/cu.* on POSIX systems, COM<N> or \\.\COM<N> on Windows.
    static bool IsPortPath(const std::string& path);

    SerialPort();
    ~SerialPort();
    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    /// @brief Opens the port and configures it. Data that was already received is discarded.
    /// @param path The port, see the class description.
    /// @param baudRate Baud rate. It is only nominal for USB CDC ports.
    /// @return OpStatus::Success, OpStatus::InvalidValue for a baud rate the platform does not support, or
    /// OpStatus::IOFailure. Success too if the port is already open.
    OpStatus Open(const std::string& path, uint32_t baudRate = 9600);
    void Close();
    bool IsOpen() const;
    /// @brief The path the port was opened with.
    const std::string& GetPath() const { return mPath; }

    /// @brief Writes all of the data.
    /// @return OpStatus::Success, OpStatus::Timeout if not all of it was written in time, OpStatus::NotConnected
    /// if the port is not open, or OpStatus::IOFailure.
    OpStatus Write(const uint8_t* data, std::size_t length, std::chrono::milliseconds timeout);

    /// @brief Reads exactly length bytes.
    /// @param[out] received If not null, the number of bytes read, also when the read fails.
    /// @return OpStatus::Success, OpStatus::Timeout if fewer bytes came in time, OpStatus::NotConnected
    /// if the port is not open, or OpStatus::IOFailure (also when the device is gone).
    OpStatus Read(uint8_t* data, std::size_t length, std::chrono::milliseconds timeout, std::size_t* received = nullptr);

    /// @brief Discards the data that was received and not read yet.
    OpStatus FlushInput();

  private:
    std::string mPath;
    /// File descriptor on POSIX systems, HANDLE on Windows. -1 when closed (INVALID_HANDLE_VALUE on Windows).
    intptr_t mHandle;
};

} // namespace lime

#endif // LIME_SERIALPORT_H

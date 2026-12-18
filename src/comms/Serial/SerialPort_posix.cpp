#include "SerialPort.h"

#include "limesuiteng/Logger.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <fstream>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace lime {

namespace {

constexpr intptr_t InvalidHandle = -1;

/// @brief The termios speed constant of a baud rate, B0 if there is none.
speed_t ToSpeed(uint32_t baudRate)
{
    switch (baudRate)
    {
    case 1200:
        return B1200;
    case 2400:
        return B2400;
    case 4800:
        return B4800;
    case 9600:
        return B9600;
    case 19200:
        return B19200;
    case 38400:
        return B38400;
    case 57600:
        return B57600;
    case 115200:
        return B115200;
    case 230400:
        return B230400;
#ifdef B460800
    case 460800:
        return B460800;
#endif
#ifdef B500000
    case 500000:
        return B500000;
#endif
#ifdef B921600
    case 921600:
        return B921600;
#endif
#ifdef B1000000
    case 1000000:
        return B1000000;
#endif
#ifdef B2000000
    case 2000000:
        return B2000000;
#endif
#ifdef B3000000
    case 3000000:
        return B3000000;
#endif
    default:
        return B0;
    }
}

/// @brief Milliseconds left until the deadline, 0 if it has passed.
int Remaining(std::chrono::steady_clock::time_point deadline)
{
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
    return left > 0 ? static_cast<int>(left) : 0;
}

/// @brief Waits until the port is ready for the events.
/// @return OpStatus::Success, OpStatus::Timeout, or OpStatus::IOFailure (also for a hang up).
OpStatus WaitFor(int fd, short events, std::chrono::steady_clock::time_point deadline)
{
    while (true)
    {
        const int remaining = Remaining(deadline);
        pollfd pfd{ fd, events, 0 };
        const int ret = poll(&pfd, 1, remaining);
        if (ret < 0)
        {
            if (errno == EINTR)
                continue;
            return OpStatus::IOFailure;
        }
        if (ret == 0)
            return OpStatus::Timeout;
        if (pfd.revents & events)
            return OpStatus::Success;
        return OpStatus::IOFailure; // POLLERR, POLLHUP or POLLNVAL without data
    }
}

#ifdef __linux__
/// @brief Reads one hexadecimal sysfs attribute.
bool ReadHex(const std::filesystem::path& file, uint16_t& value)
{
    std::ifstream stream(file);
    unsigned int v = 0;
    if (!(stream >> std::hex >> v))
        return false;
    value = static_cast<uint16_t>(v);
    return true;
}

std::string ReadLine(const std::filesystem::path& file)
{
    std::ifstream stream(file);
    std::string line;
    std::getline(stream, line);
    return line;
}
#endif

} // namespace

std::vector<SerialPort::USBPortInfo> SerialPort::ListUSB()
{
    std::vector<USBPortInfo> ports;
#ifdef __linux__
    namespace fs = std::filesystem;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator("/sys/class/tty", ec))
    {
        // .../tty<X>/device is the USB interface (or, for usb-serial converters, their port below it):
        // the USB device is the first directory above it with an idVendor attribute
        fs::path path = fs::canonical(entry.path() / "device", ec);
        if (ec)
            continue;
        while (!path.empty() && path != path.root_path() && !fs::exists(path / "idVendor", ec))
            path = path.parent_path();
        if (!fs::exists(path / "idVendor", ec))
            continue;

        USBPortInfo port;
        if (!ReadHex(path / "idVendor", port.vendorId) || !ReadHex(path / "idProduct", port.productId))
            continue;
        port.path = "/dev/" + entry.path().filename().string();
        port.serial = ReadLine(path / "serial");
        const std::string manufacturer = ReadLine(path / "manufacturer");
        const std::string product = ReadLine(path / "product");
        port.description = manufacturer.empty() || product.empty() ? manufacturer + product : manufacturer + " " + product;
        ports.push_back(std::move(port));
    }
    std::sort(ports.begin(), ports.end(), [](const USBPortInfo& a, const USBPortInfo& b) { return a.path < b.path; });
#endif
    return ports;
}

std::string SerialPort::CanonicalPath(const std::string& path)
{
    std::error_code ec;
    const std::filesystem::path canonical = std::filesystem::canonical(path, ec);
    return ec ? std::string() : canonical.string();
}

bool SerialPort::IsPortPath(const std::string& path)
{
    return path.rfind("/dev/tty", 0) == 0 || path.rfind("/dev/serial/", 0) == 0 || path.rfind("/dev/cu.", 0) == 0;
}

SerialPort::SerialPort()
    : mHandle(InvalidHandle)
{
}

SerialPort::~SerialPort()
{
    Close();
}

bool SerialPort::IsOpen() const
{
    return mHandle != InvalidHandle;
}

OpStatus SerialPort::Open(const std::string& path, uint32_t baudRate)
{
    if (IsOpen())
        return OpStatus::Success;

    const speed_t speed = ToSpeed(baudRate);
    if (speed == B0)
        return ReportError(OpStatus::InvalidValue, "Serial port: baud rate %u is not supported", baudRate);

    // Non-blocking, so that neither open() waits for the carrier nor reads and writes block: they wait in poll()
    const int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
        return ReportError(OpStatus::IOFailure, "Serial port: failed to open %s: %s", path.c_str(), strerror(errno));

    termios tty{};
    if (tcgetattr(fd, &tty) != 0)
    {
        close(fd);
        return ReportError(OpStatus::IOFailure, "Serial port: %s is not a serial port", path.c_str());
    }
    cfmakeraw(&tty);
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CREAD | CLOCAL;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tty) != 0)
    {
        close(fd);
        return ReportError(OpStatus::IOFailure, "Serial port: failed to configure %s: %s", path.c_str(), strerror(errno));
    }

    int lines = TIOCM_DTR | TIOCM_RTS;
    ioctl(fd, TIOCMBIS, &lines); // opening raises them already, unless HUPCL was cleared by an earlier user
    tcflush(fd, TCIOFLUSH);
    mHandle = fd;
    mPath = path;
    return OpStatus::Success;
}

void SerialPort::Close()
{
    if (mHandle != InvalidHandle)
        close(static_cast<int>(mHandle));
    mHandle = InvalidHandle;
}

OpStatus SerialPort::Write(const uint8_t* data, std::size_t length, std::chrono::milliseconds timeout)
{
    if (!IsOpen())
        return OpStatus::NotConnected;
    const int fd = static_cast<int>(mHandle);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::size_t written = 0;
    while (written < length)
    {
        const ssize_t n = write(fd, data + written, length - written);
        if (n > 0)
        {
            written += n;
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            return ReportError(OpStatus::IOFailure, "Serial port: write to %s failed: %s", mPath.c_str(), strerror(errno));
        const OpStatus status = WaitFor(fd, POLLOUT, deadline);
        if (status != OpStatus::Success)
            return status;
    }
    return OpStatus::Success;
}

OpStatus SerialPort::Read(uint8_t* data, std::size_t length, std::chrono::milliseconds timeout, std::size_t* received)
{
    std::size_t count = 0;
    if (received)
        *received = 0;
    if (!IsOpen())
        return OpStatus::NotConnected;
    const int fd = static_cast<int>(mHandle);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    OpStatus status = OpStatus::Success;
    while (count < length)
    {
        status = WaitFor(fd, POLLIN, deadline);
        if (status != OpStatus::Success)
            break;
        const ssize_t n = read(fd, data + count, length - count);
        if (n > 0)
        {
            count += n;
            continue;
        }
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
            continue;
        status = OpStatus::IOFailure; // an error, or end of file: the device is gone
        break;
    }
    if (received)
        *received = count;
    return status;
}

OpStatus SerialPort::FlushInput()
{
    if (!IsOpen())
        return OpStatus::NotConnected;
    return tcflush(static_cast<int>(mHandle), TCIFLUSH) == 0 ? OpStatus::Success : OpStatus::IOFailure;
}

} // namespace lime

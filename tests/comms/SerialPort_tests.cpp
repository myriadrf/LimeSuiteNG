#include <gtest/gtest.h>

#include "comms/Serial/SerialPort.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#ifndef _WIN32
    #include <fcntl.h>
    #include <poll.h>
    #include <stdlib.h>
    #include <unistd.h>
#endif

using namespace lime;
using namespace std::chrono_literals;

#ifdef _WIN32

TEST(SerialPort, PortPaths)
{
    EXPECT_TRUE(SerialPort::IsPortPath("COM1"));
    EXPECT_TRUE(SerialPort::IsPortPath("com12"));
    EXPECT_TRUE(SerialPort::IsPortPath("\\\\.\\COM3"));
    EXPECT_FALSE(SerialPort::IsPortPath("COM"));
    EXPECT_FALSE(SerialPort::IsPortPath("COMX"));
    EXPECT_FALSE(SerialPort::IsPortPath("LPT1"));
    EXPECT_EQ(SerialPort::CanonicalPath("\\\\.\\com3"), "COM3");
    EXPECT_EQ(SerialPort::CanonicalPath("COM3"), SerialPort::CanonicalPath("\\\\.\\COM3"));
}

#else

TEST(SerialPort, PortPaths)
{
    EXPECT_TRUE(SerialPort::IsPortPath("/dev/ttyACM0"));
    EXPECT_TRUE(SerialPort::IsPortPath("/dev/ttyUSB1"));
    EXPECT_TRUE(SerialPort::IsPortPath("/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0"));
    EXPECT_TRUE(SerialPort::IsPortPath("/dev/cu.usbmodem1101"));
    EXPECT_FALSE(SerialPort::IsPortPath("/dev/limepcie0"));
    EXPECT_FALSE(SerialPort::IsPortPath("/dev/bus/usb/006/002"));
    EXPECT_FALSE(SerialPort::IsPortPath("COM3"));
    EXPECT_EQ(SerialPort::CanonicalPath("/nonexistent/ttyX"), "");
}

namespace {

/// @brief A pseudo terminal: the test talks on the master side, the SerialPort opens the slave side.
class PseudoTerminal
{
  public:
    PseudoTerminal()
    {
        mMaster = posix_openpt(O_RDWR | O_NOCTTY);
        if (mMaster < 0 || grantpt(mMaster) != 0 || unlockpt(mMaster) != 0)
            return;
        const char* name = ptsname(mMaster);
        if (name)
            mSlavePath = name;
    }
    ~PseudoTerminal()
    {
        if (mMaster >= 0)
            close(mMaster);
    }
    bool IsValid() const { return mMaster >= 0 && !mSlavePath.empty(); }
    const std::string& SlavePath() const { return mSlavePath; }
    int Master() const { return mMaster; }

    /// @brief Reads what the slave side wrote, waiting at most the timeout for it.
    std::string ReadMaster(std::size_t length, std::chrono::milliseconds timeout)
    {
        std::string data;
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (data.size() < length)
        {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
            if (left.count() <= 0)
                break;
            pollfd pfd{ mMaster, POLLIN, 0 };
            if (poll(&pfd, 1, static_cast<int>(left.count())) <= 0)
                break;
            char buffer[64];
            const ssize_t n = read(mMaster, buffer, std::min(sizeof(buffer), length - data.size()));
            if (n <= 0)
                break;
            data.append(buffer, n);
        }
        return data;
    }

  private:
    int mMaster{ -1 };
    std::string mSlavePath;
};

} // namespace

TEST(SerialPort, NotOpen)
{
    SerialPort port;
    uint8_t byte = 0;
    std::size_t received = 1;
    EXPECT_FALSE(port.IsOpen());
    EXPECT_EQ(port.Write(&byte, 1, 10ms), OpStatus::NotConnected);
    EXPECT_EQ(port.Read(&byte, 1, 10ms, &received), OpStatus::NotConnected);
    EXPECT_EQ(received, 0u);
    EXPECT_EQ(port.FlushInput(), OpStatus::NotConnected);
}

TEST(SerialPort, OpenFailures)
{
    SerialPort port;
    EXPECT_EQ(port.Open("/nonexistent/ttyX"), OpStatus::IOFailure);
    EXPECT_FALSE(port.IsOpen());
    EXPECT_EQ(port.Open("/dev/null"), OpStatus::IOFailure); // not a tty
    EXPECT_FALSE(port.IsOpen());

    PseudoTerminal pty;
    ASSERT_TRUE(pty.IsValid());
    EXPECT_EQ(port.Open(pty.SlavePath(), 12345), OpStatus::InvalidValue);
    EXPECT_FALSE(port.IsOpen());
}

TEST(SerialPort, WriteAndRead)
{
    PseudoTerminal pty;
    ASSERT_TRUE(pty.IsValid());
    SerialPort port;
    ASSERT_EQ(port.Open(pty.SlavePath(), 115200), OpStatus::Success);
    EXPECT_TRUE(port.IsOpen());
    EXPECT_EQ(port.GetPath(), pty.SlavePath());

    const std::array<uint8_t, 4> request{ 0x00, 0x11, 0x80, 0xFF };
    ASSERT_EQ(port.Write(request.data(), request.size(), 100ms), OpStatus::Success);
    EXPECT_EQ(pty.ReadMaster(request.size(), 1s), std::string(request.begin(), request.end()));

    // The reply arrives in two parts: Read() collects all of it
    const std::string reply = "\x01\x02\x03\x04\x05\x06";
    ASSERT_EQ(write(pty.Master(), reply.data(), 2), 2);
    std::array<uint8_t, 6> buffer{};
    std::size_t received = 0;
    EXPECT_EQ(port.Read(buffer.data(), 2, 100ms, &received), OpStatus::Success);
    EXPECT_EQ(received, 2u);
    ASSERT_EQ(write(pty.Master(), reply.data() + 2, 4), 4);
    EXPECT_EQ(port.Read(buffer.data() + 2, 4, 100ms, &received), OpStatus::Success);
    EXPECT_EQ(received, 4u);
    EXPECT_EQ(std::string(buffer.begin(), buffer.end()), reply);
}

TEST(SerialPort, ReadTimeout)
{
    PseudoTerminal pty;
    ASSERT_TRUE(pty.IsValid());
    SerialPort port;
    ASSERT_EQ(port.Open(pty.SlavePath()), OpStatus::Success);

    ASSERT_EQ(write(pty.Master(), "ab", 2), 2);
    std::array<uint8_t, 4> buffer{};
    std::size_t received = 0;
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(port.Read(buffer.data(), buffer.size(), 50ms, &received), OpStatus::Timeout);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    EXPECT_EQ(received, 2u);
    EXPECT_EQ(buffer[0], 'a');
    EXPECT_EQ(buffer[1], 'b');
    EXPECT_GE(elapsed, 45ms);
    EXPECT_LT(elapsed, 1s);
}

TEST(SerialPort, FlushInputDropsReceivedData)
{
    PseudoTerminal pty;
    ASSERT_TRUE(pty.IsValid());
    SerialPort port;
    ASSERT_EQ(port.Open(pty.SlavePath()), OpStatus::Success);

    ASSERT_EQ(write(pty.Master(), "stale", 5), 5);
    std::this_thread::sleep_for(20ms); // let the line discipline take it in
    EXPECT_EQ(port.FlushInput(), OpStatus::Success);
    ASSERT_EQ(write(pty.Master(), "x", 1), 1);
    uint8_t byte = 0;
    EXPECT_EQ(port.Read(&byte, 1, 100ms), OpStatus::Success);
    EXPECT_EQ(byte, 'x');
}

TEST(SerialPort, ReadFailsWhenTheOtherSideCloses)
{
    auto pty = std::make_unique<PseudoTerminal>();
    ASSERT_TRUE(pty->IsValid());
    SerialPort port;
    ASSERT_EQ(port.Open(pty->SlavePath()), OpStatus::Success);
    pty.reset(); // closing the master hangs up the slave, like an unplugged USB device

    uint8_t byte = 0;
    EXPECT_EQ(port.Read(&byte, 1, 100ms), OpStatus::IOFailure);
}

TEST(SerialPort, ListUSBIsSorted)
{
    const auto ports = SerialPort::ListUSB();
    for (std::size_t i = 1; i < ports.size(); ++i)
        EXPECT_LT(ports[i - 1].path, ports[i].path);
    for (const auto& port : ports)
        EXPECT_TRUE(SerialPort::IsPortPath(port.path)) << port.path;
}

#endif

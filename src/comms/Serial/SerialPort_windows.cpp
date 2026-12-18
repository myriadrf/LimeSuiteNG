#include "SerialPort.h"

#include "limesuiteng/Logger.h"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <string_view>

#ifndef NOMINMAX
    #define NOMINMAX
#endif
#include <windows.h>
#include <setupapi.h>
#include <cfgmgr32.h>

namespace lime {

namespace {

const intptr_t InvalidHandle = reinterpret_cast<intptr_t>(INVALID_HANDLE_VALUE);

/// GUID_DEVINTERFACE_COMPORT (ntddser.h), the interface class of the COM ports
const GUID ComPortInterface = { 0x86E0D1E0, 0x8089, 0x11D0, { 0x9C, 0xE4, 0x08, 0x00, 0x3E, 0x30, 0x1F, 0x73 } };

constexpr std::string_view DevicePrefix = "\\\\.\\";

HANDLE ToHandle(intptr_t handle)
{
    return reinterpret_cast<HANDLE>(handle);
}

std::string ToUpper(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return text;
}

bool StartsWith(const std::string& text, std::string_view prefix)
{
    return text.size() >= prefix.size() && text.compare(0, prefix.size(), prefix) == 0;
}

/// @brief The text of the calling thread's last error.
std::string LastErrorText()
{
    const DWORD code = GetLastError();
    char* buffer = nullptr;
    const DWORD length = FormatMessageA(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr,
        code,
        0,
        reinterpret_cast<LPSTR>(&buffer),
        0,
        nullptr);
    std::string text = length > 0 && buffer ? std::string(buffer, length) : std::string();
    LocalFree(buffer);
    while (!text.empty() && (text.back() == '\n' || text.back() == '\r' || text.back() == ' ' || text.back() == '.'))
        text.pop_back();
    return text + " (error " + std::to_string(code) + ")";
}

/// @brief Milliseconds left until the deadline, 0 if it has passed.
DWORD Remaining(std::chrono::steady_clock::time_point deadline)
{
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
    if (left <= 0)
        return 0;
    return static_cast<DWORD>(std::min<long long>(left, MAXDWORD - 1));
}

/// @brief Parses the 4 hexadecimal digits after a tag ("VID_", "PID_") in a device ID.
bool ParseId(const std::string& deviceId, std::string_view tag, uint16_t& value)
{
    const std::size_t pos = deviceId.find(tag);
    if (pos == std::string::npos || pos + tag.size() + 4 > deviceId.size())
        return false;
    unsigned int v = 0;
    for (std::size_t i = pos + tag.size(); i < pos + tag.size() + 4; ++i)
    {
        const char c = deviceId[i];
        if (!std::isxdigit(static_cast<unsigned char>(c)))
            return false;
        v = v * 16 +
            (std::isdigit(static_cast<unsigned char>(c)) ? c - '0' : std::toupper(static_cast<unsigned char>(c)) - 'A' + 10);
    }
    value = static_cast<uint16_t>(v);
    return true;
}

/** @brief Finds the USB device that a device node belongs to: the node itself or one of its ancestors
  whose ID has the form USB\VID_xxxx&PID_xxxx\<instance>.

  A CDC ACM port is a function of the USB device (USB\VID_xxxx&PID_xxxx&MI_00\...) or the device itself,
  a port of an FTDI converter is a child of it (FTDIBUS\VID_xxxx+PID_xxxx+<serial>\0000).
 */
bool FindUSBDeviceId(DEVINST node, std::string& deviceId)
{
    constexpr int MaxDepth = 8;
    for (int depth = 0; depth < MaxDepth; ++depth)
    {
        char id[MAX_DEVICE_ID_LEN + 1]{};
        if (CM_Get_Device_IDA(node, id, MAX_DEVICE_ID_LEN, 0) != CR_SUCCESS)
            return false;
        const std::string upper = ToUpper(id);
        if (StartsWith(upper, "USB\\VID_") && upper.find("&MI_") == std::string::npos)
        {
            deviceId = id;
            return true;
        }
        DEVINST parent = 0;
        if (CM_Get_Parent(&parent, node, 0) != CR_SUCCESS)
            return false;
        node = parent;
    }
    return false;
}

std::string ReadPortName(HDEVINFO set, SP_DEVINFO_DATA& device)
{
    HKEY key = SetupDiOpenDevRegKey(set, &device, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
    if (key == INVALID_HANDLE_VALUE)
        return {};
    char name[256]{};
    DWORD size = sizeof(name) - 1;
    DWORD type = 0;
    std::string portName;
    if (RegQueryValueExA(key, "PortName", nullptr, &type, reinterpret_cast<LPBYTE>(name), &size) == ERROR_SUCCESS && type == REG_SZ)
        portName.assign(name, strnlen(name, size));
    RegCloseKey(key);
    return portName;
}

std::string ReadFriendlyName(HDEVINFO set, SP_DEVINFO_DATA& device)
{
    char name[256]{};
    if (!SetupDiGetDeviceRegistryPropertyA(
            set, &device, SPDRP_FRIENDLYNAME, nullptr, reinterpret_cast<PBYTE>(name), sizeof(name) - 1, nullptr))
        return {};
    return name;
}

/// @brief Applies the timeouts of one read or write.
bool SetTimeouts(HANDLE handle, DWORD readTimeout, DWORD writeTimeout)
{
    COMMTIMEOUTS timeouts{};
    // With interval and multiplier MAXDWORD a read returns as soon as any data is there, or waits for the
    // first byte for at most the constant
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
    timeouts.ReadTotalTimeoutConstant = std::max<DWORD>(readTimeout, 1);
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = std::max<DWORD>(writeTimeout, 1);
    return SetCommTimeouts(handle, &timeouts) != 0;
}

} // namespace

std::vector<SerialPort::USBPortInfo> SerialPort::ListUSB()
{
    std::vector<USBPortInfo> ports;
    HDEVINFO set = SetupDiGetClassDevsA(&ComPortInterface, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (set == INVALID_HANDLE_VALUE)
        return ports;

    SP_DEVINFO_DATA device{};
    device.cbSize = sizeof(device);
    for (DWORD index = 0; SetupDiEnumDeviceInfo(set, index, &device); ++index)
    {
        const std::string portName = ReadPortName(set, device);
        if (!IsPortPath(portName))
            continue;
        std::string deviceId;
        if (!FindUSBDeviceId(device.DevInst, deviceId))
            continue;

        USBPortInfo port;
        const std::string upper = ToUpper(deviceId);
        if (!ParseId(upper, "VID_", port.vendorId) || !ParseId(upper, "PID_", port.productId))
            continue;
        port.path = portName;
        // The instance part of a USB device ID is its serial number, or an ID that Windows made up (with '&' in it)
        // for a device without one
        const std::size_t slash = deviceId.rfind('\\');
        if (slash != std::string::npos && deviceId.find('&', slash) == std::string::npos)
            port.serial = deviceId.substr(slash + 1);
        port.description = ReadFriendlyName(set, device);
        ports.push_back(std::move(port));
    }
    SetupDiDestroyDeviceInfoList(set);

    // COM2 before COM10
    std::sort(ports.begin(), ports.end(), [](const USBPortInfo& a, const USBPortInfo& b) {
        return a.path.size() != b.path.size() ? a.path.size() < b.path.size() : a.path < b.path;
    });
    return ports;
}

std::string SerialPort::CanonicalPath(const std::string& path)
{
    std::string name = ToUpper(path);
    if (StartsWith(name, DevicePrefix))
        name.erase(0, DevicePrefix.size());
    return name;
}

bool SerialPort::IsPortPath(const std::string& path)
{
    const std::string name = CanonicalPath(path);
    if (!StartsWith(name, "COM") || name.size() == 3)
        return false;
    return std::all_of(name.begin() + 3, name.end(), [](unsigned char c) { return std::isdigit(c); });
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
    if (baudRate == 0)
        return ReportError(OpStatus::InvalidValue, "Serial port: baud rate %u is not supported", baudRate);

    // The \\.\ prefix is required from COM10 up
    const std::string device = StartsWith(path, DevicePrefix) ? path : std::string(DevicePrefix) + path;
    HANDLE handle = CreateFileA(device.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (handle == INVALID_HANDLE_VALUE)
        return ReportError(OpStatus::IOFailure, "Serial port: failed to open %s: %s", path.c_str(), LastErrorText().c_str());

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(handle, &dcb))
    {
        const std::string error = LastErrorText();
        CloseHandle(handle);
        return ReportError(OpStatus::IOFailure, "Serial port: %s is not a serial port: %s", path.c_str(), error.c_str());
    }
    dcb.BaudRate = baudRate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fTXContinueOnXoff = TRUE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fAbortOnError = FALSE;
    if (!SetCommState(handle, &dcb))
    {
        const std::string error = LastErrorText();
        CloseHandle(handle);
        return ReportError(OpStatus::IOFailure, "Serial port: failed to configure %s: %s", path.c_str(), error.c_str());
    }
    PurgeComm(handle, PURGE_RXABORT | PURGE_RXCLEAR | PURGE_TXABORT | PURGE_TXCLEAR);
    mHandle = reinterpret_cast<intptr_t>(handle);
    mPath = path;
    return OpStatus::Success;
}

void SerialPort::Close()
{
    if (mHandle != InvalidHandle)
        CloseHandle(ToHandle(mHandle));
    mHandle = InvalidHandle;
}

OpStatus SerialPort::Write(const uint8_t* data, std::size_t length, std::chrono::milliseconds timeout)
{
    if (!IsOpen())
        return OpStatus::NotConnected;
    HANDLE handle = ToHandle(mHandle);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::size_t written = 0;
    while (written < length)
    {
        const DWORD remaining = Remaining(deadline);
        if (remaining == 0)
            return OpStatus::Timeout;
        if (!SetTimeouts(handle, remaining, remaining))
            return ReportError(OpStatus::IOFailure, "Serial port: write to %s failed: %s", mPath.c_str(), LastErrorText().c_str());
        const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(length - written, MAXDWORD));
        DWORD n = 0;
        if (!WriteFile(handle, data + written, chunk, &n, nullptr))
            return ReportError(OpStatus::IOFailure, "Serial port: write to %s failed: %s", mPath.c_str(), LastErrorText().c_str());
        if (n == 0)
            return OpStatus::Timeout; // the write timed out
        written += n;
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
    HANDLE handle = ToHandle(mHandle);
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    OpStatus status = OpStatus::Success;
    while (count < length)
    {
        const DWORD remaining = Remaining(deadline);
        if (remaining == 0)
        {
            status = OpStatus::Timeout;
            break;
        }
        if (!SetTimeouts(handle, remaining, remaining))
        {
            status = OpStatus::IOFailure;
            break;
        }
        const DWORD chunk = static_cast<DWORD>(std::min<std::size_t>(length - count, MAXDWORD));
        DWORD n = 0;
        if (!ReadFile(handle, data + count, chunk, &n, nullptr))
        {
            status = OpStatus::IOFailure; // also when the device is gone
            break;
        }
        count += n; // 0 when the wait timed out: the loop ends at the deadline
    }
    if (received)
        *received = count;
    return status;
}

OpStatus SerialPort::FlushInput()
{
    if (!IsOpen())
        return OpStatus::NotConnected;
    return PurgeComm(ToHandle(mHandle), PURGE_RXCLEAR) ? OpStatus::Success : OpStatus::IOFailure;
}

} // namespace lime

#include "LimeRFE_Identify.h"

#include "LimeRFE_Comms.h"
#include "comms/Serial/SerialPort.h"
#include "limesuiteng/Logger.h"

#include <algorithm>
#include <array>

using namespace std::literals::string_view_literals;

namespace lime {

namespace {

constexpr std::size_t PACKET_SIZE = 16;
constexpr uint8_t LIMERFE_8001P_CMD_GET_INFO = 0x11;
constexpr uint8_t LIMERFE_CMD_GET_INFO = 0xE1;

/// @brief USB IDs of the products' serial ports.
struct UsbId {
    uint16_t vendor;
    uint16_t productId; ///< 0 - any
    LimeRFE_Product product;
};
constexpr std::array<UsbId, 2> usbIds{ {
    { 0x2E8A, 0, LimeRFE_Product::LimeRFE_8001P }, // Raspberry Pi RP2040
    { 0x0403, 0x6001, LimeRFE_Product::LimeRFE }, // FTDI FT232R
} };

/// @brief Runs one GET_INFO style command.
/// @return Success and the answer, or the transfer's error.
OpStatus GetInfo(ILimeRFE_Comms& comms, uint8_t command, LimeRFE_Identity& identity)
{
    std::array<uint8_t, PACKET_SIZE> buf{};
    buf[0] = command;
    OpStatus status = comms.Transfer(buf.data(), buf.data(), buf.size());
    if (status != OpStatus::Success)
        return status;
    identity.firmwareVersion = buf[1];
    identity.hardwareVersion = buf[2];
    identity.status1 = buf[3];
    identity.status2 = buf[4];
    return OpStatus::Success;
}

/// @brief An unknown command is answered with zeros, and an empty I2C bus reads as all ones.
bool IsEmptyAnswer(const LimeRFE_Identity& identity)
{
    const bool zeros = identity.firmwareVersion == 0 && identity.hardwareVersion == 0;
    const bool ones = identity.firmwareVersion == 0xFF && identity.hardwareVersion == 0xFF;
    return zeros || ones;
}

} // namespace

std::string_view ToString(LimeRFE_Product product)
{
    switch (product)
    {
    case LimeRFE_Product::LimeRFE:
        return "LimeRFE"sv;
    case LimeRFE_Product::LimeRFE_8001P:
        return "LimeRFE-8001P"sv;
    default:
        return "Unknown"sv;
    }
}

OpStatus IdentifyLimeRFE(ILimeRFE_Comms& comms, LimeRFE_Identity& identity)
{
    identity = LimeRFE_Identity{};

    OpStatus status = comms.Hello();
    if (status != OpStatus::Success && status != OpStatus::NotSupported)
        return status;

    // Safe for every product: the LimeRFE takes it as an unknown 16 byte command
    LimeRFE_Identity answer;
    status = GetInfo(comms, LIMERFE_8001P_CMD_GET_INFO, answer);
    if (status != OpStatus::Success)
        return status;
    const bool allOnes = answer.firmwareVersion == 0xFF && answer.hardwareVersion == 0xFF;
    if (allOnes && comms.GetLink() == ILimeRFE_Comms::Link::I2C)
        return ReportError(OpStatus::NotConnected, "LimeRFE: no board answered on the I2C bus");
    if (!IsEmptyAnswer(answer))
    {
        identity = answer;
        identity.product = LimeRFE_Product::LimeRFE_8001P;
        return OpStatus::Success;
    }

    status = GetInfo(comms, LIMERFE_CMD_GET_INFO, answer);
    if (status != OpStatus::Success)
        return status;
    identity = answer;
    identity.product = IsEmptyAnswer(answer) ? LimeRFE_Product::Unknown : LimeRFE_Product::LimeRFE;
    return OpStatus::Success;
}

OpStatus ProbeLimeRFE(ILimeRFE_Comms& comms, LimeRFE_Product expected, const std::string& where, LimeRFE_Identity& identity)
{
    const std::string name(ToString(expected));
    OpStatus status = IdentifyLimeRFE(comms, identity);
    if (status != OpStatus::Success)
    {
        lime::error("%s: no answer from a board on %s", name.c_str(), where.c_str());
        return status;
    }
    if (identity.product == LimeRFE_Product::Unknown)
    {
        lime::error("%s: no %s found on %s", name.c_str(), name.c_str(), where.c_str());
        return OpStatus::NotSupported;
    }
    if (identity.product != expected)
    {
        lime::error("%s: the board on %s is a %s (firmware %i, hardware 0x%02X), not a %s",
            name.c_str(),
            where.c_str(),
            std::string(ToString(identity.product)).c_str(),
            identity.firmwareVersion,
            identity.hardwareVersion,
            name.c_str());
        return OpStatus::NotSupported;
    }
    lime::info(
        "%s on %s: firmware %i, hardware 0x%02X", name.c_str(), where.c_str(), identity.firmwareVersion, identity.hardwareVersion);
    return OpStatus::Success;
}

bool FindLimeRFESerialPort(const std::string& path, LimeRFE_SerialPort& port)
{
    const std::string target = SerialPort::CanonicalPath(path);
    if (target.empty())
        return false;
    for (const LimeRFE_SerialPort& candidate : ListLimeRFESerialPorts())
    {
        if (SerialPort::CanonicalPath(candidate.path) == target)
        {
            port = candidate;
            return true;
        }
    }
    return false;
}

LimeRFE_Product GetLimeRFESerialPortProduct(const std::string& path)
{
    LimeRFE_SerialPort port;
    return FindLimeRFESerialPort(path, port) ? port.product : LimeRFE_Product::Unknown;
}

LimeRFE_Product GetLimeRFESerialPortProductOrIdentify(const std::string& path)
{
    const LimeRFE_Product product = GetLimeRFESerialPortProduct(path);
    if (product != LimeRFE_Product::Unknown)
        return product;
    LimeRFE_SerialComms comms;
    if (comms.Open(path) != OpStatus::Success)
        return LimeRFE_Product::Unknown;
    LimeRFE_Identity identity;
    if (IdentifyLimeRFE(comms, identity) != OpStatus::Success)
        return LimeRFE_Product::Unknown;
    return identity.product;
}

std::vector<LimeRFE_SerialPort> ListLimeRFESerialPorts()
{
    std::vector<LimeRFE_SerialPort> ports;
    for (const SerialPort::USBPortInfo& usb : SerialPort::ListUSB())
    {
        auto id = std::find_if(usbIds.begin(), usbIds.end(), [&](const UsbId& u) {
            return u.vendor == usb.vendorId && (u.productId == 0 || u.productId == usb.productId);
        });
        if (id == usbIds.end())
            continue;
        LimeRFE_SerialPort port;
        port.path = usb.path;
        port.serial = usb.serial;
        port.product = id->product;
        ports.push_back(port);
    }
    return ports;
}

} // namespace lime

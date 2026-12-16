#include "LimeRFESerialFactory.h"

#include <algorithm>
#include <memory>
#include <mutex>

#include "comms/Serial/SerialPort.h"
#include "limesuiteng/Logger.h"

using namespace lime;
using namespace std::literals::string_literals;

static const std::string serialMedia = "Serial"s;

/*******************************************************************
 * The boards that LimeRFESerialFactory entries registered, the
 * probing factory looks them up by the product a board identifies as.
 ******************************************************************/
static std::mutex gBoardsMutex;
static std::vector<std::shared_ptr<const LimeRFESerialBoardDescriptor>> gBoards;

static void AddBoard(std::shared_ptr<const LimeRFESerialBoardDescriptor> board)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    gBoards.push_back(std::move(board));
}

static void RemoveBoard(const std::string& name)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    gBoards.erase(
        std::remove_if(gBoards.begin(), gBoards.end(), [&](const auto& board) { return board->name == name; }), gBoards.end());
}

static std::shared_ptr<const LimeRFESerialBoardDescriptor> FindBoard(LimeRFE_Product product)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    for (const auto& board : gBoards)
        if (board->product == product)
            return board;
    return nullptr;
}

static std::shared_ptr<const LimeRFESerialBoardDescriptor> FindBoard(const std::string& name)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    for (const auto& board : gBoards)
        if (board->name == name)
            return board;
    return nullptr;
}

/*******************************************************************
 * Helpers
 ******************************************************************/
static bool IsSerialMedia(const DeviceHandle& hint)
{
    return hint.media.empty() || serialMedia.find(hint.media) != std::string::npos;
}

/// Whether a hint's name selects the board. "LimeRFE" is a prefix of "LimeRFE-8001P": a hint with the full name of
/// a board selects only that board, other names select the boards whose name contains them.
static bool NameMatches(const std::string& boardName, const std::string& hintName)
{
    if (hintName.empty() || hintName == boardName)
        return true;
    if (FindBoard(hintName))
        return false;
    return boardName.find(hintName) != std::string::npos;
}

/// The hint without its name, which NameMatches() has checked already.
static DeviceHandle WithoutName(const DeviceHandle& hint)
{
    DeviceHandle stripped = hint;
    stripped.name.clear();
    return stripped;
}

/*******************************************************************
 * LimeRFESerialFactory
 ******************************************************************/
LimeRFESerialFactory::LimeRFESerialFactory(const std::string& registryName, LimeRFESerialBoardDescriptor descriptor)
    : DeviceRegistryEntry(registryName)
    , board(std::move(descriptor))
{
    AddBoard(std::make_shared<const LimeRFESerialBoardDescriptor>(board));
}

LimeRFESerialFactory::~LimeRFESerialFactory()
{
    RemoveBoard(board.name);
}

DeviceHandle LimeRFESerialFactory::MakeHandle(const LimeRFE_SerialPort& port) const
{
    DeviceHandle handle;
    handle.media = serialMedia;
    handle.name = board.name;
    handle.addr = port.path;
    handle.serial = port.serial;
    return handle;
}

std::vector<DeviceHandle> LimeRFESerialFactory::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    if (!IsSerialMedia(hint) || !NameMatches(board.name, hint.name))
        return handles;
    const DeviceHandle filter = WithoutName(hint);

    // A path to a port, possibly a symbolic link such as /dev/serial/by-id/...
    LimeRFE_SerialPort port;
    if (!hint.addr.empty() && FindLimeRFESerialPort(hint.addr, port))
    {
        if (port.product != board.product)
            return handles;
        DeviceHandle handle = MakeHandle(port);
        handle.addr = hint.addr;
        if (handle.IsEqualIgnoringEmpty(filter))
            handles.push_back(handle);
        return handles;
    }

    for (const LimeRFE_SerialPort& candidate : ListLimeRFESerialPorts())
    {
        if (candidate.product != board.product)
            continue;
        DeviceHandle handle = MakeHandle(candidate);
        if (handle.IsEqualIgnoringEmpty(filter))
            handles.push_back(handle);
    }
    return handles;
}

std::vector<DeviceHandle> LimeRFESerialFactory::identify(const DeviceHandle& hint)
{
    if (hint.addr.empty() || !IsSerialMedia(hint) || !NameMatches(board.name, hint.name))
        return {};

    LimeRFE_SerialPort port;
    if (!FindLimeRFESerialPort(hint.addr, port) || port.product != board.product)
        return {};

    // The serial number is the USB device's, found along with the USB IDs
    DeviceHandle handle = MakeHandle(port);
    handle.addr = hint.addr;
    return { handle };
}

SDRDevice* LimeRFESerialFactory::make(const DeviceHandle& handle)
{
    if (handle.addr.empty())
        return nullptr;
    return board.open(handle.addr);
}

/*******************************************************************
 * LimeRFESerialProbingFactory
 ******************************************************************/
/// Whether the hint names a serial port that no LimeRFESerialFactory recognizes by its USB IDs.
/// Without media=Serial only serial port paths are taken (SerialPort::IsPortPath()), so the addresses of other boards
/// are not claimed.
static bool IsUnknownSerialPort(const DeviceHandle& hint)
{
    if (hint.addr.empty() || !IsSerialMedia(hint))
        return false;
    const bool serialPath = !hint.media.empty() || SerialPort::IsPortPath(hint.addr);
    if (!serialPath)
        return false;
    LimeRFE_SerialPort port;
    return !FindLimeRFESerialPort(hint.addr, port);
}

LimeRFESerialProbingFactory::LimeRFESerialProbingFactory()
    : DeviceRegistryEntry("LimeRFE_Serial"s)
{
}

std::vector<DeviceHandle> LimeRFESerialProbingFactory::identify(const DeviceHandle& hint)
{
    if (!IsUnknownSerialPort(hint))
        return {};

    // The board, and so the name, is known only after probing
    DeviceHandle handle;
    handle.media = serialMedia;
    handle.addr = hint.addr;
    return { handle };
}

std::vector<DeviceHandle> LimeRFESerialProbingFactory::enumerate(const DeviceHandle& hint)
{
    // Only the port that the hint names is probed: opening a port resets the LimeRFE's MCU, and a port without the
    // USB IDs of a LimeRFE product is most likely some other device
    if (!IsUnknownSerialPort(hint))
        return {};

    const auto board = FindBoard(GetLimeRFESerialPortProductOrIdentify(hint.addr));
    if (!board || !NameMatches(board->name, hint.name))
        return {};

    DeviceHandle handle;
    handle.media = serialMedia;
    handle.name = board->name;
    handle.addr = hint.addr;
    if (!handle.IsEqualIgnoringEmpty(WithoutName(hint)))
        return {};
    return { handle };
}

SDRDevice* LimeRFESerialProbingFactory::make(const DeviceHandle& handle)
{
    if (handle.addr.empty())
        return nullptr;

    // A handle from enumerate() has the probed board's name
    auto board = FindBoard(handle.name);
    if (!board)
        board = FindBoard(GetLimeRFESerialPortProductOrIdentify(handle.addr));
    if (!board)
    {
        lime::error("LimeRFE: no LimeRFE family board found on %s", handle.addr.c_str());
        return nullptr;
    }
    return board->open(handle.addr);
}

void __loadDeviceFactoryLimeRFESerial(void) //TODO fixme replace with LoadLibrary/dlopen
{
    static LimeRFESerialProbingFactory factory; // self register on initialization
}

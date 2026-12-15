#include "PCIeBoardFactory.h"

#include <algorithm>
#include <mutex>

#include "CommonFunctions.h"
#include "limesuiteng/ToString.h"
#include "comms/PCIe/LimePCIe_ControlCommandsPipe.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "comms/PCIe/LA9310_ControlCommandsPipe.h"
#include "chips/LA9310/LA9310.h"
#include "protocols/LMS64CProtocol.h"

using namespace lime;
using namespace std::literals::string_literals;

static const std::string pcieMedia = "PCIe"s;

/// The node's media: PCIe<generation>x<lanes> (e.g. PCIe3x1), just PCIe if sysfs doesn't tell the link.
static std::string MediaOf(const LimePCIe::DeviceNode& node)
{
    if (node.linkGeneration == 0 || node.linkWidth == 0)
        return pcieMedia;
    return pcieMedia + std::to_string(node.linkGeneration) + "x"s + std::to_string(node.linkWidth);
}

/*******************************************************************
 * The boards that PCIeBoardFactory entries registered, the probing
 * factories look them up by GET_INFO device ID.
 ******************************************************************/
static std::mutex gBoardsMutex;
static std::vector<std::shared_ptr<const PCIeBoardDescriptor>> gBoards;

static void AddBoard(std::shared_ptr<const PCIeBoardDescriptor> board)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    gBoards.push_back(std::move(board));
}

static void RemoveBoard(const std::string& name, LimePCIe::Backend backend)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    gBoards.erase(
        std::remove_if(
            gBoards.begin(), gBoards.end(), [&](const auto& board) { return board->name == name && board->backend == backend; }),
        gBoards.end());
}

// Whether any board claims the node's PCI ID as its own
static bool IsBoardSpecific(const LimePCIe::DeviceNode& node)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    for (const auto& board : gBoards)
        if (board->backend == node.backend && board->pciIds.count({ node.vendorId, node.deviceId }) != 0)
            return true;
    return false;
}

static std::shared_ptr<const PCIeBoardDescriptor> FindBoard(LimePCIe::Backend backend, eLMS_DEV boardId)
{
    std::lock_guard<std::mutex> lock(gBoardsMutex);
    for (const auto& board : gBoards)
        if (board->backend == backend && board->boardId == boardId)
            return board;
    return nullptr;
}

/*******************************************************************
 * Helpers
 ******************************************************************/
/// Asks the device's firmware for its GET_INFO, the board's identity and serial number.
static OpStatus ReadFirmwareInfo(LimePCIe::Backend backend, const std::string& path, LMS64CProtocol::FirmwareInfo& fw)
{
    switch (backend)
    {
    case LimePCIe::Backend::LitePCIe: {
        auto port = std::make_shared<LimePCIe>();
        OpStatus status = port->Open(path, O_RDWR);
        if (status != OpStatus::Success)
            return status;
        LimePCIe_ControlCommandsPipe pipe(port);
        return LMS64CProtocol::GetFirmwareInfo(pipe, fw, 0);
    }
    case LimePCIe::Backend::LA9310: {
        auto port = std::make_shared<LA9310_PCIe>();
        OpStatus status = port->Open(path, O_RDWR);
        if (status != OpStatus::Success)
            return status;
        // GET_INFO is served by the M4 firmware, which is loaded only when the device is made
        if (!LA9310(port).IsM4CoreProgrammed())
            return OpStatus::NotConnected;
        LA9310_ControlCommandsPipe pipe(port);
        return LMS64CProtocol::GetFirmwareInfo(pipe, fw, 0);
    }
    default:
        return OpStatus::NotSupported;
    }
}

OpStatus lime::ReadPCIeFirmwareInfo(LimePCIe::Backend backend, const std::string& path, PCIeProbeResult& result)
{
    LMS64CProtocol::FirmwareInfo fw{};
    const OpStatus status = ReadFirmwareInfo(backend, path, fw);
    if (status != OpStatus::Success)
        return status;
    result.boardId = static_cast<eLMS_DEV>(fw.deviceId);
    result.serial = intToHex(fw.boardSerialNumber);
    return OpStatus::Success;
}

/// The hint without the fields that are only known by communicating with the device.
static DeviceHandle WithoutProbedFields(const DeviceHandle& hint, bool nameIsProbed)
{
    DeviceHandle stripped = hint;
    stripped.serial.clear();
    if (nameIsProbed)
        stripped.name.clear();
    return stripped;
}

/// The device node that hint.addr names exactly, if any.
static bool NodeOfAddress(const DeviceHandle& hint, LimePCIe::DeviceNode& node)
{
    if (hint.addr.empty())
        return false;
    if (!LimePCIe::GetDeviceNode(hint.addr, node))
        return false;
    return hint.media.empty() || MediaOf(node).find(hint.media) != std::string::npos;
}

/*******************************************************************
 * PCIeBoardFactory
 ******************************************************************/
PCIeBoardFactory::PCIeBoardFactory(const std::string& registryName, PCIeBoardDescriptor descriptor)
    : DeviceRegistryEntry(registryName)
    , board(std::move(descriptor))
{
    AddBoard(std::make_shared<const PCIeBoardDescriptor>(board));
}

PCIeBoardFactory::~PCIeBoardFactory()
{
    RemoveBoard(board.name, board.backend);
}

bool PCIeBoardFactory::Serves(const LimePCIe::DeviceNode& node) const
{
    return node.backend == board.backend && board.pciIds.count({ node.vendorId, node.deviceId }) != 0;
}

DeviceHandle PCIeBoardFactory::MakeHandle(const LimePCIe::DeviceNode& node) const
{
    DeviceHandle handle;
    handle.media = MediaOf(node);
    handle.name = board.name;
    handle.addr = node.path;
    return handle;
}

std::vector<DeviceHandle> PCIeBoardFactory::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    const DeviceHandle knownHint = WithoutProbedFields(hint, false);

    for (const LimePCIe::DeviceNode& node : LimePCIe::GetDeviceNodes())
    {
        if (!Serves(node))
            continue;

        DeviceHandle handle = MakeHandle(node);
        // Skip the devices that the hint rules out before communicating with them
        if (!handle.IsEqualIgnoringEmpty(knownHint))
            continue;

        // The serial number is only known by the firmware, it stays empty if the device does not answer
        LMS64CProtocol::FirmwareInfo fw{};
        if (ReadFirmwareInfo(board.backend, node.path, fw) == OpStatus::Success)
            handle.serial = intToHex(fw.boardSerialNumber);

        if (handle.IsEqualIgnoringEmpty(hint))
            handles.push_back(handle);
    }
    return handles;
}

std::vector<DeviceHandle> PCIeBoardFactory::identify(const DeviceHandle& hint)
{
    LimePCIe::DeviceNode node;
    if (!NodeOfAddress(hint, node) || !Serves(node))
        return {};
    return { MakeHandle(node) };
}

SDRDevice* PCIeBoardFactory::make(const DeviceHandle& handle)
{
    return board.make(handle);
}

/*******************************************************************
 * PCIeProbingFactory
 ******************************************************************/
PCIeProbingFactory::PCIeProbingFactory(const std::string& registryName, LimePCIe::Backend backend, PCIeProbe probe)
    : DeviceRegistryEntry(registryName)
    , backend(backend)
    , probe(std::move(probe))
{
}

bool PCIeProbingFactory::Serves(const LimePCIe::DeviceNode& node) const
{
    return node.backend == backend && !IsBoardSpecific(node);
}

std::shared_ptr<const PCIeBoardDescriptor> PCIeProbingFactory::Probe(const std::string& path, DeviceHandle& handle) const
{
    PCIeProbeResult result;
    const OpStatus status = probe(path, result);
    if (status != OpStatus::Success)
    {
        lime::warning("%s: failed to identify %s (%s)", name().c_str(), path.c_str(), ToString(status).c_str());
        return nullptr;
    }

    if (result.boardId == LMS_DEV_UNKNOWN)
    {
        lime::warning("%s: %s could not be identified", name().c_str(), path.c_str());
        return nullptr;
    }

    const auto board = FindBoard(backend, result.boardId);
    if (!board)
    {
        lime::warning("%s: %s is an unsupported board (device ID %i)", name().c_str(), path.c_str(), result.boardId);
        return nullptr;
    }
    handle.name = board->name;
    handle.serial = result.serial;
    return board;
}

std::vector<DeviceHandle> PCIeProbingFactory::enumerate(const DeviceHandle& hint)
{
    std::vector<DeviceHandle> handles;
    const DeviceHandle knownHint = WithoutProbedFields(hint, true);

    for (const LimePCIe::DeviceNode& node : LimePCIe::GetDeviceNodes())
    {
        if (!Serves(node))
            continue;

        DeviceHandle handle;
        handle.media = MediaOf(node);
        handle.addr = node.path;
        // Skip the devices that the hint rules out before communicating with them
        if (!handle.IsEqualIgnoringEmpty(knownHint))
            continue;

        if (!Probe(node.path, handle))
            continue;

        if (handle.IsEqualIgnoringEmpty(hint))
            handles.push_back(handle);
    }
    return handles;
}

std::vector<DeviceHandle> PCIeProbingFactory::identify(const DeviceHandle& hint)
{
    LimePCIe::DeviceNode node;
    if (!NodeOfAddress(hint, node) || !Serves(node))
        return {};

    // The node is served here, but which board it is needs probing: the name stays empty
    DeviceHandle handle;
    handle.media = MediaOf(node);
    handle.addr = node.path;
    return { handle };
}

SDRDevice* PCIeProbingFactory::make(const DeviceHandle& handle)
{
    LimePCIe::DeviceNode node;
    if (!LimePCIe::GetDeviceNode(handle.addr, node) || !Serves(node))
    {
        lime::ReportError(OpStatus::FileNotFound, "%s: no such device (%s)", name().c_str(), handle.Serialize().c_str());
        return nullptr;
    }

    DeviceHandle probed = handle;
    probed.addr = node.path;
    const auto board = Probe(node.path, probed);
    if (!board)
    {
        lime::ReportError(OpStatus::NotSupported, "%s: unrecognized device (%s)", name().c_str(), handle.Serialize().c_str());
        return nullptr;
    }
    return board->make(probed);
}

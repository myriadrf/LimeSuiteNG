#include "boards/PCIeBoardFactory.h"

#include "CommonFunctions.h"
#include "chips/LA9310/DSPI.h"
#include "chips/LA9310/LA9310.h"
#include "comms/PCIe/LA9310_ControlCommandsPipe.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "protocols/LMS64CProtocol.h"

using namespace lime;
using namespace std::literals::string_literals;

// The boards register themselves with their own PCI IDs (see PCIeBoardFactory). The factories here take the
// devices that have a generic PCI ID and ask them which board they are.

void __loadDeviceFactoryLitePCIe(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // FPGA vendor IDs (Xilinx, Altera), any of the LitePCIe boards can use them. The gateware answers GET_INFO.
    static PCIeProbingFactory factory(
        "LitePCIe"s, LimePCIe::Backend::LitePCIe, [](const std::string& path, PCIeProbeResult& result) {
            return ReadPCIeFirmwareInfo(LimePCIe::Backend::LitePCIe, path, result);
        });
}

namespace {

// The highest DSPI input clock: half of the highest platform clock, 640 MHz
constexpr uint32_t DSPI_MAX_INPUT_CLOCK_HZ = 320000000;
// The LMS7002M SPI clock for the probe, it reads back reliably up to about 20 MHz
constexpr uint32_t LMS7002M_PROBE_SCK_HZ = 20000000;

constexpr uint16_t LMS7002M_VERSION_ADDRESS = 0x002F;
constexpr uint16_t LMS7002M_VER = 7; // bits 15:11 of the version register

/// Whether an LMS7002M answers on the DSPI, read directly by the host.
OpStatus ProbeLMS7002M(std::shared_ptr<LA9310_PCIe> port, const std::string& path, bool& found)
{
    found = false;
    LA9310_DSPI dspi(port, DSPI_MAX_INPUT_CLOCK_HZ, LMS7002M_PROBE_SCK_HZ);
    if (dspi.Status() != OpStatus::Success)
        return dspi.Status();

    const uint32_t mosi = static_cast<uint32_t>(LMS7002M_VERSION_ADDRESS) << 16; // read
    uint32_t miso = 0;
    const OpStatus status = dspi.Transact(&mosi, &miso, 1);
    if (status != OpStatus::Success)
        return status;

    const uint16_t version = miso & 0xFFFF;
    found = (version >> 11) == LMS7002M_VER;
    lime::debug("%s: LMS7002M version register 0x%04X%s", path.c_str(), version, found ? "" : ", no LMS7002M");
    return OpStatus::Success;
}

/// Identifies an LA9310 based board. The M4 firmware, which answers GET_INFO, is loaded by the board itself when
/// it's made, so a device may not have one running:
///  - RCW completion: the M4 firmware completes RCW in its reset handshake. If it's complete, a firmware has run
///    and may still be using the DSPI, so the LMS7002M must not be accessed from here: if the boot handshake scratch
///    register shows a firmware that has booted and initialized, ask it (GET_INFO), otherwise the board can't be told.
///  - If RCW is not complete, no firmware is present, or at least none that uses the DSPI: read the LMS7002M's
///    version register through the DSPI controller directly. An LMS7002M on it makes it a LimeSDR-Micro.
OpStatus ProbeLA9310(const std::string& path, PCIeProbeResult& result)
{
    auto port = std::make_shared<LA9310_PCIe>();
    OpStatus status = port->Open(path, O_RDWR);
    if (status != OpStatus::Success)
        return status;

    // Keeps other programs from loading a firmware, or running commands, while it's probed
    const LimePCIe::InterfaceClaim claim(*port, PCIeInterface::Control);
    if (!claim)
        return claim.Status();

    LA9310 soc(port);
    if (soc.IsRCWComplete())
    {
        if (!soc.IsM4CoreProgrammed())
        {
            lime::debug("%s: a firmware has run, but it has not completed the boot handshake", path.c_str());
            return OpStatus::Success; // unknown
        }

        LA9310_ControlCommandsPipe pipe(port);
        LMS64CProtocol::FirmwareInfo fw{};
        status = LMS64CProtocol::GetFirmwareInfo(pipe, fw, 0);
        if (status != OpStatus::Success)
            return status;
        result.boardId = static_cast<eLMS_DEV>(fw.deviceId);
        result.serial = intToHex(fw.boardSerialNumber);
        return OpStatus::Success;
    }

    // No firmware uses the DSPI
    bool hasLMS7002M = false;
    status = ProbeLMS7002M(port, path, hasLMS7002M);
    if (status != OpStatus::Success)
        return status;
    if (hasLMS7002M)
        result.boardId = LMS_DEV_LIMESDR_MICRO; // the serial number is in the EEPROM, read by the firmware
    return OpStatus::Success;
}

} // namespace

void __loadDeviceFactoryLA9310(void) //TODO fixme replace with LoadLibrary/dlopen
{
    // NXP's LA9310 IDs
    static PCIeProbingFactory factory("LA9310"s, LimePCIe::Backend::LA9310, ProbeLA9310);
}

#include "LimeSDR_Micro.h"
#include <cstdlib>
#include <functional>
#include <optional>
#include <array>
#include "limesuiteng/IRFChannel.h"
#include "limesuiteng/IRFSOC.h"
#include "chips/LMS7002M/DCCorrector.h"
#include "chips/LMS7002M/LMS7002M_Modules.h"
#include "limesuiteng/IQuadratureErrorCorrector.h"

#include <cmath>
#include <sstream>
#include <string>
#include <iostream>
#include <fstream>

#include "limesuiteng/Logger.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/ToString.h"

#include "boards/LimeSDR_Micro/LimeSDR_Micro.h"
#include "boards/LimeSDR_Micro/LimeSDR_Micro_NCO.h"
#include "chips/LA9310/firmware/LA9310_FW_Impl.h"
#include "chips/LA9310/firmware/m4_commands.h"
#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "chips/LA9310/M4_loader.h"
#include "chips/LMS7002M/validation.h"
#include "chips/LA9310/firmware/LA9310_GPS.h"
#include "chips/LA9310/firmware/PPSDO_LA9310.h"
#include "chips/LA9310/firmware/RxAGC_LA9310.h"
#include "chips/LA9310/firmware/memory_log.h"
#include "comms/PCIe/LimePCIe.h"
#include "comms/IDMA.h"
#include "boards/CustomParameterTrimDAC.h"
#include "DeviceTreeNode.h"
#include "SystemResources.h"

#include "protocols/LMS64CProtocol.h"
#include "protocols/LMS64C/SPI.h"
#include "protocols/LMS64C/LMS64C_ADF4002_SPI.h"
#include "streaming/TRXLooper.h"

#ifdef __unix__
    // Linux headers
    #include <fcntl.h> // Contains file controls like O_RDWR
    #include <errno.h> // Error integer and strerror() function
    #include <termios.h> // Contains POSIX terminal control definitions
    #include <unistd.h> // write(), read(), close()
#endif

#include "chips/LMS7002M/validation.h"
#include "chips/LMS7002M/LMS7002MCSR_Data.h"
#include "chips/LA9310/LA9310.h"
#include "chips/LA9310/CSR.h"
#include "chips/LA9310/I2C.h"
#include "protocols/LMS64CProtocol.h"
#include "streaming/TRXLooper.h"
#include "limesuiteng/IDCCorrector.h"
#include "interface/IRFTiming.h"
#include "limesuiteng/IQuadratureErrorCorrector.h"
#include "limesuiteng/IOversampler.h"
#include "limesuiteng/IToneGenerator.h"

#include "CommonFunctions.h"
#include "DeviceTreeNode.h"

#include "LA9310_TRX.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "OEMTesting.h"

using namespace std::literals::string_literals;
using namespace lime::LMS7002MCSR_Data;

using std::max;

namespace lime {

namespace limesdrmicro {

static const char* vspa_firmware_name_default = "limesdr-micro-iqplayer.eld";
static const char* m4_firmware_name_default = "limesdr-micro-m4.bin";
// XTRX board specific devices ids and data
static const uint8_t SPI_LMS7002M = 0;
static const uint8_t SPI_ADF4002 = 1;

static const CustomParameter cp_vctcxo_dac = { "VCTCXO DAC (volatile)"s, 0, 0, 65535, false };
static const CustomParameter cp_board_temperature = { "Temperature on-board "s, 1, 0, 65535, true };
// Read from the LA9310's Thermal Monitoring Unit by the host, not through the M4 firmware
static const CustomParameter cp_soc_temperature_vspa = { "Temperature LA9310 (VSPA)"s, 2, 0, 125, true };
static const CustomParameter cp_soc_temperature_dcs = { "Temperature LA9310 (ADC/DAC)"s, 3, 0, 125, true };

// Can't use hardware reset of LMS7002M as that would affect CGEN output, which is necessary for device to function.
// Just do sofware writes of all necessary defaults
// LMS7002M MCLK1 clocks the LA9310, so the M4 firmware owns the registers that make it: the MCLK1 source (0x002B),
// the AFE power (0x0082) and CGEN (0x0086-0x008C). These values match the firmware's routing,
// MCLK1 = TxTSPCLKA = CGEN, but InitLMS7002M() keeps the MCLK1 source and CGEN as the firmware has set them.
// 0x0082 keeps both ADC1 and DAC1 powered, which suits both the current and the older (RxTSPCLKA) routing.
// Its ISEL_DAC_AFE stays at the chip default (4): CalibrateTxGain() keeps it, and on channel A, which the LA9310 DAC
// also drives, the lowest DAC current (0) lets DC grow with CG_IAMP_TBB until the loopback clips.
// The firmware also filters these fields in every LMS7002M write from the host.
static const std::vector<std::pair<uint16_t, uint16_t>> lms7002defaultsOverrides_LimeSDR_Micro = {
    { 0x0021, 0x0E9F },
    { 0x002A, 0x0086 },
    { 0x002B, 0x0018 },
    { 0x002C, 0xFFFF },
    { 0x002E, 0x0000 },
    { 0x0081, 0x0000 },
    { 0x0082, 0x800B },
    { 0x0084, 0x0400 },
    { 0x0085, 0x0001 },
    { 0x0086, 0x4901 },
    { 0x008A, 0x0514 },
    { 0x008C, 0x267B },
    { 0x0092, 0x0001 },
    { 0x0093, 0x0000 },
    { 0x0094, 0x0000 },
    { 0x0095, 0x0000 },
    { 0x0096, 0x0000 },
    { 0x0097, 0x0000 },
    { 0x0098, 0x0000 },
    { 0x0099, 0x6565 },
    { 0x009A, 0x658C },
    { 0x009B, 0x6565 },
    { 0x009C, 0x658C },
    { 0x009D, 0x6565 },
    { 0x009E, 0x658C },
    { 0x009F, 0x658C },
    { 0x00A0, 0x6565 },
    { 0x00A1, 0x6565 },
    { 0x00A2, 0x6565 },
    { 0x00A3, 0x6565 },
    { 0x00A4, 0x6565 },
    { 0x00A5, 0x6565 },
    { 0x00A6, 0x000F },
    { 0x00A7, 0x6565 },
    { 0x00A8, 0x0000 },
    { 0x0100, 0x3409 },
    { 0x0101, 0x7FFE },
    { 0x0102, 0x3180 },
    { 0x0103, 0x0A12 },
    { 0x0104, 0x0088 },
    { 0x0105, 0x0007 },
    { 0x0106, 0x318C },
    { 0x0107, 0x318C },
    { 0x0108, 0x210C },
    { 0x0109, 0x61C1 },
    { 0x010A, 0xD54C },
    { 0x010B, 0x0000 },
    { 0x010C, 0x8865 },
    { 0x010D, 0x011A },
    { 0x010E, 0x2040 },
    { 0x010F, 0x3142 },
    { 0x0110, 0x2B14 },
    { 0x0111, 0x0000 },
    { 0x0112, 0x000C },
    { 0x0113, 0x0041 },
    { 0x0114, 0x008D },
    { 0x0115, 0x000D },
    { 0x0116, 0x8180 },
    { 0x0117, 0x280C },
    { 0x0118, 0x418C },
    { 0x0119, 0xD28C },
    { 0x011A, 0x2E02 },
    { 0x011C, 0x8101 },
    { 0x011D, 0x0400 },
    { 0x011E, 0x0780 },
    { 0x011F, 0x3640 },
    { 0x0120, 0x29DC },
    { 0x0121, 0x3190 },
    { 0x0122, 0x0514 },
    { 0x0123, 0x200F },
    { 0x0124, 0x0000 },
    { 0x0125, 0x9400 },
    { 0x0126, 0x12FF },
    { 0x0200, 0x0080 },
    { 0x0400, 0x0080 },
    { 0x0440, 0x0020 },
    { 0x05C0, 0x00FF },
    { 0x05CB, 0x1F0F },
    { 0x05CC, 0x0000 },
    { 0x0600, 0x0F01 },
    { 0x0602, 0x2000 },
    { 0x0603, 0x0000 },
    { 0x0640, 0x00A1 },
    { 0x0641, 0x2040 },
};

static OpStatus ReadFileIntoVector(const std::string& filepath, std::vector<char>& data)
{
    std::ifstream inputFile;
    inputFile.open(filepath, std::ifstream::in | std::ifstream::binary);
    if (!inputFile)
        return OpStatus::FileNotFound;
    inputFile.seekg(0, std::ios_base::end);
    auto cnt = inputFile.tellg();
    inputFile.seekg(0, std::ios_base::beg);
    data.resize(cnt);
    inputFile.read(data.data(), cnt);
    inputFile.close();
    return OpStatus::Success;
}

} // namespace limesdrmicro

/// @brief Constructs a new LimeSDR_Micro object
///
/// @param spiRFsoc The communications port to the LMS7002M chip.
/// @param control The serial port communication of the device.
/// @param streamingPort The device, the samples are streamed through it (LA9310_TRX).
/// @param refClk The reference clock of the device.
LimeSDR_Micro::LimeSDR_Micro(std::shared_ptr<ISPI> spiRFsoc,
    std::shared_ptr<ISerialPort> control,
    std::shared_ptr<LA9310_PCIe> streamingPort,
    //std::shared_ptr<I2C_bus> i2c_bus,
    double refClk)
    : LMS7002M_SDRDevice()
    , lmsSPI(spiRFsoc)
    , mADFComms(std::make_shared<LMS64C_ADF4002_SPI>(control, 0))
    , mADF(std::make_unique<ADF4002>())
    , mSerialPort(control)
    , mStreamingPort(streamingPort)
    , mI2C(std::make_shared<LA9310_I2C>(streamingPort))
    , mEEPROM(mI2C, 0x50, 65536, 32)
    , mOEMDataStorage(
          mI2C,
          0x58,
          [this](bool& locked) {
              // The M4 firmware checks the lock status as the datasheet describes
              return fw ? fw->GetOTPLockStatus(locked) : OpStatus::NotConnected;
          },
          [this]() {
              // The firmware reports the serial number it cached from the identification page, have it read the
              // page again first. Older firmware reads the page on every GET_INFO and does not need this.
              if (fw)
              {
                  uint32_t vcoCswModels = 0;
                  fw->ReloadEEPROMData(vcoCswModels);
              }
              LMS64CProtocol::FirmwareInfo fwInfo{};
              LMS64CProtocol::GetFirmwareInfo(*mSerialPort, fwInfo, 0);
              LMS64CProtocol::FirmwareToDescriptor(fwInfo, mDeviceDescriptor);
          })
    , la9310(std::make_shared<LA9310>(streamingPort))
    // , mI2C(i2c_bus)
    , mConfigInProgress(false)
{
    mStreamers.resize(1);
    /// Do not perform any unnecessary configuring to device in constructor, so you
    /// could read back it's state for debugging purposes.
    SDRDescriptor& desc = mDeviceDescriptor;
    desc.name = GetDeviceName(LMS_DEV_LIMESDR_MICRO);

    OpStatus status = OpStatus::Success;
    if (!la9310->IsM4CoreProgrammed())
    {
        std::vector<char> firmware;
        const std::string m4firmware_path = lime::locateFirmwareFile(limesdrmicro::m4_firmware_name_default);
        status = limesdrmicro::ReadFileIntoVector(m4firmware_path, firmware);
        if (status == OpStatus::Success)
        {
            lime::info("Programming LimeSDR-Micro " + m4firmware_path);
            status = VerifyM4FirmwareMetadata(firmware, LMS_DEV_LIMESDR_MICRO);
            if (status == OpStatus::Success)
                status = la9310->LoadM4Firmware(firmware);
            if (status != OpStatus::Success)
                lime::error("Failed to program LimeSDR-Micro LA9310 Arm M4 firmware");
        }
        else
            lime::error("M4 firmware file not found: "s + limesdrmicro::m4_firmware_name_default);
        fw = std::make_shared<LA9310_FW_Impl>(streamingPort);
        // also load VSPA just in case it would be needed, it can be reprogrammed later
        // M4 must be successfully programmed to work with VSPA
        if (status == OpStatus::Success && !la9310->IsVSPAFirmwareLoaded())
        {
            std::vector<char> firmware;
            const std::string vspafirmware_path = lime::locateFirmwareFile(limesdrmicro::vspa_firmware_name_default);
            OpStatus status = limesdrmicro::ReadFileIntoVector(vspafirmware_path, firmware);
            if (status == OpStatus::Success)
            {
                lime::info("Programming LimeSDR-Micro VSPA " + vspafirmware_path);
                status = la9310->LoadVSPAFirmware(firmware);
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                if (status != OpStatus::Success)
                    lime::error("Failed to program LimeSDR-Micro LA9310 VSPA firmware");
            }
            else
                lime::error("VSPA firmware file not found: "s + limesdrmicro::vspa_firmware_name_default);
        }
    }
    else
        fw = std::make_shared<LA9310_FW_Impl>(streamingPort);

    iqstreamer = std::make_shared<LA9310_IQStreamer>(fw);
    gps = std::make_shared<LA9310_GPS>(fw);
    ppsdo = std::make_shared<PPSDO_LA9310>(fw);
    rxAGC = std::make_shared<RxAGC_LA9310>(fw, [this]() { return IsTDD(); });
    if (status == OpStatus::Success)
    {
        LMS64CProtocol::FirmwareInfo fw{};
        LMS64CProtocol::GetFirmwareInfo(*mSerialPort, fw, 0);
        LMS64CProtocol::FirmwareToDescriptor(fw, desc);
    }

    desc.spiSlaveIds = { { "LMS7002M"s, limesdrmicro::SPI_LMS7002M }, { "ADF4002"s, limesdrmicro::SPI_ADF4002 } };
    desc.i2cBusIds = { { "LA9310"s, 0 } };

    desc.customParameters = { limesdrmicro::cp_vctcxo_dac,
        limesdrmicro::cp_board_temperature,
        limesdrmicro::cp_soc_temperature_vspa,
        limesdrmicro::cp_soc_temperature_dcs };

    {
        RFSOCDescriptor soc = GetDefaultLMS7002MDescriptor();
        soc.antennaRange[TRXDir::Rx]["LNAH"s] = { 3.3e9, 3.8e9 };
        soc.antennaRange[TRXDir::Rx]["LNAL"s] = { 0.3e9, 2.2e9 };
        soc.antennaRange[TRXDir::Rx]["LNAW"s] = { 0.7e9, 2.6e9 };
        soc.antennaRange[TRXDir::Tx]["Band1"s] = { 3.3e9, 3.8e9 };
        soc.antennaRange[TRXDir::Tx]["Band2"s] = { 0.03e9, 1.9e9 };
        // Averages of the relative Tx to Rx levels of two boards, channel A over antennas, 2026-12-29. They choose between paths,
        // but are not accurate where the paths are close. Made with scripts/boards/antenna_response.py export --order 8
        soc.antennaResponse[TRXDir::Rx]["LNAH"s] = {
            { 300e6, 3800e6 }, { 300e6, 3800e6 }, { -6.001, 13.960, 0.154, -1.492, 1.804, 0.546, -1.423, -0.434, 2.093 }
        };
        soc.antennaResponse[TRXDir::Rx]["LNAL"s] = {
            { 300e6, 3800e6 }, { 300e6, 3800e6 }, { 4.371, -10.741, 3.641, 0.107, 1.721, -0.198, 2.259, -0.324, -1.091 }
        };
        soc.antennaResponse[TRXDir::Rx]["LNAW"s] = {
            { 300e6, 3800e6 }, { 300e6, 3800e6 }, { 1.630, -3.219, -3.795, 1.385, -3.525, -0.348, -0.835, 0.759, -1.002 }
        };
        soc.antennaResponse[TRXDir::Tx]["Band1"s] = {
            { 300e6, 3800e6 }, { 300e6, 3800e6 }, { -2.957, 10.574, 3.143, 2.350, 0.779, 1.940, -3.422, 2.841, 0.381 }
        };
        soc.antennaResponse[TRXDir::Tx]["Band2"s] = {
            { 300e6, 3800e6 }, { 300e6, 3675e6 }, { 2.957, -10.574, -3.143, -2.350, -0.779, -1.940, 3.422, -2.841, -0.381 }
        };

        soc.samplingRateRange = { 7e6, 160e6, 1 }; // going below 7MHz without decimation introduces noise

        desc.rfSOC.push_back(soc);

        std::unique_ptr<LMS7002M> chip = std::make_unique<LMS7002M>(lmsSPI);

        chip->ModifyRegistersDefaults(limesdrmicro::lms7002defaultsOverrides_LimeSDR_Micro);
        // chip->SetOnCGENChangeCallback(LMS1_UpdateFPGAInterface, this);

        uint32_t boardRefClk = fw ? fw->GetReferenceClock() : 0;
        if (boardRefClk > 0)
        {
            lime::info("LimeSDR Micro refclk: %i", boardRefClk);
            refClk = boardRefClk;
        }
        chip->SetReferenceClk_SX(TRXDir::Rx, refClk);
        chip->SetClockFreq(LMS7002M::ClockID::CLK_REFERENCE, refClk);
        mLMSChips.push_back(std::move(chip));
    }

    desc.memoryDevices[ToString(eMemoryDevice::ARM_M4)] = std::make_shared<DataStorage>(this, eMemoryDevice::ARM_M4);
    desc.memoryDevices[ToString(eMemoryDevice::VSPA)] = std::make_shared<DataStorage>(this, eMemoryDevice::VSPA);
    {
        const std::unordered_map<std::string, Region> eepromMap = {
            { "XO_DAC"s, { LIMESDR_MICRO_EEPROM_XO_DAC_ADDRESS, 2 } },
            { "VCO_CSW_MODELS"s, { LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_ADDRESS, LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_SIZE } },
        };
        desc.memoryDevices[ToString(eMemoryDevice::EEPROM)] =
            std::make_shared<DataStorage>(this, eMemoryDevice::EEPROM, std::move(eepromMap));
    }

    desc.socTree = std::make_shared<DeviceTreeNode>(this, "SDRDevice", "LimeSDR-Micro"s);
    auto la9310Node = std::make_shared<DeviceTreeNode>(iqstreamer.get(), "LA9310"s);
    la9310Node->children.push_back(
        std::make_shared<DeviceTreeNode>(iqstreamer->GetTxRFTiming().get(), IRFTiming::DeviceTreeClass, "Tx RF timing"s));
    // the GUI gets the NCOs from the RF SoC's channels, which are not created yet
    la9310Node->children.push_back(std::make_shared<DeviceTreeNode>(static_cast<SDRDevice*>(this), "VSPA_NCO"s, "VSPA NCO"s));
    la9310Node->children.push_back(
        std::make_shared<DeviceTreeNode>(static_cast<IRxAGC*>(rxAGC.get()), IRxAGC::DeviceTreeClass, "Rx AGC"s));
    desc.socTree->children.push_back(la9310Node);
    desc.socTree->children.push_back(std::make_shared<DeviceTreeNode>(mLMSChips.at(0).get(), "LMS7002M"s));
    // The ADF4002 locks the VCTCXO to an external reference, the M4 writes it on its own SPI chip select
    mADF->Initialize(mADFComms, refClk);
    desc.socTree->children.push_back(std::make_shared<DeviceTreeNode>(mADF.get(), "ADF4002"s));
    desc.socTree->children.push_back(std::make_shared<DeviceTreeNode>(gps.get(), "GPS"s));
    desc.socTree->children.push_back(std::make_shared<DeviceTreeNode>(ppsdo.get(), "PPSDO"s));
    mTrimDAC = std::make_shared<CustomParameterTrimDAC>(
        this, "VCTCXO"s, limesdrmicro::cp_vctcxo_dac, desc.memoryDevices[ToString(eMemoryDevice::EEPROM)], "XO_DAC"s);
    desc.socTree->children.push_back(std::make_shared<DeviceTreeNode>(mTrimDAC.get(), ITrimDAC::DeviceTreeClass, "VCTCXO DAC"s));
}

LimeSDR_Micro::~LimeSDR_Micro()
{
}

/// @brief Calculates the MCLK1 frequency, which is the LA9310 DCS_CLK, from the LMS7002M clock routing.
///
/// The M4 firmware chooses the routing, older firmware used RxTSPCLKA with CGEN = MCLK1 * 4, newer uses TxTSPCLKA
/// with CGEN = MCLK1.
static double GetMCLK1Frequency(LMS7002M& lms)
{
    const uint8_t mclk1src = lms.Get_SPI_Reg_bits(MCLK1SRC, true);
    const bool fromRx = (mclk1src & 1) != 0;
    double frequency = lms.GetReferenceClk_TSP(fromRx ? TRXDir::Rx : TRXDir::Tx);
    // MCLK1SRC 0 and 1 are the TSP clocks after their dividers, which divide by 2 * (N + 1) when enabled
    if (mclk1src < 2 && lms.Get_SPI_Reg_bits(fromRx ? RXDIVEN : TXDIVEN, true))
        frequency /= 2 * (lms.Get_SPI_Reg_bits(fromRx ? RXTSPCLKA_DIV : TXTSPCLKA_DIV, true) + 1);
    return frequency;
}

/// @brief Keeps the fields of a default register value that make MCLK1, at the values the chip has now.
///
/// MCLK1 clocks the LA9310, if it stopped the device would halt. The M4 firmware owns these fields, and the defaults
/// must work with any firmware's MCLK1 routing.
/// @return false if the register must not be written at all.
static bool KeepMCLK1Fields(uint16_t address, uint16_t& value, uint16_t x002B)
{
    if (address >= EN_G_CGEN.address && address <= CP2_CGEN.address)
        return false; // CGEN is the LA9310 system clock, the firmware sets it (SetSampleRate)

    if (address == MCLK1SRC.address)
    {
        const uint16_t mask = ((1u << (MCLK1SRC.msb - MCLK1SRC.lsb + 1)) - 1) << MCLK1SRC.lsb;
        value = (value & ~mask) | (x002B & mask);
    }
    return true;
}

static OpStatus InitLMS7002M(LMS7002M& lms, bool skipTune = false)
{
    const uint16_t x002B = lms.SPI_read(MCLK1SRC.address, true);

    std::vector<uint16_t> addrs;
    addrs.reserve(limesdrmicro::lms7002defaultsOverrides_LimeSDR_Micro.size() + 2);
    std::vector<uint16_t> values;
    values.reserve(limesdrmicro::lms7002defaultsOverrides_LimeSDR_Micro.size() + 2);

    addrs.push_back(0x0020);
    values.push_back(0xFFFF); // enable simultaneous A&B write

    for (const auto& val : limesdrmicro::lms7002defaultsOverrides_LimeSDR_Micro)
    {
        uint16_t value = val.second;
        if (!KeepMCLK1Fields(val.first, value, x002B))
            continue;
        addrs.push_back(val.first);
        values.push_back(value);
    }
    addrs.push_back(0x0020);
    values.push_back(0xFFFD); // back to A channel only

    // Analog DC correction DACs (Tx 0x05C3-0x05C6, Rx 0x05C7-0x05CA) to 0: like lms7002m_write_analog_dc(), the
    // value is latched by the rising edge of bit 15.
    for (uint16_t addr = 0x05C3; addr <= 0x05CA; ++addr)
    {
        addrs.push_back(addr);
        values.push_back(0x0000);
        addrs.push_back(addr);
        values.push_back(0x8000);
    }

    OpStatus status = lms.SPI_write_batch(addrs.data(), values.data(), addrs.size(), true);
    return status;
}

/// @brief Resets the VSPA IQ imbalance and DC offset correction of every VSPA channel to none. No-op if the VSPA
/// firmware is not loaded or does not have them.
static void ResetVSPACorrectors(LA9310_IQStreamer* iqstreamer)
{
    if (!iqstreamer)
        return;
    iqstreamer->SetRxDCTrackingTxHold(false);
    for (TRXDir dir : { TRXDir::Rx, TRXDir::Tx })
    {
        for (uint32_t ch = 0; ch < iqstreamer->GetChannelCount(dir); ++ch)
        {
            auto qec = dir == TRXDir::Rx ? iqstreamer->GetRxQEC(ch) : iqstreamer->GetTxQEC(ch);
            qec->SetImbalance(0, 0);
            if (dir == TRXDir::Rx)
                iqstreamer->SetRxDCTracking(ch, 0);
            auto dc = dir == TRXDir::Rx ? iqstreamer->GetRxDCCorrector(ch) : iqstreamer->GetTxDCCorrector(ch);
            dc->SetDCOffset(complex16_t(0, 0));
        }
    }
}

static double CalculateCommonSampleRate(const SDRConfig& cfg)
{
    double maxDACrequest = 0;
    double maxADCrequest = 0;
    // find highest requested sampling rate
    for (size_t i = 0; i < cfg.channel.size(); ++i)
    {
        if (cfg.channel[i].rx.enabled)
        {
            double dacRate = cfg.channel[i].rx.sampleRate; // * std::max(1u, uint(cfg.channel[i].rx.oversample));
            if (dacRate > maxDACrequest)
                maxDACrequest = dacRate;
        }
        if (cfg.channel[i].tx.enabled)
        {
            double adcRate = cfg.channel[i].tx.sampleRate; // * std::max(1u, uint(cfg.channel[i].tx.oversample));
            if (adcRate > maxADCrequest)
                maxADCrequest = adcRate;
        }
    }
    return std::max(maxADCrequest, maxDACrequest);
}

/// @return smallest power of 2 that is >= ratio, at least 1
static uint32_t PowerOf2AtLeast(double ratio)
{
    uint32_t pow2 = 1;
    while (pow2 < ratio && pow2 < (1u << 31))
        pow2 <<= 1;
    return pow2;
}

static OpStatus SetLA9310SamplingRate(
    std::shared_ptr<LA9310_FW_Impl> fw, std::shared_ptr<LA9310_IQStreamer> iqstreamer, double sampleRate, uint32_t oversample)
{
    if (!fw)
        return ReportError(OpStatus::Error, "Firmware not loaded");
    if (sampleRate <= 0)
        return OpStatus::InvalidValue; // the oversampling limits below divide by it

    constexpr double max_DCS_clock = 160e6;
    // DCS of 15MHz seems to be lowest practical limit that the chip can operate, (ADC @ 7.5MHz) going below that ADC starts to get increasingly distorted
    // and data starts exhibiting digital noise, additionally VSPA DMA has a chance to get stuck if multiburst read is used at such frequency.
    // ADC spec declares 20MHz minimum frequency, so limit DCS_IN clock to twice that.
    constexpr double min_DCS_clock = 15e6;
    constexpr double adc_spec_min_freq = 20e6;
    // ADC/DAC rates up to 80MHz use the converters' clock dividers, they run at half of DCS_CLK.
    // Faster rates run the converters at DCS_CLK.
    constexpr double half_rate_max_converter_rate = 80e6;
    const auto isHalfRate = [&](double converterRate) { return converterRate <= half_rate_max_converter_rate; };
    const auto dcsClockFor = [&](double converterRate) { return isHalfRate(converterRate) ? converterRate * 2 : converterRate; };
    const auto isUsableConverterRate = [&](double converterRate) {
        const double dcsClock = dcsClockFor(converterRate);
        return dcsClock >= min_DCS_clock && dcsClock <= max_DCS_clock;
    };

    // the same oversampling is applied to Rx and Tx, so the firmware must support it in both directions.
    // Without VSPA firmware there are no oversamplers, and nothing would oversample.
    uint32_t max_oversample = 1;
    if (iqstreamer)
    {
        auto rx = iqstreamer->GetOversampler(TRXDir::Rx, VSPA_RO0);
        auto tx = iqstreamer->GetOversampler(TRXDir::Tx, 0);
        if (rx && tx)
            max_oversample = std::min(rx->GetMaxOversample(), tx->GetMaxOversample());
    }
    while (max_oversample > 1 && sampleRate * max_oversample > max_DCS_clock)
        max_oversample >>= 1;

    // Prefer the requested oversampling, otherwise the lowest that gets the converters to at least 40MHz.
    // If that rate can't be used, take the next higher oversampling that can be, or failing that the next lower.
    constexpr double preferred_min_converter_rate = 40e6;
    uint32_t preferred_oversample =
        oversample > 0 ? PowerOf2AtLeast(oversample) : PowerOf2AtLeast(preferred_min_converter_rate / sampleRate);
    preferred_oversample = std::min(preferred_oversample, max_oversample);
    uint32_t selected_oversample = 0;
    for (uint32_t os = preferred_oversample; os <= max_oversample && selected_oversample == 0; os <<= 1)
        if (isUsableConverterRate(sampleRate * os))
            selected_oversample = os;
    for (uint32_t os = preferred_oversample >> 1; os >= 1 && selected_oversample == 0; os >>= 1)
        if (isUsableConverterRate(sampleRate * os))
            selected_oversample = os;
    if (selected_oversample == 0)
        return ReportError(OpStatus::OutOfRange,
            "Sample rate %g can't be made: with up to x%u oversampling, the ADC/DAC rate has to be %g-%g MHz",
            sampleRate,
            max_oversample,
            min_DCS_clock / 2e6,
            max_DCS_clock / 1e6);
    oversample = selected_oversample;

    const double systemClock = dcsClockFor(sampleRate * oversample);
    if (systemClock < 1.25e6) // minimal system clock that can be generated by LMS7002M CGEN
        return ReportError(OpStatus::OutOfRange, "LMS7002M Cannot satisfy requested clock rate");

    const double adc_clock = sampleRate * oversample;
    if (adc_clock < adc_spec_min_freq)
    {
        lime::log(LogLevel::Warning,
            "ADC clock (%f) below spec (%f), can operate but data reliabilty not guaranteed.",
            adc_clock,
            adc_spec_min_freq);
    }

    const bool halfRate = isHalfRate(sampleRate * oversample);
    const uint8_t adc_divider_mask = halfRate ? 0xF : 0;
    const uint8_t dac_divider_mask = halfRate ? 0x1 : 0;
    OpStatus status = fw->SetSystemClock(systemClock, adc_divider_mask, dac_divider_mask);
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to set LA9310 system clock");

    fw->phytimer.SetReferenceClock(systemClock);
    if (iqstreamer)
    {
        status = iqstreamer->SetConverterClockDivider(halfRate);
        if (status != OpStatus::Success)
            return ReportError(status, "Failed to set VSPA converter clock divider");
        // Single-burst DMA reads of the Tx samples top out at about 214 MB/s (53 MS/s). Multi-burst reads are needed
        // above that, but caused late burst ends at 30.72 MS/s, so they are used only from this rate up.
        constexpr double tx_multi_burst_min_sample_rate = 40e6;
        // Firmware that has more Tx read channels is the high rate build, which is loaded for the rates that need
        // them. For testing: LIME_TX_DDR_CHANNELS=<count>, LIME_TX_DDR_MBRE=<mask of the channels using multi-burst>.
        uint8_t txChannels = std::min<uint8_t>(2, iqstreamer->GetTxDDRMaxChannels());
        uint8_t multiBurstMask = sampleRate > tx_multi_burst_min_sample_rate ? 0xF : 0;
        if (const char* env = std::getenv("LIME_TX_DDR_CHANNELS"))
            txChannels = std::strtoul(env, nullptr, 0);
        if (const char* env = std::getenv("LIME_TX_DDR_MBRE"))
            multiBurstMask = std::strtoul(env, nullptr, 0);
        status = iqstreamer->SetTxDDRChannels(txChannels, multiBurstMask);
        if (status != OpStatus::Success)
            return ReportError(status, "Failed to set VSPA Tx DMA mode");
        for (int ch = VSPA_RO0; ch <= VSPA_RX1; ++ch)
        {
            auto ovrsample = iqstreamer->GetOversampler(TRXDir::Rx, ch);
            if (!ovrsample)
                break;
            status = ovrsample->SetOversample(oversample);
            if (status != OpStatus::Success)
                return ReportError(status, "Failed to set Rx channel %i oversampling", ch);
            // the window is in ADC samples, keep its duration
            if (iqstreamer->GetRxDCTracking(ch) != 0)
                iqstreamer->SetRxDCTracking(ch, LA9310_IQStreamer::GetRxDCTrackingWindow(adc_clock));
        }
        auto ovrsample = iqstreamer->GetOversampler(TRXDir::Tx, 0);
        if (ovrsample)
        {
            status = ovrsample->SetOversample(oversample);
            if (status != OpStatus::Success)
                return ReportError(status, "Failed to set Tx oversampling");
        }
    }
    return OpStatus::Success;
}

OpStatus LimeSDR_Micro::Configure(const SDRConfig& cfg, uint8_t socIndex)
{
    OpStatus status;
    if (!fw)
        return ReportError(OpStatus::Error, "Firmware is not loaded");
    auto& rfsoc = mLMSChips.at(0);
    LoadVCOCSWModels();

    if (cfg.referenceClockFreq > 0)
    {
        // uint32_t currentRefClk = la9310->GetReferenceClock();
        bool external = cfg.referenceClockSource != 0;
        status = fw->SetReferenceClock(cfg.referenceClockFreq, external);
        if (status != OpStatus::Success)
            return ReportError(status, "Failed to set reference clock");
    }

    if (!cfg.skipDefaults)
    {
        const bool skipTune = true;
        rxAGC->DisableAll();
        InitLMS7002M(*rfsoc, skipTune);
        ResetVSPACorrectors(iqstreamer.get());
        ResetNCOs();
        mRxDCCalibrated.fill(false);
    }

    status = LMS7002LOConfigure(*rfsoc, cfg);
    if (status != OpStatus::Success)
        return status;
    UpdateRxTxHold();

    for (int i = 0; i < 2; ++i)
    {
        status = LMS7002ChannelConfigure(*rfsoc, cfg.channel[i], i);
        if (status != OpStatus::Success)
            return status;
    }

    for (int c = 0; c < 2; ++c)
    {
        LMSSetPath(TRXDir::Tx, c, cfg.channel[c].tx.path);
        LMSSetPath(TRXDir::Rx, c, cfg.channel[c].rx.path);
    }

    double sampleRate = CalculateCommonSampleRate(cfg);
    if (sampleRate > 0)
    {
        status = SetConverterSampleRate(sampleRate, cfg.channel[0].rx.oversample);
        if (status != OpStatus::Success)
            return status;
    }
    for (int c = 0; c < 2; ++c)
    {
        // only the enabled channels: both Tx channels have the same NCO
        if (cfg.channel[c].rx.enabled)
            status = SetNCOFrequency(0, TRXDir::Rx, c, 0, cfg.channel[c].rx.NCOoffset, 0);
        if (status == OpStatus::Success && cfg.channel[c].tx.enabled)
            status = SetNCOFrequency(0, TRXDir::Tx, c, 0, cfg.channel[c].tx.NCOoffset, 0);
        if (status != OpStatus::Success)
            return status;
    }

    const bool rxCalibrated = (cfg.channel[0].rx.calibrate & CalibrationFlag::DCIQ) && cfg.channel[0].rx.enabled;
    const bool txCalibrated = (cfg.channel[0].tx.calibrate & CalibrationFlag::DCIQ) && cfg.channel[0].tx.enabled;
    std::optional<RxAGC_LA9310::Pause> pauseAGC;
    if (rxCalibrated || txCalibrated)
        pauseAGC.emplace(*rxAGC);
    if (rxCalibrated)
    {
        status = CalibrateRx(0);
        if (status != OpStatus::Success && status != OpStatus::NotImplemented)
            return status;
    }
    if (txCalibrated)
    {
        status = CalibrateTx();
    }
    // Also if the Tx calibration failed, the Rx has been calibrated
    if (rxCalibrated || (txCalibrated && mRxDCCalibrated[0]))
        CalibrateRxDCWithTx(0);
    return status;
}

const SDRDescriptor& LimeSDR_Micro::GetDescriptor() const
{
    return mDeviceDescriptor;
}

OpStatus LimeSDR_Micro::Init()
{
    LoadVCOCSWModels();
    rxAGC->DisableAll();
    const bool skipTune = true;
    OpStatus status = InitLMS7002M(*mLMSChips.at(0), skipTune);
    ResetVSPACorrectors(iqstreamer.get());
    ResetNCOs();
    mRxDCCalibrated.fill(false);
    return status;
}

OpStatus LimeSDR_Micro::Reset()
{
    return OpStatus::NotImplemented;
}

LimeSDR_Micro_NCO* LimeSDR_Micro::GetNCO(TRXDir trx, uint8_t channel)
{
    if (mRxNCOs.empty())
    {
        const auto makeNCO = [this](TRXDir dir, uint8_t apiChannel, uint32_t vspaChannel) {
            LimeSDR_Micro_NCO::Access access;
            access.read = [this, dir, vspaChannel]() -> std::optional<int32_t> {
                return iqstreamer ? iqstreamer->GetNCOFrequencyWord(dir, vspaChannel) : std::nullopt;
            };
            access.write = [this, dir, vspaChannel](int32_t word) {
                return iqstreamer ? iqstreamer->SetNCOFrequencyWord(dir, vspaChannel, word) : OpStatus::NotSupported;
            };
            access.converterRate = [this, dir, apiChannel, vspaChannel]() {
                auto oversampler = iqstreamer ? iqstreamer->GetOversampler(dir, vspaChannel) : nullptr;
                return GetSampleRate(0, dir, apiChannel) * (oversampler ? oversampler->GetOversample() : 1);
            };
            return std::make_unique<LimeSDR_Micro_NCO>(dir, std::move(access));
        };
        mTxNCOs.push_back(makeNCO(TRXDir::Tx, 0, VSPA_TX0));
        mRxNCOs.resize(VSPA_RX1 + 1);
        for (uint8_t ch = 0; ch < mRxNCOs.size(); ++ch)
        {
            const e_rx_channel vspaChannel = ApiToVSPARxChannel(ch);
            mRxNCOs.at(vspaChannel) = makeNCO(TRXDir::Rx, ch, vspaChannel);
        }
    }
    try
    {
        return trx == TRXDir::Tx ? mTxNCOs.at(ApiToVSPATxChannel(channel)).get() : mRxNCOs.at(ApiToVSPARxChannel(channel)).get();
    } catch (const std::out_of_range&)
    {
        return nullptr;
    }
}

void LimeSDR_Micro::ResetNCOs()
{
    GetNCO(TRXDir::Rx, 0); // creates them
    for (auto& nco : mRxNCOs)
        nco->Reset();
    for (auto& nco : mTxNCOs)
        nco->Reset();
}

OpStatus LimeSDR_Micro::SetConverterSampleRate(double sampleRate, uint32_t oversample)
{
    GetNCO(TRXDir::Rx, 0); // creates them
    for (auto& nco : mRxNCOs)
        nco->Load();
    for (auto& nco : mTxNCOs)
        nco->Load();
    OpStatus status = SetLA9310SamplingRate(fw, iqstreamer, sampleRate, oversample);
    if (status != OpStatus::Success)
        return status;
    for (auto& nco : mRxNCOs)
        if (OpStatus ncoStatus = nco->OnConverterRateChanged(); ncoStatus != OpStatus::Success)
            status = ncoStatus;
    for (auto& nco : mTxNCOs)
        if (OpStatus ncoStatus = nco->OnConverterRateChanged(); ncoStatus != OpStatus::Success)
            status = ncoStatus;
    return status;
}

// The LMS7002M digital NCOs are not in the data path, the VSPA has its own
double LimeSDR_Micro::GetNCOFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double& phaseOffset)
{
    phaseOffset = 0;
    LimeSDR_Micro_NCO* nco = GetNCO(trx, channel);
    return nco ? nco->GetFrequency(index) : 0;
}

OpStatus LimeSDR_Micro::SetNCOFrequency(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double frequency, double phaseOffset)
{
    LimeSDR_Micro_NCO* nco = GetNCO(trx, channel);
    if (!nco)
        return OpStatus::InvalidValue;
    if (index >= nco->GetPresetCount())
        return ReportError(OpStatus::OutOfRange, "%s NCO%i index invalid", ToString(trx).c_str(), index);
    if (phaseOffset != -1.0 && phaseOffset != 0) // -1: leave as it is
        return ReportError(OpStatus::NotSupported, "%s NCO phase offset is not supported", ToString(trx).c_str());

    // As on the LMS7002M boards: a frequency is used right away, 0 turns the NCO off
    OpStatus status = frequency == 0 ? nco->Enable(false) : OpStatus::Success;
    if (status == OpStatus::Success)
        status = nco->SetFrequency(index, frequency);
    if (status == OpStatus::Success && frequency != 0)
        status = nco->SelectPreset(index);
    if (status == OpStatus::Success && frequency != 0)
        status = nco->Enable(true);
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to set %s NCO%i frequency %g Hz", ToString(trx).c_str(), index, frequency);
    return OpStatus::Success;
}

int LimeSDR_Micro::GetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    LimeSDR_Micro_NCO* nco = GetNCO(trx, channel);
    return nco ? nco->GetSelectedPreset() : 0;
}

OpStatus LimeSDR_Micro::SetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel, int16_t index, bool downconv)
{
    LimeSDR_Micro_NCO* nco = GetNCO(trx, channel);
    if (!nco)
        return OpStatus::InvalidValue;
    if (index < 0)
        return nco->Enable(false);
    if (index >= nco->GetPresetCount())
        return OpStatus::OutOfRange;

    // downconv chooses the direction, whatever the sign of the frequency
    const double magnitude = std::abs(nco->GetFrequency(index));
    OpStatus status = nco->SetFrequency(index, downconv ? -magnitude : magnitude);
    if (status == OpStatus::Success)
        status = nco->SelectPreset(index);
    if (status == OpStatus::Success)
        status = nco->Enable(true);
    return status;
}

double LimeSDR_Micro::GetNCOOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    LimeSDR_Micro_NCO* nco = GetNCO(trx, channel);
    const double offset = nco && nco->IsEnabled() == TriState::Enabled ? nco->GetFrequency(nco->GetSelectedPreset()) : 0;
    return GetFrequency(moduleIndex, trx, channel) - offset;
}

OpStatus LimeSDR_Micro::SetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double sampleRate, uint8_t oversample)
{
    return SetConverterSampleRate(sampleRate, oversample);
}

double LimeSDR_Micro::GetClockFreq(uint8_t clk_id, uint8_t channel)
{
    auto& chip = mLMSChips.at(channel / 2);
    return chip->GetClockFreq(static_cast<LMS7002M::ClockID>(clk_id));
}

OpStatus LimeSDR_Micro::SetClockFreq(uint8_t clk_id, double freq, uint8_t channel)
{
    // CGEN makes MCLK1, which clocks the LA9310: only the M4 firmware may change it, through SetSampleRate()
    if (static_cast<LMS7002M::ClockID>(clk_id) == LMS7002M::ClockID::CLK_CGEN)
        return ReportError(OpStatus::NotSupported, "LimeSDR-Micro CGEN is the system clock, set the sample rate instead");
    auto& chip = mLMSChips.at(channel / 2);
    return chip->SetClockFreq(static_cast<LMS7002M::ClockID>(clk_id), freq);
}

bool LimeSDR_Micro::GetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    if (trx != TRXDir::Rx || !iqstreamer)
        return false;
    try
    {
        return iqstreamer->GetRxDCTracking(ApiToVSPARxChannel(channel)) != 0;
    } catch (const std::out_of_range&)
    {
        return false;
    }
}

OpStatus LimeSDR_Micro::SetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel, bool isAutomatic)
{
    // Automatic: the VSPA firmware tracks the Rx DC offset and removes it, on top of the analog correction
    if (trx != TRXDir::Rx || !iqstreamer)
        return OpStatus::NotSupported;
    try
    {
        uint32_t adcRate = 0;
        GetSampleRate(moduleIndex, trx, channel, &adcRate);
        const uint32_t window = isAutomatic ? LA9310_IQStreamer::GetRxDCTrackingWindow(adcRate) : 0;
        return iqstreamer->SetRxDCTracking(ApiToVSPARxChannel(channel), window);
    } catch (const std::out_of_range&)
    {
        return OpStatus::InvalidValue;
    }
}

complex64f_t LimeSDR_Micro::GetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    return complex64f_t();
}

OpStatus LimeSDR_Micro::SetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& offset)
{
    // Analog DC correction DACs of the LMS7002M (the same correctors CalibrateRx/CalibrateTx tune). offset.real/imag
    // are the DAC codes for I and Q (Rx about +-63, Tx about +-1023, see LMS7002M_DC::GetRange()).
    auto& lms = mLMSChips.at(moduleIndex);
    LMS7002M_DC dc(lms->mC_impl, trx, channel);
    OpStatus status = dc.SetDCOffset(
        complex16_t(static_cast<int16_t>(std::lround(offset.real())), static_cast<int16_t>(std::lround(offset.imag()))));
    if (status != OpStatus::Success)
        return status;
    if (trx == TRXDir::Rx)
        mRxDCCalibrated.at(channel) = false;
    return dc.Enabled(true);
}

/// @brief The VSPA IQ imbalance corrector of an API channel, nullptr for an invalid channel
static std::shared_ptr<IQuadratureErrorCorrector> GetVSPAQEC(LA9310_IQStreamer& iqstreamer, TRXDir trx, uint8_t channel)
{
    try
    {
        if (trx == TRXDir::Tx)
            return iqstreamer.GetTxQEC(ApiToVSPATxChannel(channel));
        return iqstreamer.GetRxQEC(ApiToVSPARxChannel(channel));
    } catch (const std::out_of_range&)
    {
        return nullptr;
    }
}

/// @brief The VSPA IQ imbalance corrector of an API channel, looked up on every call: it stays valid when the IQ
/// streamer is recreated, e.g. after the VSPA firmware is reloaded.
class LimeSDR_Micro_QEC : public IQuadratureErrorCorrector
{
  public:
    using Resolver = std::function<std::shared_ptr<IQuadratureErrorCorrector>()>;
    explicit LimeSDR_Micro_QEC(Resolver resolve)
        : resolve(std::move(resolve))
    {
    }

    /// @return Whether the loaded VSPA firmware has the channel's QEC
    bool IsAvailable()
    {
        auto qec = resolve();
        return qec && qec->IsEnabled() != TriState::Disabled;
    }

    OpStatus Enabled(bool enable) override
    {
        auto qec = resolve();
        return qec ? qec->Enabled(enable) : OpStatus::NotSupported;
    }
    TriState IsEnabled() override
    {
        auto qec = resolve();
        return qec ? qec->IsEnabled() : TriState::Disabled;
    }
    OpStatus SetImbalance(float iq_gain_imb, float phase_imb_deg) override
    {
        auto qec = resolve();
        return qec ? qec->SetImbalance(iq_gain_imb, phase_imb_deg) : OpStatus::NotSupported;
    }
    OpStatus SetPhaseCorrection(float phase_imb_deg) override
    {
        auto qec = resolve();
        return qec ? qec->SetPhaseCorrection(phase_imb_deg) : OpStatus::NotSupported;
    }
    OpStatus SetGainCorrection(float iq_gain_imb) override
    {
        auto qec = resolve();
        return qec ? qec->SetGainCorrection(iq_gain_imb) : OpStatus::NotSupported;
    }
    OpStatus GetImbalance(float& iq_gain_imb, float& phase_imb_deg) override
    {
        auto qec = resolve();
        return qec ? qec->GetImbalance(iq_gain_imb, phase_imb_deg) : OpStatus::NotSupported;
    }
    lime::Range<float> GetGainRange() override
    {
        auto qec = resolve();
        return qec ? qec->GetGainRange() : lime::Range<float>();
    }
    lime::Range<float> GetPhaseRange() override
    {
        auto qec = resolve();
        return qec ? qec->GetPhaseRange() : lime::Range<float>();
    }

  private:
    Resolver resolve;
};

/// @brief The VSPA decimation (Rx) or interpolation (Tx) of an API channel, looked up on every call like
/// LimeSDR_Micro_QEC. Like the LMS7002M oversampler it changes only the host side sample rate, the ADC/DAC rate stays.
/// The VSPA uses it as the channel's pipe streams, so change it only while the channel is not streaming.
class LimeSDR_Micro_Oversampler : public IOversampler
{
  public:
    using Resolver = std::function<std::shared_ptr<IOversampler>()>;
    explicit LimeSDR_Micro_Oversampler(Resolver resolve)
        : resolve(std::move(resolve))
    {
    }

    OpStatus SetOversample(uint32_t ratio) override
    {
        auto ovs = resolve();
        return ovs ? ovs->SetOversample(ratio) : OpStatus::NotSupported;
    }
    uint32_t GetOversample() override
    {
        auto ovs = resolve();
        return ovs ? ovs->GetOversample() : 1;
    }
    uint32_t GetMaxOversample() override
    {
        auto ovs = resolve();
        return ovs ? ovs->GetMaxOversample() : 1;
    }

  private:
    Resolver resolve;
};

/// Group delay of the LMS7002M baseband filters on LimeSDR-Micro. Measured with frontendDelayTest (interpolated
/// correlation peak) over the internal RF loopback, sweeping one filter with the other bypassed: about k / bandwidth, k
/// within +-12% over each filter's range (Rx 4-160 MHz, Tx 5.3-160 MHz).
static constexpr LMS7002M_LPF::GroupDelayModel lpfDelayModel{
    .rxLowBand = 740e-3, // 740 ns * MHz
    .rxHighBand = 570e-3,
    .txLowBand = 900e-3,
    .txHighBand = 230e-3,
};

/// @brief An LMS7002M channel, with the VSPA IQ imbalance corrector, oversampler and NCO instead of the LMS7002M ones, and
/// the LMS7002M filter with the board's group delay model
class LimeSDR_Micro_RFChannel : public IRFChannel
{
  public:
    LimeSDR_Micro_RFChannel(LMS7002M* chip,
        IRFChannel* lms,
        LimeSDR_Micro_QEC::Resolver resolveQEC,
        LimeSDR_Micro_Oversampler::Resolver resolveOversampler,
        LimeSDR_Micro_NCO* nco)
        : lms(lms)
        , lpf(chip, lms->GetDirection(), lms->GetIndex(), lpfDelayModel)
        , qec(std::move(resolveQEC))
        , oversampler(std::move(resolveOversampler))
        , nco(nco)
    {
    }

    TRXDir GetDirection() const override { return lms->GetDirection(); }
    uint8_t GetIndex() const override { return lms->GetIndex(); }
    TriState IsEnabled() override { return lms->IsEnabled(); }
    IRFPath* GetRFPath() override { return lms->GetRFPath(); }
    ILPF* GetLPF() override { return &lpf; }
    INCO* GetNCO() override { return nco && nco->IsAvailable() ? nco : nullptr; }
    uint8_t GetGFIRCount() const override { return lms->GetGFIRCount(); }
    IGFIR* GetGFIR(uint8_t index) override { return lms->GetGFIR(index); }
    uint8_t GetGainStageCount() const override { return lms->GetGainStageCount(); }
    IGainStage* GetGainStage(uint8_t index) override { return lms->GetGainStage(index); }
    ILOMixer* GetLOMixer() override { return lms->GetLOMixer(); }
    IDCCorrector* GetDCCorrector() override { return lms->GetDCCorrector(); }
    IOversampler* GetOversampler() override { return &oversampler; }
    IQuadratureErrorCorrector* GetQuadratureErrorCorrector() override { return qec.IsAvailable() ? &qec : nullptr; }
    IToneGenerator* GetToneGenerator() override { return lms->GetToneGenerator(); }

  private:
    IRFChannel* const lms;
    LMS7002M_LPF lpf;
    LimeSDR_Micro_QEC qec;
    LimeSDR_Micro_Oversampler oversampler;
    LimeSDR_Micro_NCO* const nco;
};

/// @brief The LMS7002M as the board's RF SoC, see LimeSDR_Micro::GetRFSOC()
class LimeSDR_Micro_RFSOC : public IRFSOC
{
  public:
    LimeSDR_Micro_RFSOC(LMS7002M* lms,
        std::function<LimeSDR_Micro_QEC::Resolver(TRXDir, uint8_t)> qecResolver,
        std::function<LimeSDR_Micro_Oversampler::Resolver(TRXDir, uint8_t)> oversamplerResolver,
        std::function<LimeSDR_Micro_NCO*(TRXDir, uint8_t)> getNCO)
        : lms(lms)
    {
        for (TRXDir dir : { TRXDir::Rx, TRXDir::Tx })
        {
            auto& list = channels[dir == TRXDir::Tx ? 1 : 0];
            for (uint8_t ch = 0; ch < lms->GetChannelCount(dir); ++ch)
                list.push_back(std::make_unique<LimeSDR_Micro_RFChannel>(
                    lms, lms->GetChannel(dir, ch), qecResolver(dir, ch), oversamplerResolver(dir, ch), getNCO(dir, ch)));
        }
    }

    uint8_t GetChannelCount(TRXDir dir) const override { return lms->GetChannelCount(dir); }
    IRFChannel* GetChannel(TRXDir dir, uint8_t index) override
    {
        auto& list = channels[dir == TRXDir::Tx ? 1 : 0];
        return index < list.size() ? list[index].get() : nullptr;
    }
    uint8_t GetSensorCount() const override { return lms->GetSensorCount(); }
    ISensor* GetSensor(uint8_t index) override { return lms->GetSensor(index); }
    OpStatus LoadConfig(const std::string& filename, bool tuneDynamicValues) override
    {
        return lms->LoadConfig(filename, tuneDynamicValues);
    }

  private:
    IRFSOC* const lms;
    std::array<std::vector<std::unique_ptr<LimeSDR_Micro_RFChannel>>, 2> channels;
};

IRFSOC* LimeSDR_Micro::GetRFSOC(uint8_t moduleIndex)
{
    if (moduleIndex != 0 || mLMSChips.empty())
        return nullptr;
    if (!mRFSOC)
    {
        LoadVCOCSWModels(); // the RF SoC interface tunes the LOs
        mRFSOC = std::make_unique<LimeSDR_Micro_RFSOC>(
            mLMSChips.at(0).get(),
            [this](TRXDir dir, uint8_t channel) {
                return [this, dir, channel]() -> std::shared_ptr<IQuadratureErrorCorrector> {
                    return iqstreamer ? GetVSPAQEC(*iqstreamer, dir, channel) : nullptr;
                };
            },
            [this](TRXDir dir, uint8_t channel) {
                return [this, dir, channel]() -> std::shared_ptr<IOversampler> {
                    if (!iqstreamer)
                        return nullptr;
                    try
                    {
                        const uint32_t vspaChannel = dir == TRXDir::Tx ? static_cast<uint32_t>(ApiToVSPATxChannel(channel))
                                                                       : static_cast<uint32_t>(ApiToVSPARxChannel(channel));
                        return iqstreamer->GetOversampler(dir, vspaChannel);
                    } catch (const std::out_of_range&)
                    {
                        return nullptr;
                    }
                };
            },
            [this](TRXDir dir, uint8_t channel) { return GetNCO(dir, channel); });
    }
    return mRFSOC.get();
}

complex64f_t LimeSDR_Micro::GetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel)
{
    if (!iqstreamer)
        return complex64f_t();
    auto qec = GetVSPAQEC(*iqstreamer, trx, channel);
    float gain = 0, phase = 0;
    if (!qec || qec->GetImbalance(gain, phase) != OpStatus::Success)
        return complex64f_t();
    return complex64f_t(gain, phase);
}

OpStatus LimeSDR_Micro::SetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& balance)
{
    if (!iqstreamer)
        return OpStatus::NotSupported;
    auto qec = GetVSPAQEC(*iqstreamer, trx, channel);
    if (!qec)
        return OpStatus::InvalidValue;
    return qec->SetImbalance(static_cast<float>(balance.real()), static_cast<float>(balance.imag()));
}

unsigned int LimeSDR_Micro::ReadRegister(uint8_t moduleIndex, unsigned int address, bool useFPGA)
{
    auto& lms = mLMSChips.at(moduleIndex);
    return lms->SPI_read(address);
}

OpStatus LimeSDR_Micro::WriteRegister(uint8_t moduleIndex, unsigned int address, unsigned int value, bool useFPGA)
{
    return mLMSChips.at(moduleIndex)->SPI_write(address, value);
}

OpStatus LimeSDR_Micro::Calibrate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double bandwidth)
{
    const RxAGC_LA9310::Pause pauseAGC(*rxAGC);
    mLMSChips.at(0)->SetActiveChannel(static_cast<LMS7002M::Channel>((channel % 2) + 1));
    const OpStatus status = trx == TRXDir::Rx ? CalibrateRx(channel) : CalibrateTx();
    // The Tx calibration changes the leakage that the Rx DC was calibrated with
    if ((trx == TRXDir::Rx && status == OpStatus::Success) || (trx == TRXDir::Tx && mRxDCCalibrated.at(channel)))
        CalibrateRxDCWithTx(channel);
    return status;
}

OpStatus LimeSDR_Micro::AlignRxChannelsPhase(uint8_t moduleIndex)
{
    const RxAGC_LA9310::Pause pauseAGC(*rxAGC);
    return LMS7002M_SDRDevice::AlignRxChannelsPhase(moduleIndex);
}

OpStatus LimeSDR_Micro::ConfigureGFIR(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, ChannelConfig::Direction::GFIRFilter settings)
{
    return OpStatus::NotImplemented;
}

std::vector<double> LimeSDR_Micro::GetGFIRCoefficients(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID)
{
    return std::vector<double>();
}

OpStatus LimeSDR_Micro::SetGFIRCoefficients(
    uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, std::vector<double> coefficients)
{
    return OpStatus::NotImplemented;
}

OpStatus LimeSDR_Micro::SetGFIR(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, bool enabled)
{
    return OpStatus::NotImplemented;
}

/// @return The stream time: samples since the origin of the current or last stream, the time base of the stream's
/// sample timestamps. 0 before the first stream start.
uint64_t LimeSDR_Micro::GetHardwareTimestamp(uint8_t moduleIndex)
{
    if (moduleIndex != 0 || !iqstreamer)
        return 0;
    return iqstreamer->GetHardwareTimestamp();
}

OpStatus LimeSDR_Micro::SetHardwareTimestamp(uint8_t moduleIndex, const uint64_t now)
{
    return OpStatus::NotImplemented;
}

OpStatus LimeSDR_Micro::SetTestSignal(uint8_t moduleIndex,
    TRXDir direction,
    uint8_t channel,
    ChannelConfig::Direction::TestSignal signalConfiguration,
    int16_t dc_i,
    int16_t dc_q)
{
    return OpStatus::NotImplemented;
}

void LimeSDR_Micro::StreamStatus(uint8_t moduleIndex, StreamStats* rx, StreamStats* tx)
{
}

ChannelConfig::Direction::TestSignal LimeSDR_Micro::GetTestSignal(uint8_t moduleIndex, TRXDir direction, uint8_t channel)
{
    return ChannelConfig::Direction::TestSignal();
}

OpStatus LimeSDR_Micro::SPI(uint32_t chipSelect, const uint32_t* MOSI, uint32_t* MISO, uint32_t count)
{
    // The M4 firmware selects the chip on the LA9310 DSPI: LMS7002M on chip select 0, ADF4002 on chip select 3
    switch (chipSelect)
    {
    case limesdrmicro::SPI_LMS7002M:
        return lmsSPI->Transact(MOSI, MISO, count);
    case limesdrmicro::SPI_ADF4002:
        return mADFComms->Transact(MOSI, MISO, count); // write only
    default:
        return OpStatus::InvalidValue;
    }
}

void LimeSDR_Micro::SetMessageLogCallback(LogCallbackType callback)
{
    mCallback_logMessage = callback;
}

static bool IsHostCustomParameter(int32_t id)
{
    return id == limesdrmicro::cp_soc_temperature_vspa.id || id == limesdrmicro::cp_soc_temperature_dcs.id;
}

OpStatus LimeSDR_Micro::CustomParameterWrite(const std::vector<CustomParameterIO>& parameters)
{
    for (const CustomParameterIO& param : parameters)
        if (IsHostCustomParameter(param.id))
            return ReportError(OpStatus::NotSupported, "Custom parameter %i is read only", param.id);
    return LMS64CProtocol::CustomParameterWrite(*mSerialPort, parameters, 0);
}

OpStatus LimeSDR_Micro::CustomParameterRead(std::vector<CustomParameterIO>& parameters)
{
    // The LA9310 temperatures are read here, the rest by the M4 firmware
    std::vector<CustomParameterIO> m4Parameters;
    for (const CustomParameterIO& param : parameters)
        if (!IsHostCustomParameter(param.id))
            m4Parameters.push_back(param);

    if (!m4Parameters.empty())
    {
        OpStatus status = LMS64CProtocol::CustomParameterRead(*mSerialPort, m4Parameters, 0);
        if (status != OpStatus::Success)
            return status;
    }

    auto m4Result = m4Parameters.begin();
    for (CustomParameterIO& param : parameters)
    {
        if (!IsHostCustomParameter(param.id))
        {
            param = *m4Result++;
            continue;
        }

        const LA9310::TemperatureSite site =
            param.id == limesdrmicro::cp_soc_temperature_vspa.id ? LA9310::TemperatureSite::VSPA : LA9310::TemperatureSite::DCS;
        OpStatus status = la9310->GetTemperature(site, param.value);
        if (status != OpStatus::Success)
            return status;
        param.units = "C"s;
    }
    return OpStatus::Success;
}

OpStatus LimeSDR_Micro::LMSSetPath(TRXDir dir, uint8_t chan, uint8_t pathId)
{
    OpStatus status = OpStatus::Success;
    auto& lms = mLMSChips.at(0);
    LMS7002M::ChannelScope scope(lms.get(), chan);

    constexpr uint8_t i2c_expander_address = 0x20;
    constexpr uint8_t gpiob_addr = 0x13;
    uint8_t value = 0;
    I2CRead(0, i2c_expander_address, gpiob_addr, 1, &value, 1);
    if (dir == TRXDir::Tx)
    {
        status = lms->SetBandTRF(pathId);
        if (status != OpStatus::Success)
            return status;

        if (chan != 0)
            return status;

        int ver = GetDescriptor().hardwareVersion == "0" ? 0 : 1;
        if (ver == 0)
        {
            value &= ~(1 << 1); // clear TX_SW
            if (pathId == 1)
                value |= (1 << 1); // set TX_SW, Band1
            else
                value |= (0 << 1); // set TX_SW, Band2
        }
        else
        {
            auto timer = la9310->phytimer.GetTimerControl(15);
            auto triggerValue = pathId == 1 ? PHYTimerControl::TriggerLogic::ForceOne : PHYTimerControl::TriggerLogic::ForceZero;
            timer.TriggerDirectly(triggerValue);
        }
    }
    else
    {
        lime::LMS7002M::PathRFE path{ pathId };
        // first configure chip path or loopback
        status = lms->SetPathRFE(lime::LMS7002M::PathRFE(path));
        if (status != OpStatus::Success)
            return status;

        if (chan != 0)
            return status;

        value &= ~(0x5); // clear RX_SW2, RX_SW3
        uint8_t rxsw2 = 0;
        uint8_t rxsw3 = 0;
        if (path == LMS7002M::PathRFE::NONE)
        {
            rxsw2 = 1;
            rxsw3 = 1;
        }
        else if (path == LMS7002M::PathRFE::LNAH)
        {
            rxsw2 = 1;
            rxsw3 = 0;
        }
        else if (path == LMS7002M::PathRFE::LNAL)
        {
            rxsw2 = 0;
            rxsw3 = 1;
        }
        else if (path == LMS7002M::PathRFE::LNAW)
        {
            rxsw2 = 0;
            rxsw3 = 0;
        }
        value |= (rxsw2 << 0) | (rxsw3 << 2); // set TX_SW, Band2
    }
    I2CWrite(0, i2c_expander_address, gpiob_addr, 1, &value, 1);
    return status;
}

OpStatus LimeSDR_Micro::UploadMemory(eMemoryDevice device,
    uint8_t moduleIndex,
    const char* data,
    size_t length,
    UploadMemoryCallback callback,
    const UploadMemoryOptions& options)
{
    OpStatus status;

    switch (device)
    {
    case eMemoryDevice::ARM_M4: {
        // Stop the running firmware only when there is something to replace it with
        const std::span<const char> image(data, length);
        M4_BootHeader header;
        status = ParseM4Firmware(image, header);
        if (status != OpStatus::Success)
            return status;
        status = VerifyM4FirmwareMetadata(image, LMS_DEV_LIMESDR_MICRO, options.force);
        if (status != OpStatus::Success)
            return status;

        // Check if firmware is already running
        if (fw->CheckFirmwareAlive())
        {
            lime::debug("LA9310 Firmware is already running, enter reload mode");
            status = fw->EnterFirmwareReloadMode();
            if (status != OpStatus::Success)
                return status;
        }
        else
            lime::info("LA9310 Firmware is not running\n");

        status = la9310->LoadM4Firmware(image);
        if (status != OpStatus::Success)
            return status;

        // Update firmware information after firmware change
        LMS64CProtocol::FirmwareInfo fw{};
        LMS64CProtocol::GetFirmwareInfo(*mSerialPort, fw, 0);
        LMS64CProtocol::FirmwareToDescriptor(fw, mDeviceDescriptor);
        return status;
    }
    case eMemoryDevice::VSPA: {
        auto fwdata = std::span<const char, std::dynamic_extent>(data, length);
        return la9310->LoadVSPAFirmware(fwdata);
    }
    case eMemoryDevice::EEPROM: {
        // The boot ROM reads the boot header at offset 0, an image without a valid one would leave the device unbootable
        const std::span<const char> image(data, length);
        M4_BootHeader header;
        constexpr size_t maxImageSize = LIMESDR_MICRO_EEPROM_BOARD_DATA_ADDRESS; // Don't overwrite the board data
        status = ParseM4BootImage(image, maxImageSize, header);
        if (status != OpStatus::Success)
            return status;
        status = VerifyM4FirmwareMetadata(image, LMS_DEV_LIMESDR_MICRO, options.force);
        if (status != OpStatus::Success)
            return status;

        size_t bytesWritten = 0;
        EEPROM_I2C::ProgressCallback progress;
        if (callback)
            progress = [&callback, &bytesWritten](size_t done, size_t total) {
                bytesWritten = done;
                return callback(done, total, ""s);
            };
        status = mEEPROM.Write(0x0, data, length, progress);
        if (status == OpStatus::Aborted)
        {
            if (bytesWritten == 0)
                lime::info("EEPROM programming aborted, nothing was written");
            else
                lime::warning("EEPROM programming aborted, the stored boot image is incomplete");
        }
        return status;
    }
    default:
        return OpStatus::NotImplemented;
    }
}

OpStatus LimeSDR_Micro::MemoryWrite(std::shared_ptr<DataStorage> storage, Region region, const void* data)
{
    if (storage == nullptr || storage->ownerDevice != this || storage->memoryDeviceType != eMemoryDevice::EEPROM)
    {
        return OpStatus::Error;
    }
    OpStatus status =
        LMS64CProtocol::MemoryWrite(*mSerialPort, LMS64CProtocol::MEMORY_WR_targets::EEPROM, region.address, data, region.size, 0);
    // also after a failure, the region may be partially written
    OnEEPROMWritten(region.address, region.size);
    return status;
}

void LimeSDR_Micro::OnEEPROMWritten(uint32_t address, size_t length)
{
    constexpr uint32_t modelsBegin = LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_ADDRESS;
    constexpr uint32_t modelsEnd = modelsBegin + LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_SIZE;
    if (address >= modelsEnd || address + length <= modelsBegin)
        return;
    // the host loads the models again before the next configuration
    mVCOCSWModelsLoadAttempted = false;
    if (!fw)
        return;
    uint32_t loaded = 0;
    if (fw->ReloadEEPROMData(loaded) == OpStatus::Success)
        lime::debug("LimeSDR Micro M4: VCO CSW models from EEPROM 0x%02X", loaded);
    else
        lime::warning("LimeSDR Micro: M4 firmware did not reload the VCO CSW models, they take effect after its restart");
}

void LimeSDR_Micro::LoadVCOCSWModels()
{
    static_assert(LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_SIZE == LMS7002M_VCO_CSW_MODELS_SIZE);
    // the first attempt only, a failed read is not repeated on every configuration
    if (mVCOCSWModelsLoadAttempted || mLMSChips.empty())
        return;
    mVCOCSWModelsLoadAttempted = true;

    std::array<uint8_t, LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_SIZE> data{};
    const OpStatus status = LMS64CProtocol::MemoryRead(*mSerialPort,
        LMS64CProtocol::MEMORY_WR_targets::EEPROM,
        LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_ADDRESS,
        data.data(),
        data.size(),
        0);
    if (status != OpStatus::Success)
        lime::warning("LimeSDR Micro: failed to read the VCO CSW models from EEPROM, using built-in defaults");

    uint8_t stored = 0;
    lms7002m_load_vco_csw_models(mLMSChips.at(0)->mC_impl, status == OpStatus::Success ? data.data() : nullptr, &stored);
    lime::debug("LimeSDR Micro: VCO CSW models from EEPROM 0x%02X", stored);
}

OpStatus LimeSDR_Micro::SetFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double frequency)
{
    // tune on the M4, it has the same driver and models and saves the SPI round trips of the CSW search
    if (fw && mM4SetFrequencySX && moduleIndex == 0 && frequency > 0)
    {
        sx_frequency_status_payload m4{};
        bool fractionNotSupported = false;
        const OpStatus status = fw->SetFrequencySX(trx == TRXDir::Tx, frequency, &m4, &fractionNotSupported);
        if (status != OpStatus::NotSupported)
        {
            if (m4.core_clock_hz > 0)
                lime::debug("LimeSDR Micro: M4 set %s LO %.3f Hz: VCO %u, CSW %u, TDD %u, tuning %.0f us, total %.0f us, %u SPI "
                            "frames %.0f us, delays %.0f us",
                    trx == TRXDir::Tx ? "Tx" : "Rx",
                    frequency,
                    m4.sel_vco,
                    m4.csw_vco,
                    m4.tdd,
                    m4.tune_cycles * 1e6 / m4.core_clock_hz,
                    m4.total_cycles * 1e6 / m4.core_clock_hz,
                    m4.spi_frames,
                    m4.spi_cycles * 1e6 / m4.core_clock_hz,
                    m4.sleep_cycles * 1e6 / m4.core_clock_hz);
            // same as UpdateRxTxHold(), without reading the frequencies back
            if (status == OpStatus::Success)
            {
                if (iqstreamer)
                    iqstreamer->SetRxDCTrackingTxHold(m4.tdd != 0);
                rxAGC->SetTxHold(m4.tdd != 0);
            }
            return status;
        }
        // older firmware, tune from the host. It can still tune to whole Hz if it only rejected the fraction.
        if (!fractionNotSupported)
            mM4SetFrequencySX = false;
    }
    LoadVCOCSWModels();
    const OpStatus status = LMS7002M_SDRDevice::SetFrequency(moduleIndex, trx, channel, frequency);
    if (status == OpStatus::Success)
        UpdateRxTxHold();
    return status;
}

OpStatus LimeSDR_Micro::MemoryRead(std::shared_ptr<DataStorage> storage, Region region, void* data)
{
    if (storage == nullptr || storage->ownerDevice != this || storage->memoryDeviceType != eMemoryDevice::EEPROM)
    {
        return OpStatus::Error;
    }
    return LMS64CProtocol::MemoryRead(
        *mSerialPort, LMS64CProtocol::MEMORY_WR_targets::EEPROM, region.address, data, region.size, 0);
}

OpStatus LimeSDR_Micro::UploadTxWaveform(const StreamConfig& config, uint8_t moduleIndex, const void** samples, uint32_t count)
{
    return OpStatus::NotImplemented;
}

OpStatus LimeSDR_Micro::GetGPSLock(GPS::Status* status)
{
    if (!gps)
        return OpStatus::NotSupported;

    if (status == nullptr)
        return OpStatus::InvalidValue;

    return gps->GetStatus(*status);
}

OpStatus LimeSDR_Micro::GPIORead(uint8_t* buffer, const size_t bufLength)
{
    return OpStatus::NotImplemented;
}

OpStatus LimeSDR_Micro::GPIOWrite(const uint8_t* buffer, const size_t bufLength)
{
    return OpStatus::NotImplemented;
}

OpStatus LimeSDR_Micro::SetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t path)
{
    return LMSSetPath(trx, channel, path);
}

/// Delay from a sample's DAC transfer to the ADC sample that receives it, without the LMS7002M baseband filters: the
/// LA9310 DAC and ADC pipelines, in converter samples. Measured with frontendDelayTest over the LMS7002M internal RF
/// loopback with both filters bypassed, without oversampling: 32 at 7.68-61.44 MHz converter rates, in both converter
/// clock modes, plus 1-16 ns that grow with the signal frequency. A loopback measures only the sum of the Tx and Rx
/// latency, it is all compensated on Tx: a sample transmitted at timestamp T is received at Rx timestamp T.
static constexpr double converterPipelineDelay = 32;

void LimeSDR_Micro::UpdateTimestampDelays()
{
    if (!iqstreamer || !iqstreamer->IsTimestampDelaySupported())
        return;
    LMS7002M& lms = *mLMSChips.at(0);
    for (const TRXDir dir : { TRXDir::Rx, TRXDir::Tx })
    {
        const uint8_t channelCount = dir == TRXDir::Rx ? 2 : 1; // a single Tx channel
        for (uint8_t ch = 0; ch < channelCount; ++ch)
        {
            const uint32_t vspaChannel = dir == TRXDir::Rx ? static_cast<uint32_t>(ApiToVSPARxChannel(ch)) : 0;
            uint32_t converterRate = 0;
            GetSampleRate(0, dir, ch, &converterRate);
            const auto oversampler = iqstreamer->GetOversampler(dir, vspaChannel);
            const uint32_t oversample = oversampler ? oversampler->GetOversample() : 1;

            const double filters = LA9310_IQStreamer::GetOversamplerDelay(dir, oversample);
            const double lpf = LMS7002M_LPF(&lms, dir, ch, lpfDelayModel).GetGroupDelay() * converterRate;
            const double frontend = dir == TRXDir::Tx ? converterPipelineDelay : 0;
            lime::debug("%s ch%i timestamp delay: %.2f converter samples (oversampling x%u %.2f, LPF %.2f, converters %.0f)",
                ToString(dir).c_str(),
                ch,
                filters + lpf + frontend,
                oversample,
                filters,
                lpf,
                frontend);
            iqstreamer->SetTimestampDelay(dir, vspaChannel, filters + lpf + frontend);
        }
    }
}

bool LimeSDR_Micro::IsTDD()
{
    // The frequencies read back might not be exactly the requested ones, same margin as LMS7002M_SDRDevice::SetFrequency()
    constexpr double tolerance = 20;
    return std::abs(GetFrequency(0, TRXDir::Rx, 0) - GetFrequency(0, TRXDir::Tx, 0)) <= tolerance;
}

void LimeSDR_Micro::UpdateRxTxHold()
{
    const bool isTDD = IsTDD();
    if (iqstreamer)
        iqstreamer->SetRxDCTrackingTxHold(isTDD);
    rxAGC->SetTxHold(isTDD);
}

std::unique_ptr<lime::RFStream> LimeSDR_Micro::StreamCreate(const StreamConfig& config, uint8_t moduleIndex)
{
    if (!la9310->IsVSPAFirmwareLoaded())
    {
        std::vector<char> firmware;
        const std::string vspafirmware_path = lime::locateFirmwareFile(limesdrmicro::vspa_firmware_name_default);
        OpStatus status = limesdrmicro::ReadFileIntoVector(vspafirmware_path, firmware);
        if (status != OpStatus::Success)
        {
            lime::error("VSPA firmware file not found: "s + limesdrmicro::vspa_firmware_name_default);
            return nullptr;
        }
        lime::info("Programming LimeSDR-Micro VSPA " + vspafirmware_path);
        status = fw->LoadVSPAFirmware(firmware);
        if (status != OpStatus::Success)
            return nullptr;
    }

    auto stream = std::make_unique<LA9310_TRX>(iqstreamer, mStreamingPort);
    UpdateTimestampDelays();
    UpdateRxTxHold();
    // the LOs may have been changed through registers since
    stream->SetPrepareStartCallback([this]() {
        UpdateTimestampDelays();
        UpdateRxTxHold();
    });
    StreamConfig config_mod = config;
    if (config.hintSampleRate <= 0)
        config_mod.hintSampleRate = GetSampleRate(0, TRXDir::Rx, 0);

    if (mCallback_logMessage)
        stream->SetMessageLogCallback(mCallback_logMessage);
    OpStatus status = stream->Setup(config_mod);
    if (status != OpStatus::Success)
    {
        printf("stream create failed\n");
        stream.reset();
        return nullptr;
    }

    return stream;
}

OpStatus LimeSDR_Micro::I2CWrite(
    uint32_t bus, uint32_t soc, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t length)
{
    return LMS64CProtocol::I2C_Write(*mSerialPort, soc, offset, offset_len, data, length);
}

OpStatus LimeSDR_Micro::I2CRead(uint32_t bus, uint32_t soc, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t length)
{
    return LMS64CProtocol::I2C_Read(*mSerialPort, soc, offset, offset_len, data, length);
}

OpStatus LimeSDR_Micro::StreamSetup(const StreamConfig& config, uint8_t moduleIndex)
{
    return OpStatus::Error;
}

void LimeSDR_Micro::StreamStart(uint8_t moduleIndex)
{
}
void LimeSDR_Micro::StreamStop(uint8_t moduleIndex)
{
}
void LimeSDR_Micro::StreamDestroy(uint8_t moduleIndex)
{
}

double LimeSDR_Micro::GetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint32_t* rf_samplerate)
{
    // sampling rate is dictated by LMS7002M MCLK1, and LA9310 ADC/DAC clock divider
    auto& rfsoc = mLMSChips.at(0);
    const double MCLK1_frequency = GetMCLK1Frequency(*rfsoc);

    uint8_t adcRate, dacRate;
    fw->GetADCDACRates(&adcRate, &dacRate);
    // a single Tx channel
    const uint32_t vspa_ch = trx == TRXDir::Rx ? ApiToVSPARxChannel(channel) : 0;

    double rate = MCLK1_frequency;
    // ADC, DAC clock dividers by 2
    if (trx == TRXDir::Tx)
        rate /= (1 << dacRate);
    else
        rate /= (1 << ((adcRate >> vspa_ch) & 1));

    if (rf_samplerate)
        *rf_samplerate = std::lround(rate);

    if (iqstreamer)
    {
        auto ovrsample = iqstreamer->GetOversampler(trx, vspa_ch);
        if (ovrsample)
            rate /= ovrsample->GetOversample();
    }

    return rate;
}

ICSR* LimeSDR_Micro::getICSR()
{
    return new LA9310_CSR(mStreamingPort);
}

IToneGenerator* LimeSDR_Micro::GetToneGenerator(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double* clockRate)
{
    if (clockRate)
        *clockRate = 0;
    if (moduleIndex != 0 || trx != TRXDir::Tx || channel != 0 || !iqstreamer)
        return nullptr;

    if (!mTxToneGenerator)
        mTxToneGenerator = iqstreamer->GetTxToneGenerator(0);
    if (!mTxToneGenerator)
        return nullptr;

    // the VSPA scales the tone frequency to the host side sample rate, regardless of the Tx interpolation
    if (clockRate)
        *clockRate = GetSampleRate(moduleIndex, TRXDir::Tx, channel);
    return mTxToneGenerator.get();
}

OpStatus LimeSDR_Micro::RunRxTestConfig(OEMTestReporter& reporter,
    TestData::RFData* results,
    const std::string& name,
    int channelIndex,
    double LOFreq,
    int gain,
    int rxPath,
    double expectCh_dBFS)
{
    SDRConfig config;
    config.channel[0].tx.sampleRate = config.channel[0].rx.sampleRate = 40e6;
    config.channel[0].rx.enabled = true;
    config.channel[0].tx.enabled = false;
    // config.channel[0].tx.testSignal = ChannelConfig::Direction::TestSignal{ true, true }; // Test signal: DC
    // config.channel[0].tx.testSignal.dcValue = complex16_t(0x7000, 0x7000);
    // config.channel[0].tx.gain[eGainTypes::PAD] = 52;
    // config.channel[0].tx.gain[eGainTypes::IAMP] = -18;

    const double tx_offset = 2e6;
    config.channel[0].rx.centerFrequency = LOFreq;
    config.channel[0].tx.centerFrequency = LOFreq + tx_offset;
    config.channel[0].rx.path = rxPath;
    config.channel[0].rx.gain[eGainTypes::GENERIC] = gain;

    // If RX H is chosen, use TX 1; else use TX 2
    // config.channel[0].tx.path = rxPath == 1 ? 1 : 2;

    // same config for both channels
    config.channel[1] = config.channel[0];

    bool configPass = false;
    bool chAPass = false;

    OpStatus status = Configure(config, 0);
    configPass = status == OpStatus::Success;

    RFTestInput args;
    args.rfTestTolerance_dB = 4;
    args.rfTestTolerance_Hz = 50e3;
    args.sampleRate = config.channel[0].rx.sampleRate;
    args.expectedPeakval_dBFS = expectCh_dBFS;
    args.expectedPeakFrequency = tx_offset;
    args.moduleIndex = 0;

    args.testName = name;
    args.channelIndex = channelIndex;

    RFTestOutput output{};
    if (configPass)
        chAPass = RunRFTest(*this, args, &reporter, &output) == OpStatus::Success;

    results[channelIndex].frequency = output.frequency;
    results[channelIndex].amplitude = output.amplitude_dBFS;
    results[channelIndex].passed = chAPass;

    bool pass = configPass && chAPass; // && chBPass;
    return pass ? OpStatus::Success : OpStatus::Error;
}

OpStatus LimeSDR_Micro::RunTxTestConfig(OEMTestReporter& reporter,
    TestData::RFData* results,
    const std::string& name,
    int channelIndex,
    double LOFreq,
    int gain,
    int txPath,
    double expectedPeakval_dBFS)
{
    OEMTestData test(name);

    reporter.OnStepUpdate(test, name);
    SDRConfig config;
    double sampleRate = 40e6;
    config.channel[0].tx.sampleRate = config.channel[0].rx.sampleRate = sampleRate;
    config.channel[0].rx.enabled = true;
    config.channel[0].tx.enabled = true;
    // config.channel[0].tx.testSignal = ChannelConfig::Direction::TestSignal{ true, true }; // Test signal: DC
    // config.channel[0].tx.testSignal.dcValue = complex16_t(0x7000, 0x7000);
    // config.channel[0].tx.gain[eGainTypes::PAD] = 52;
    // config.channel[0].tx.gain[eGainTypes::IAMP] = -18;

    config.channel[0].rx.centerFrequency = LOFreq;
    config.channel[0].tx.centerFrequency = LOFreq;

    config.channel[0].rx.path = 3;
    config.channel[0].rx.gain[eGainTypes::GENERIC] = 30;

    config.channel[0].tx.path = txPath;
    config.channel[0].tx.gain[eGainTypes::GENERIC] = gain;

    // same config for both channels
    config.channel[1] = config.channel[0];

    config.channel[1].tx.enabled = false;

    OpStatus status = Configure(config, 0);

    auto tone_generator = iqstreamer->GetTxToneGenerator(0);
    if (!tone_generator)
        return OpStatus::Error;
    status = tone_generator->Enabled(false);
    if (status != OpStatus::Success)
    {
        printf("Failed to disable tone generator\n");
        return status;
    }

    tone_generator->SetAmplitude(0.9);
    const float tone_freq_weight = 1.0 / 8;
    tone_generator->SetFrequency(tone_freq_weight);
    status = tone_generator->Enabled(true);
    if (status != OpStatus::Success)
    {
        printf("Failed to enable tone generator\n");
        return status;
    }

    char ctemp[512];
    sprintf(
        ctemp, "Measure Tx signal strength. Expected %0.2f dBm @ %.3f MHz", expectedPeakval_dBFS, (LOFreq + sampleRate / 8) / 1e6);
    reporter.WaitForUserAction(test, ctemp);

    results[txPath - 1].frequency = (LOFreq + sampleRate / 8);
    std::string input = reporter.UserInputValue(test);

    double amplitude = std::stod(input);
    results[txPath - 1].amplitude = amplitude;
    results[txPath - 1].passed = results[channelIndex].amplitude > expectedPeakval_dBFS;

    status = tone_generator->Enabled(false);
    if (status != OpStatus::Success)
    {
        printf("Failed to enable tone generator\n");
        return status;
    }

    return status;
}

OpStatus LimeSDR_Micro::RFTest(OEMTestReporter& reporter, TestData& results)
{
    OEMTestData test("RF");
    reporter.OnStart(test);
    //reporter.OnStepUpdate(test, "Note: The test should be run with loop connected between RF ports");
    reporter.OnStepUpdate(test, "->Configure LMS");

    if (Init() != OpStatus::Success)
    {
        test.passed = false;
        reporter.OnFail(test, "Failed to initialize device");
        return OpStatus::Error;
    }
    reporter.OnStepUpdate(test, "->Init Done");
    std::vector<OpStatus> statuses(3);

    int rxgain = 30;
    reporter.OnStepUpdate(test, "Set signal generator to 1202 MHz, -60 dBm output");
    reporter.WaitForUserAction(test, "Connect Signal generator to Rx A");
    statuses.push_back(RunRxTestConfig(reporter, results.lnah, "LNA_H A", 0, 1200e6, rxgain, 1, -32.0));
    statuses.push_back(RunRxTestConfig(reporter, results.lnal, "LNA_L A", 0, 1200e6, rxgain, 2, -38.0));
    statuses.push_back(RunRxTestConfig(reporter, results.lnaw, "LNA_W A", 0, 1200e6, rxgain, 3, -37.0));

    reporter.WaitForUserAction(test, "Connect Signal generator to Rx B");
    statuses.push_back(RunRxTestConfig(reporter, results.lnah, "LNA_H B", 1, 1200e6, rxgain, 1, -35.0));
    statuses.push_back(RunRxTestConfig(reporter, results.lnal, "LNA_L B", 1, 1200e6, rxgain, 2, -39.0));
    statuses.push_back(RunRxTestConfig(reporter, results.lnaw, "LNA_W B", 1, 1200e6, rxgain, 3, -39.0));

    reporter.WaitForUserAction(test, "Set spectrum analyzer to 2100 MHz");
    int txgain = 52;
    statuses.push_back(RunTxTestConfig(reporter, results.band, "TxA Band1", 0, 2100e6, txgain, 1, -18.0));
    statuses.push_back(RunTxTestConfig(reporter, results.band, "TxA Band2", 0, 2100e6, txgain, 2, -18.0));

    for (OpStatus s : statuses)
    {
        if (s != OpStatus::Success)
        {
            reporter.OnFail(test);
            return OpStatus::Error;
        }
    }
    test.passed = true;
    reporter.OnSuccess(test);
    return OpStatus::Success;
}

OpStatus LimeSDR_Micro::OEMTest(OEMTestReporter* reporter)
{
    TestData results;
    OEMTestData test("LimeSDR-Micro OEM Test");

    uint16_t dac_value = 0xFFFF;
    OpStatus status = mEEPROM.Read(0xFFFE, &dac_value, 2);
    if (status != OpStatus::Success)
        return status;

    if (dac_value == 0xFFFF) // has never been set
    {
        uint16_t default_dac = 0xA1B8;
        status = mEEPROM.Write(0xFFFE, &default_dac, 2);
    }
    if (status != OpStatus::Success)
        return status;

    reporter->OnStart(test);
    bool pass = true;
    const bool rfPassed = RFTest(*reporter, results) == OpStatus::Success;
    pass &= rfPassed;

    reporter->ReportColumn("RF", rfPassed ? "PASS" : "FAIL");
    reporter->ReportColumn("LNA_H A", std::to_string(results.lnah[0].amplitude));
    reporter->ReportColumn("LNA_L A", std::to_string(results.lnal[0].amplitude));
    reporter->ReportColumn("LNA_W A", std::to_string(results.lnaw[0].amplitude));
    reporter->ReportColumn("LNA_H B", std::to_string(results.lnah[1].amplitude));
    reporter->ReportColumn("LNA_L B", std::to_string(results.lnal[1].amplitude));
    reporter->ReportColumn("LNA_W B", std::to_string(results.lnaw[1].amplitude));
    reporter->ReportColumn("Tx Band1", std::to_string(results.band[0].amplitude));
    reporter->ReportColumn("Tx Band2", std::to_string(results.band[1].amplitude));

    if (pass)
    {
        reporter->OnSuccess(test);
        return OpStatus::Success;
    }
    else
    {
        reporter->OnFail(test);
        return OpStatus::Error;
    }
}

LimeSDR_Micro::TestData::TestData()
{
    memset(this, 0, sizeof(TestData));
}

OEMDataStorage* LimeSDR_Micro::GetOEMDataStorage()
{
    return &mOEMDataStorage;
}

OpStatus LimeSDR_Micro::ReadDeviceLog(std::string& log)
{
    LA9310_MemoryLog memoryLog(mStreamingPort);
    return memoryLog.Read(log);
}

} //namespace lime

#include "LMS8001.h"
#include "LMS8001_RegistersMap.h"

#include "INI.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <thread>
#include <vector>

#include "limesuiteng/Logger.h"
#include "limesuiteng/Register.h"

#include "comms/SPI/ISPI.h"
#include "comms/SPI/SPI_utilities.h"

using namespace std;
using namespace std::literals::string_literals;

namespace {

/// @brief Calculates the FB-DIV configuration for the targeted VCO frequency
void calc_fbdiv(double fVCO, double fref, bool intMode, bool pdiv2, int* nint, int* nfrac, int* nfix)
{
    *nfix = pdiv2 ? 2 : 1;

    // Integer - N or Fractional - N Mode
    if (intMode)
    {
        *nint = round(fVCO / (*nfix) / fref);
        *nfrac = 0;
    }
    else
    {
        *nint = int(floor(fVCO / (*nfix) / fref));
        *nfrac = int(round(pow(2.0, 20) * (fVCO / (*nfix) / fref - *nint)));
    }
}

const lime::LMS8Parameter* const LO_OUTPUT_ENABLE[] = {
    &lime::PLL_LODIST_EN_OUT0_n, &lime::PLL_LODIST_EN_OUT1_n, &lime::PLL_LODIST_EN_OUT2_n, &lime::PLL_LODIST_EN_OUT3_n
};
// PLL profile multiplexer controls
const lime::LMS8Parameter* const PLL_CFG_SEL[3] = { &lime::PLL_CFG_SEL0, &lime::PLL_CFG_SEL1, &lime::PLL_CFG_SEL2 };
// Selects divide by 1 (no quadrature) when set, divide by 2 when cleared
const lime::LMS8Parameter* const LO_OUTPUT_DIV1[] = {
    &lime::PLL_LODIST_FSP_OUT02_n, &lime::PLL_LODIST_FSP_OUT12_n, &lime::PLL_LODIST_FSP_OUT22_n, &lime::PLL_LODIST_FSP_OUT32_n
};

} // namespace

namespace lime {

extern std::vector<const LMS8Parameter*> LMS8parameterList;

/** @brief Switches the PLL profile multiplexer to the internal selection of the given profile for the lifetime of the object,
    and restores the previous profile selection afterwards. Used by the calibrations.
*/
class LMS8001::PLLProfileOverride
{
  public:
    PLLProfileOverride(LMS8001& chip, uint8_t profile)
        : chip(chip)
    {
        for (int i = 0; i < 3; ++i)
        {
            savedSel[i] = chip.Get_SPI_Reg_bits(*PLL_CFG_SEL[i]);
            chip.Modify_SPI_Reg_bits(*PLL_CFG_SEL[i], PLL_CFG_SEL[i]->defaultValue);
        }
        savedIntSel = chip.Get_SPI_Reg_bits(PLL_CFG_INT_SEL);
        chip.Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, profile);
    }
    ~PLLProfileOverride()
    {
        chip.Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, savedIntSel);
        for (int i = 0; i < 3; ++i)
            chip.Modify_SPI_Reg_bits(*PLL_CFG_SEL[i], savedSel[i]);
    }

  private:
    LMS8001& chip;
    uint16_t savedSel[3];
    uint16_t savedIntSel;
};

LMS8001::LMS8001(std::shared_ptr<ISPI> port)
    : controlPort(port)
    , mRegistersMap(std::make_unique<LMS8001_RegistersMap>())
    , mTempSensT0(TEMPSENS_T0_DEFAULT)
    , mRefClk_MHz(DEFAULT_REF_CLK_MHZ)
{
    //memory intervals for registers tests and calibration algorithms
    MemorySectionAddresses[MS_ChipConfig][0] = 0x0000;
    MemorySectionAddresses[MS_ChipConfig][1] = 0x000F;
    MemorySectionAddresses[MS_BiasLDOConfig][0] = 0x0010;
    MemorySectionAddresses[MS_BiasLDOConfig][1] = 0x001F;
    MemorySectionAddresses[MS_Channel][0] = 0x1000;
    MemorySectionAddresses[MS_Channel][1] = 0x107F;
    MemorySectionAddresses[MS_HLMIX][0] = 0x2000;
    MemorySectionAddresses[MS_HLMIX][1] = 0x203F;
    MemorySectionAddresses[MS_PLLConfig][0] = 0x4000;
    MemorySectionAddresses[MS_PLLConfig][1] = 0x401F;
    MemorySectionAddresses[MS_PLLProfiles][0] = 0x4100;
    MemorySectionAddresses[MS_PLLProfiles][1] = 0x417F;

    mRegistersMap->InitializeDefaultValues(LMS8parameterList);
}

LMS8001::~LMS8001() = default;

const LMS8Parameter* LMS8001::FindParameter(const std::string& name)
{
    for (const LMS8Parameter* param : LMS8parameterList)
        if (name == param->name)
            return param;
    return nullptr;
}

/** @brief Sends reset signal to chip, after reset enables B channel controls
    @return 0-success, other-failure
*/
OpStatus LMS8001::ResetChip()
{
    return OpStatus::NotImplemented;
}

/** @brief Reads configuration file and uploads registers to chip
    @param filename Configuration source file
    @return 0-success, other-failure
*/
OpStatus LMS8001::LoadConfig(const std::string& filename)
{
    ifstream f(filename);
    if (f.good() == false) //file not found
    {
        f.close();
        return OpStatus::FileNotFound;
    }
    f.close();
    uint16_t addr = 0;
    uint16_t value = 0;

    OpStatus status;
    INI parser(filename, true);
    parser.select("file_info");
    string type = "";

    type = parser.get("type", string("undefined"));
    if (type.find("lms8001_minimal_config") == string::npos)
        return ReportError(OpStatus::Error, "File "s + filename + " not recognized"s);

    const int fileVersion = parser.getAs("version"s, 0);

    vector<uint16_t> addrToWrite;
    vector<uint16_t> dataToWrite;

    if (fileVersion == 1)
    {
        parser.select("reference_clock");
        mRefClk_MHz = parser.getAs("ref_clk_mhz", DEFAULT_REF_CLK_MHZ);

        parser.select("temp_sens_coeff");
        mTempSensT0 = parser.getAs("T0", TEMPSENS_T0_DEFAULT);

        auto section = parser.sections.find("lms8001_registers");
        if (section == parser.sections.end())
            return OpStatus::Error;

        for (auto pairs = section->second->begin(); pairs != section->second->end(); pairs++)
        {
            sscanf(pairs->first.c_str(), "%hx", &addr);
            sscanf(pairs->second.c_str(), "%hx", &value);
            addrToWrite.push_back(addr);
            dataToWrite.push_back(value);
        }

        status = SPI_write_batch(&addrToWrite[0], &dataToWrite[0], addrToWrite.size());
        if (status != OpStatus::Success)
            return status;
    }
    return OpStatus::Success;
}

/** @brief Reads all registers from chip and saves to file
    @param filename destination filename
    @return 0-success, other failure
*/
OpStatus LMS8001::SaveConfig(const std::string& filename)
{
    OpStatus status;
    INI parser(filename, true);
    parser.create("file_info");
    parser.set("type", "lms8001_minimal_config");
    parser.set("version", 1);

    char addr[80];
    char value[80];

    vector<uint16_t> addrToRead;
    for (uint8_t i = 0; i < MEMORY_SECTIONS_COUNT; ++i)
        for (uint16_t addr = MemorySectionAddresses[i][0]; addr <= MemorySectionAddresses[i][1]; ++addr)
            addrToRead.push_back(addr);
    vector<uint16_t> dataReceived;
    dataReceived.resize(addrToRead.size(), 0);

    parser.create("lms8001_registers");

    status = SPI_read_batch(&addrToRead[0], &dataReceived[0], addrToRead.size());

    for (uint16_t i = 0; i < addrToRead.size(); ++i)
    {
        snprintf(addr, sizeof(addr), "0x%04X", addrToRead[i]);
        snprintf(value, sizeof(value), "0x%04X", dataReceived[i]);
        parser.set(addr, value);
    }

    parser.create("reference_clock");
    parser.set("ref_clk_mhz", mRefClk_MHz);

    parser.create("temp_sens_coeff");
    parser.set("T0", mTempSensT0);

    parser.save(filename);

    return status;
}

/// @brief Returns the address of a parameter of the given channel and PLL profile
static uint16_t ParameterAddress(const LMS8Parameter& param, uint8_t channel, uint8_t PLLprofile)
{
    uint16_t address = param.address;
    if ((address >= 0x1000) && (address < 0x1020)) //Channel A
        address = address + channel * 0x0020;
    if ((address >= 0x2000) && (address < 0x2010)) //HLMIX A
        address = address + channel * 0x0010;
    if ((address >= 0x4100) && (address < 0x4110)) //PLL Profile 0
        address = address + PLLprofile * 0x0010;
    return address;
}

uint16_t LMS8001::Get_SPI_Reg_bits(const LMS8Parameter& param, bool fromChip, uint8_t channel, uint8_t PLLprofile, OpStatus* status)
{
    return Get_SPI_Reg_bits(ParameterAddress(param, channel, PLLprofile), param.msb, param.lsb, fromChip, status);
}

uint16_t LMS8001::Get_SPI_Reg_bits(uint16_t address, uint8_t msb, uint8_t lsb, bool fromChip, OpStatus* status)
{
    Register reg{ address, msb, lsb };
    return ReadRegister(controlPort.get(), reg, status);
}

OpStatus LMS8001::Modify_SPI_Reg_bits(
    const LMS8Parameter& param, const uint16_t value, bool fromChip, uint8_t channel, uint8_t PLLprofile)
{
    return Modify_SPI_Reg_bits(ParameterAddress(param, channel, PLLprofile), param.msb, param.lsb, value, fromChip);
}

OpStatus LMS8001::Modify_SPI_Reg_bits(
    const uint16_t address, const uint8_t msb, const uint8_t lsb, const uint16_t value, bool fromChip)
{
    Register reg{ address, msb, lsb };
    return ModifyRegister(controlPort.get(), reg, value);
}

/** @brief Sets given module registers to default values
    @return 0-success, other-failure
*/
OpStatus LMS8001::SetDefaults(MemorySection module)
{
    OpStatus status = OpStatus::Success;
    vector<uint16_t> addrs;
    vector<uint16_t> values;
    for (uint32_t address = MemorySectionAddresses[module][0]; address <= MemorySectionAddresses[module][1]; ++address)
    {
        addrs.push_back(address);
        values.push_back(mRegistersMap->GetDefaultValue(address));
    }
    status = SPI_write_batch(&addrs[0], &values[0], addrs.size());
    return status;
}

OpStatus LMS8001::SPI_write(uint16_t address, uint16_t data)
{
    return SPI_write_batch(&address, &data, 1);
}

uint16_t LMS8001::SPI_read(uint16_t address, bool fromChip, OpStatus* status)
{
    uint16_t data = 0;
    OpStatus result = OpStatus::Success;
    if (fromChip)
        result = SPI_read_batch(&address, &data, 1);
    else
        data = mRegistersMap->GetValue(address);
    if (status)
        *status = result;
    return data;
}

OpStatus LMS8001::SPI_write_batch(const uint16_t* spiAddr, const uint16_t* spiData, uint16_t cnt)
{
    std::vector<uint32_t> data;
    for (size_t i = 0; i < cnt; ++i)
    {
        data.push_back((1 << 31) | (static_cast<uint32_t>(spiAddr[i]) << 16) | spiData[i]); //msbit 1=SPI write
        mRegistersMap->SetValue(spiAddr[i], spiData[i]);
    }

    if (data.size() == 0)
        return OpStatus::Success;
    return controlPort->Transact(data.data(), nullptr, data.size());
}

OpStatus LMS8001::SPI_read_batch(const uint16_t* spiAddr, uint16_t* spiData, uint16_t cnt)
{
    if (!controlPort)
        return OpStatus::Error;

    std::vector<uint32_t> dataWr(cnt);
    std::vector<uint32_t> dataRd(cnt);
    for (size_t i = 0; i < cnt; ++i)
    {
        dataWr[i] = spiAddr[i];
    }

    OpStatus status = controlPort->Transact(dataWr.data(), dataRd.data(), cnt);
    if (status != OpStatus::Success)
        return status;
    for (size_t i = 0; i < cnt; ++i)
    {
        spiData[i] = dataRd[i] & 0xffff;
        mRegistersMap->SetValue(spiAddr[i], spiData[i]);
    }
    return OpStatus::Success;
}

OpStatus LMS8001::MeasureTemperatureCode(uint16_t& code)
{
    // The sensor needs its enable, its clock and the reference clock buffer, turn on what is off for the conversion
    const LMS8Parameter* const required[] = { &TEMP_SENS_EN, &TEMP_SENS_CLKEN, &PLL_XBUF_EN };
    bool wasEnabled[3];
    for (int i = 0; i < 3; ++i)
    {
        OpStatus status = OpStatus::Success;
        wasEnabled[i] = Get_SPI_Reg_bits(*required[i], true, 0, 0, &status);
        if (status != OpStatus::Success)
            return status;
        if (!wasEnabled[i])
            Modify_SPI_Reg_bits(*required[i], 1);
    }

    Modify_SPI_Reg_bits(TEMP_START_CONV, 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    for (int i = 0; i < 3; ++i)
        if (!wasEnabled[i])
            Modify_SPI_Reg_bits(*required[i], 0);

    OpStatus status = OpStatus::Success;
    code = Get_SPI_Reg_bits(TEMP_READ, true, 0, 0, &status);
    return status;
}

double LMS8001::TemperatureFromCode(double code) const
{
    return mTempSensT0 + TEMPSENS_T1 * code + TEMPSENS_T2 * code * code;
}

void LMS8001::CalibrateTemperatureSensor(double code, double temperature_C)
{
    mTempSensT0 = temperature_C - TEMPSENS_T1 * code - TEMPSENS_T2 * code * code;
}

uint16_t LMS8001::ReadPLL(const LMS8Parameter& param, uint8_t profile)
{
    return Get_SPI_Reg_bits(param, true, 0, profile);
}

OpStatus LMS8001::WritePLL(const LMS8Parameter& param, uint16_t value, uint8_t profile)
{
    return Modify_SPI_Reg_bits(param, value, true, 0, profile);
}

double LMS8001::FeedbackDivisionRatio(bool pdiv2, uint16_t intmod, uint32_t fracmod)
{
    return (pdiv2 ? 2.0 : 1.0) * (intmod + fracmod / pow(2.0, 20));
}

/// @brief Returns the PLL feedback division ratio of the PLL profile
double LMS8001::getNDIV(uint8_t profile)
{
    const uint32_t fracmod = (ReadPLL(FRACMODH_n, profile) << 16) | ReadPLL(FRACMODL_n, profile);
    return FeedbackDivisionRatio(ReadPLL(PLL_EN_FB_PDIV2_n, profile), ReadPLL(INTMOD_n, profile), fracmod);
}

double LMS8001::GetVCOFrequency(uint8_t profile)
{
    return getNDIV(profile) * mRefClk_MHz * 1e6;
}

double LMS8001::GetPLLFrequency(uint8_t profile)
{
    return GetVCOFrequency(profile) / (1 << ReadPLL(FF_MOD_n, profile));
}

double LMS8001::GetLOOutputFrequency(uint8_t output, uint8_t profile)
{
    if (output >= LO_OUTPUT_COUNT || !ReadPLL(*LO_OUTPUT_ENABLE[output], profile))
        return 0;
    const double frequency = GetPLLFrequency(profile);
    return ReadPLL(*LO_OUTPUT_DIV1[output], profile) ? frequency : frequency / 2;
}

double LMS8001::GetFastLockTime(uint8_t profile)
{
    return ReadPLL(FLOCK_N_n, profile) / (mRefClk_MHz * 1e6);
}

OpStatus LMS8001::SetFeedForwardDivider(uint8_t modulus, uint8_t profile, bool setCoreDivider)
{
    OpStatus status = WritePLL(FF_MOD_n, modulus, profile);
    if (status != OpStatus::Success)
        return status;
    if (setCoreDivider)
    {
        WritePLL(FFCORE_MOD_n, modulus, profile);
        WritePLL(FFDIV_SEL_n, modulus > 0, profile);
    }
    return WritePLL(PLL_EN_FFCORE_n, modulus > 0, profile);
}

OpStatus LMS8001::SetLOOutputDivideBy2(uint8_t output, bool divideBy2, uint8_t profile)
{
    if (output >= LO_OUTPUT_COUNT)
        return ReportError(OpStatus::InvalidValue, "LMS8001: invalid LO output %i", output);
    OpStatus status = WritePLL(*LO_OUTPUT_DIV1[output], !divideBy2, profile);
    if (status != OpStatus::Success)
        return status;

    // The quadrature divider is needed when any output divides by 2
    bool anyDivideBy2 = false;
    for (uint8_t i = 0; i < LO_OUTPUT_COUNT; ++i)
        anyDivideBy2 |= !ReadPLL(*LO_OUTPUT_DIV1[i], profile);
    return WritePLL(PLL_LODIST_EN_DIV2IQ_n, anyDivideBy2, profile);
}

OpStatus LMS8001::ResetPLLProfileSelection()
{
    for (const LMS8Parameter* param : { &PLL_CFG_INT_SEL, &PLL_CFG_SEL0, &PLL_CFG_SEL1, &PLL_CFG_SEL2 })
    {
        OpStatus status = Modify_SPI_Reg_bits(*param, param->defaultValue);
        if (status != OpStatus::Success)
            return status;
    }
    return OpStatus::Success;
}

/// @brief Enables VCO Bias, XBUF and PLL Blocks
void LMS8001::enablePLL(bool pdiv2, bool intMode, bool slfbenXBUF, uint8_t profile)
{
    // Enable VCO Biasing Block
    Modify_SPI_Reg_bits(EN_VCOBIAS, 1);

    // Enable XBUF
    // Sets SLFBEN, when TCXO is AC - coupled to LMS8001 IC REFIN
    Modify_SPI_Reg_bits(PLL_XBUF_EN, 1);
    Modify_SPI_Reg_bits(PLL_XBUF_SLFBEN, slfbenXBUF);

    // Enable blocks of the PLL profile
    for (const LMS8Parameter* param :
        { &PLL_EN_VTUNE_COMP_n, &PLL_EN_LD_n, &PLL_EN_PFD_n, &PLL_EN_CP_n, &PLL_EN_VCO_n, &PLL_EN_FFDIV_n, &PLL_EN_FBDIV_n })
        WritePLL(*param, 1, profile);

    WritePLL(PLL_EN_FB_PDIV2_n, pdiv2, profile);
    WritePLL(PLL_SDM_CLK_EN_n, !intMode, profile);
}

/** @brief Runs the on-chip VCO coarse tuning state machine and applies its result to the PLL profile.
    The PLL profile has to be selected and calibration mode enabled.
*/
OpStatus LMS8001::StartVCOCalibration(uint8_t profile)
{
    WritePLL(FCAL_START, 1, profile);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    // When the calibration has finished with valid results, VCO_SEL_FINAL and FREQ_FINAL hold the VCO core and cap bank
    const bool done = ReadPLL(FCAL_START, profile) == 0;
    const bool vcoSelValid = ReadPLL(VCO_SEL_FINAL_VAL, profile) == 1;
    const bool freqValid = ReadPLL(FREQ_FINAL_VAL, profile) == 1;
    if (!(done && vcoSelValid && freqValid))
        return ReportError(OpStatus::Error, "LMS8001: requested frequency could not be tuned.");

    WritePLL(VCO_SEL_n, ReadPLL(VCO_SEL_FINAL, profile), profile);
    WritePLL(VCO_FREQ_n, ReadPLL(FREQ_FINAL, profile), profile);
    return OpStatus::Success;
}

OpStatus LMS8001::TuneVCO(double fVCO, uint8_t profile)
{
    // Hold the PLL in reset
    OpStatus status = WritePLL(PLL_RSTN, 0, profile);
    if (status != OpStatus::Success)
        return status;

    PLLProfileOverride profileSelection(*this, profile);

    const bool intMode = ReadPLL(INTMOD_EN_n, profile);
    const bool pdiv2 = ReadPLL(PLL_EN_FB_PDIV2_n, profile);
    int nint, nfrac, nfix;
    calc_fbdiv(round(fVCO), mRefClk_MHz * 1e6, intMode, pdiv2, &nint, &nfrac, &nfix);
    WritePLL(INTMOD_n, nint, profile);
    WritePLL(FRACMODL_n, nfrac & 0xFFFF, profile);
    WritePLL(FRACMODH_n, nfrac >> 16, profile);

    Modify_SPI_Reg_bits(EN_VCOBIAS, 1);
    Modify_SPI_Reg_bits(PLL_XBUF_EN, 1);
    for (const LMS8Parameter* param :
        { &PLL_EN_VTUNE_COMP_n, &PLL_EN_LD_n, &PLL_EN_PFD_n, &PLL_EN_CP_n, &PLL_EN_VCO_n, &PLL_EN_FFDIV_n, &PLL_EN_FBDIV_n })
        WritePLL(*param, 1, profile);
    // The feed-forward divider core is needed when it divides
    WritePLL(PLL_EN_FFCORE_n, ReadPLL(FF_MOD_n, profile) > 0, profile);
    WritePLL(PLL_SDM_CLK_EN_n, !intMode, profile);

    WritePLL(PLL_CALIBRATION_EN, 1, profile);
    WritePLL(PLL_RSTN, 1, profile);
    status = StartVCOCalibration(profile);
    WritePLL(PLL_CALIBRATION_EN, 0, profile);

    WritePLL(PLL_LODIST_EN_BIAS_n, 1, profile);
    return status;
}

/// @brief Performs VCO Coarse Frequency Tuning Using On-Chip LMS8001 IC Calibration State-Machine
OpStatus LMS8001::vco_auto_ctune(uint8_t profile,
    double fVCO,
    double fref,
    bool slfbenXBUF,
    bool intMode,
    bool pdiv2,
    int vtune_vct,
    int vco_sel_force,
    int vco_sel_init,
    int freq_init_pos,
    int freq_init,
    int freq_settling_N,
    int vtune_wait_N,
    int vco_sel_freq_max,
    int vco_sel_freq_min)
{
    PLLProfileOverride profileSelection(*this, profile);

    // Determine the FB - DIV configuration for targeted VCO frequency and F_REF reference frequency
    int nint, nfrac, nfix;
    calc_fbdiv(fVCO, fref, intMode, pdiv2, &nint, &nfrac, &nfix);

    enablePLL(pdiv2, intMode, slfbenXBUF, profile);

    // Set the VCO tuning voltage value during coarse - tuning
    WritePLL(VTUNE_VCT_n, vtune_vct, profile);

    // Define SDM & FB - DIV Modulus. When integer mode is possible, it is only reported.
    if (nfrac == 0)
        lime::info("LMS8001: requested LO frequency can be generated in integer mode.");

    WritePLL(INTMOD_EN_n, intMode, profile);
    WritePLL(INTMOD_n, nint, profile);
    WritePLL(FRACMODL_n, nfrac & 0xFFFF, profile);
    WritePLL(FRACMODH_n, nfrac >> 16, profile);

    // Reset PLL, Enable Calibration Mode
    WritePLL(PLL_RSTN, 0, profile);
    WritePLL(PLL_RSTN, 1, profile);
    WritePLL(PLL_CALIBRATION_EN, 1, profile);
    WritePLL(CTUNE_RES, 3, profile);

    // Write VCO AUTO - CAL Registers
    WritePLL(VCO_SEL_FORCE, vco_sel_force, profile);
    WritePLL(VCO_SEL_INIT, vco_sel_init, profile);
    WritePLL(FREQ_INIT_POS, freq_init_pos, profile);
    WritePLL(FREQ_INIT, freq_init, profile);
    WritePLL(FREQ_SETTLING_N, freq_settling_N, profile);
    WritePLL(VTUNE_WAIT_N, vtune_wait_N, profile);
    WritePLL(VCO_SEL_FREQ_MAX, vco_sel_freq_max, profile);
    WritePLL(VCO_SEL_FREQ_MIN, vco_sel_freq_min, profile);

    OpStatus result = StartVCOCalibration(profile);

    WritePLL(PLL_CALIBRATION_EN, 0, profile);
    lime::debug("LMS8001: VCO calibration finished.");
    return result;
}

/// @brief Configures the PLL-LODIST subsystems of LMS8001 IC to generate the desired LO frequency
OpStatus LMS8001::setLOFREQ(double fLO, double fref, bool slfbenXBUF, bool genIQ, bool intMode, uint8_t profile)
{
    int DIV2IQ = 0;
    if (genIQ)
    {
        if (!((fLO >= 260.0e6) && (fLO <= 4.55e9)))
            return ReportError(OpStatus::Error,
                "LO frequency should be between 260 MHz and 4.55 GHz, when Generate IQ is selected. Failed to set LO frequency.");
        DIV2IQ = 1;
    }
    else
    {
        if (!((fLO >= 260.0e6) && (fLO <= 9.11e9)))
            return ReportError(OpStatus::Error, "LO frequency should be between 260 MHz and 9.11 GHz. Failed to set LO frequency.");
        if ((fLO >= 260.0e6) && (fLO <= 520e6))
            return ReportError(OpStatus::Error,
                "LO frequency values between 260 MHz and 520 MHz can only be generated when IQ=True. Failed to set Lo Freq.");
    }

    int FFMOD = 0;
    double fVCO = fLO * pow(2, DIV2IQ) * pow(2, FFMOD);
    while (!((fVCO >= 4.1e9) && (fVCO <= 9.11e9)))
    {
        FFMOD++;
        fVCO = fLO * pow(2.0, DIV2IQ) * pow(2.0, FFMOD);
    }

    SetFeedForwardDivider(FFMOD, profile);
    OpStatus status = vco_auto_ctune(profile, fVCO, fref, slfbenXBUF, intMode);
    if (status != OpStatus::Success)
        return ReportError(status, "Setting LO Frequency failed.");
    return status;
}

/***************************************************************************************************************************************
This method should be used when coarse tuning algorithm converges to the subband at which PLL locks with VTUNE_HIGH = 1 or VTUNE_LOW = 1
If it's possible, this method tweaks different VCO setings in order to get PLL locked at desired frequency with VTUNE_HIGH=VTUNE_LOW=0
****************************************************************************************************************************************/
OpStatus LMS8001::centerVTUNE2(double fref, bool slfbenXBUF, uint8_t profile)
{
    PLLProfileOverride profileSelection(*this, profile);

    // Reset PLL
    WritePLL(PLL_RSTN, 0, profile);
    WritePLL(PLL_RSTN, 1, profile);

    auto isVTUNECentered = [&]() { return ReadPLL(VTUNE_HIGH, profile) == 0 && ReadPLL(VTUNE_LOW, profile) == 0; };
    if (isVTUNECentered())
    {
        lime::info("LMS8001: centering of VTUNE not needed.");
        return OpStatus::Success;
    }

    // Initial values, to be restored
    const int freq_init = ReadPLL(VCO_FREQ_n, profile);
    const int vdiv_swvdd_init = ReadPLL(VDIV_SWVDD_n, profile);
    const int sel_init = ReadPLL(VCO_SEL_n, profile);
    const int amp_init = ReadPLL(VCO_AMP_n, profile);
    const int aac_en_init = ReadPLL(VCO_AAC_EN_n, profile);
    const bool intMode = ReadPLL(INTMOD_EN_n, profile);
    const bool pdiv2 = ReadPLL(PLL_EN_FB_PDIV2_n, profile);
    const int vco_sel_force_init = ReadPLL(VCO_SEL_FORCE, profile);
    const int vco_sel_init = ReadPLL(VCO_SEL_INIT, profile);
    const int vco_freq_init_pos = ReadPLL(FREQ_INIT_POS, profile);
    const int vco_freq_init = ReadPLL(FREQ_INIT, profile);

    const double fTarget = getNDIV(profile) * fref;

    // Retunes the VCO, starting the search from the current VCO core and cap bank
    auto retune = [&]() {
        const int vtune_vct = 1;
        const int vco_sel_force = 1;
        const int freq_init_pos = 4;
        vco_auto_ctune(
            profile, fTarget, fref, slfbenXBUF, intMode, pdiv2, vtune_vct, vco_sel_force, sel_init, freq_init_pos, freq_init);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (!isVTUNECentered())
            return false;
        // Set back PLL_CAL_AUTO1 to starting values
        WritePLL(VCO_SEL_FORCE, vco_sel_force_init, profile);
        WritePLL(VCO_SEL_INIT, vco_sel_init, profile);
        WritePLL(FREQ_INIT_POS, vco_freq_init_pos, profile);
        WritePLL(FREQ_INIT, vco_freq_init, profile);
        return true;
    };

    for (int vdiv_swvdd : { 3, 2, 1, 0 })
    {
        if (vdiv_swvdd == vdiv_swvdd_init)
            continue;
        WritePLL(VDIV_SWVDD_n, vdiv_swvdd, profile);
        if (retune())
        {
            lime::info("LMS8001: VTUNE voltage centered by changing VDIV_SWVDD, new value VDIV_SWVDD<1:0> = %d", vdiv_swvdd);
            return OpStatus::Success;
        }
    }
    // Set back VDIV_SWVDD<1:0> and FREQ<7:0> to inital values
    WritePLL(VDIV_SWVDD_n, vdiv_swvdd_init, profile);
    WritePLL(VCO_FREQ_n, freq_init, profile);

    for (int amp : { 3, 2, 1, 0 })
    {
        if (amp == amp_init)
            continue;
        WritePLL(VCO_AMP_n, amp, profile);
        WritePLL(VCO_AAC_EN_n, 1, profile);
        if (retune())
        {
            lime::info("LMS8001: VTUNE voltage centered by changing VCO_AMP, new value VCO_AMP = %d", amp);
            return OpStatus::Success;
        }
    }
    // Set back VCO_AMP, VCO_AAC_EN, and FREQ<7:0> to inital values
    WritePLL(VCO_AMP_n, amp_init, profile);
    WritePLL(VCO_AAC_EN_n, aac_en_init, profile);
    WritePLL(VCO_FREQ_n, freq_init, profile);

    lime::error("LMS8001: centering VTUNE using VDIV_SWVDD and VCO_AMP failed. Returning to original settings.");
    return OpStatus::Error;
}

/// @brief Sets LPF Element Values
void LMS8001::setLPF(int C1, int C2, int R2, int C3, int R3, uint8_t profile)
{
    WritePLL(R3_n, R3, profile);
    WritePLL(R2_n, R2, profile);
    WritePLL(C2_n, C2, profile);
    WritePLL(C1_n, C1, profile);
    WritePLL(C3_n, C3, profile);
}

/// @brief Sets CP Parameters
void LMS8001::setCP(int PULSE, int OFS, int ICT_CP, uint8_t profile)
{
    WritePLL(PULSE_n, PULSE, profile);
    WritePLL(OFS_n, OFS, profile);
    WritePLL(ICT_CP_n, ICT_CP, profile);
    WritePLL(PLL_EN_CPOFS_n, OFS >= 1, profile);
}

/*****************************************************************************************************************************************************
This method finds optimal PLL configuration, CP pulse current and LPF element values.
Optimization finds maximal CP current which can results with targeted PLL Loop BW using Loop - Filter elements which can be implemented in LMS8001 IC.
Result should be PLL configuration with best phase noise performance for targeted loop bandwidth.
******************************************************************************************************************************************************/
OpStatus LMS8001::optim_PLL_LoopBW(double PM_deg, double fc, bool fitKVCO, uint8_t profile)
{
    // Calculate Phase Margin in radians
    // Calculate angle frequency for fc
    const double PM_rad = PM_deg * std::numbers::pi / 180.0;
    const double wc = 2.0 * std::numbers::pi * fc;

    // Get initial CP current settings
    const int PULSE_INIT = ReadPLL(PULSE_n, profile);
    const int OFS_INIT = ReadPLL(OFS_n, profile);
    const int ICT_CP_INIT = ReadPLL(ICT_CP_n, profile);

    const int vco_sel = ReadPLL(VCO_SEL_n, profile);
    const int CBANK = ReadPLL(VCO_FREQ_n, profile);

    double KVCO_avg;
    if (vco_sel < 1 || vco_sel > 3)
        return ReportError(OpStatus::Error, "LMS8001: Ext. LO selected in PLL_PROFILE.");
    if (!fitKVCO)
    {
        const double KVCO_avg_of_core[] = { 44.404e6, 33.924e6, 41.455e6 };
        KVCO_avg = KVCO_avg_of_core[vco_sel - 1];
    }
    else
    {
        // Use Fitted Values for KVCO in Calculations
        if (vco_sel == 1)
            KVCO_avg = 24.71e6 * (2.09e-10 * pow(CBANK, 4) + 2.77e-09 * pow(CBANK, 3) + 1.13e-05 * pow(CBANK, 2) +
                                     3.73e-03 * CBANK + 1.01e+00);
        else if (vco_sel == 2)
            KVCO_avg = 21.05e6 * (-9.88e-11 * pow(CBANK, 4) + 1.46e-07 * pow(CBANK, 3) + (-2.14e-05) * pow(CBANK, 2) +
                                     5.08e-03 * CBANK + 9.99e-01);
        else
            KVCO_avg = 32.00e6 * (-1.04e-10 * pow(CBANK, 4) + 8.72e-08 * pow(CBANK, 3) + (-4.68e-06) * pow(CBANK, 2) +
                                     3.68e-03 * CBANK + 1.00e+00);
    }

    // Read Feedback-Divider Modulus
    const double N = getNDIV(profile);
    const double Kvco = 2 * std::numbers::pi * KVCO_avg;

    constexpr double LMS8001_C1_STEP = 1.2e-12;
    constexpr double LMS8001_C2_STEP = 10.0e-12;
    constexpr double LMS8001_C3_STEP = 1.2e-12;
    constexpr double LMS8001_C2_FIX = 150.0e-12;
    constexpr double LMS8001_C3_FIX = 5.0e-12;
    constexpr double LMS8001_R2_0 = 24.6e3;
    constexpr double LMS8001_R3_0 = 14.9e3;

    // Pulse control word of CP inside LMS8001 is swept from 63 to 4.
    // First value that gives implementable PLL configuration is used.
    for (int cp_pulse = 63; cp_pulse >= 4; --cp_pulse)
    {
        const double Icp = ICT_CP_INIT * 25.0e-6 / 16.0 * cp_pulse;
        const double Kphase = Icp / (2 * std::numbers::pi);

        const double gamma = 1.045;
        const double T31 = 0.1;

        // Approx. formula, Dean Banerjee
        const double T1 = (1.0 / cos(PM_rad) - tan(PM_rad)) / (wc * (1 + T31));
        const double T3 = T1 * T31;
        const double T2 = gamma / ((pow(wc, 2)) * (T1 + T3));

        const double A0 =
            (Kphase * Kvco) / ((pow(wc, 2)) * N) *
            sqrt((1 + (pow(wc, 2)) * (pow(T2, 2))) / ((1 + (pow(wc, 2)) * (pow(T1, 2))) * (1 + (pow(wc, 2)) * (pow(T3, 2)))));
        const double A2 = A0 * T1 * T3;
        const double A1 = A0 * (T1 + T3);

        const double C1 = A2 / (pow(T2, 2)) * (1 + sqrt(1 + T2 / A2 * (T2 * A0 - A1)));
        const double C3 = (-(pow(T2, 2)) * (pow(C1, 2)) + T2 * A1 * C1 - A2 * A0) / ((pow(T2, 2)) * C1 - A2);
        const double C2 = A0 - C1 - C3;
        const double R2 = T2 / C2;
        const double R3 = A2 / (C1 * C3 * T2);

        const bool C1_cond = (LMS8001_C1_STEP <= C1) && (C1 <= 15.0 * LMS8001_C1_STEP);
        const bool C2_cond = (LMS8001_C2_FIX <= C2) && (C2 <= LMS8001_C2_FIX + 15.0 * LMS8001_C2_STEP);
        const bool C3_cond = (LMS8001_C3_FIX + LMS8001_C3_STEP <= C3) && (C3 <= LMS8001_C3_FIX + 15.0 * LMS8001_C3_STEP);
        const bool R2_cond = (LMS8001_R2_0 / 15.0 <= R2) && (R2 <= LMS8001_R2_0);
        const bool R3_cond = (LMS8001_R3_0 / 15.0 <= R3) && (R3 <= LMS8001_R3_0);

        if (C1_cond && C2_cond && C3_cond && R2_cond && R3_cond)
        {
            const int C1_CODE = std::clamp(int(round(C1 / LMS8001_C1_STEP)), 0, 15);
            const int C2_CODE = std::clamp(int(round((C2 - LMS8001_C2_FIX) / LMS8001_C2_STEP)), 0, 15);
            const int C3_CODE = std::clamp(int(round((C3 - LMS8001_C3_FIX) / LMS8001_C3_STEP)), 0, 15);
            const int R2_CODE = std::clamp(int(round(LMS8001_R2_0 / R2)), 1, 15);
            const int R3_CODE = std::clamp(int(round(LMS8001_R3_0 / R3)), 1, 15);

            setCP(cp_pulse, OFS_INIT, ICT_CP_INIT, profile);
            setLPF(C1_CODE, C2_CODE, R2_CODE, C3_CODE, R3_CODE, profile);
            return OpStatus::Success;
        }
    }

    // Set back to initial settings of CP
    setCP(PULSE_INIT, OFS_INIT, ICT_CP_INIT, profile);
    return ReportError(OpStatus::Error, "PLL LoopBW Optimization failed. Some of the LPF components out of implementable range.");
}

/// @brief Sets Lock-Detector's Comparator Threshold
void LMS8001::setLD(int LD_VCT, uint8_t profile)
{
    WritePLL(PLL_EN_LD_n, 1, profile);
    WritePLL(LD_VCT_n, LD_VCT, profile);
}

/**************************************************************************************************************************************************************************
This method checks if PLL works in fractional-N Mode. If this condition is true, it sets the offset CP current to optimize phase noise performance in FracN operation mode.
When CP offset current is used, it is recommended to set ICP_OFS ~3 % of ICP_PULSE
***************************************************************************************************************************************************************************/
OpStatus LMS8001::optimCPandLD(uint8_t profile)
{
    const bool intMode = ReadPLL(INTMOD_EN_n, profile);
    const int PULSE = ReadPLL(PULSE_n, profile);
    const int ICT_CP = ReadPLL(ICT_CP_n, profile);

    int OFS;
    int LD_VCT;
    if (intMode)
    {
        // Offset Current and Lock Detector Threshold for IntN - Operating Mode
        LD_VCT = 2;
        OFS = 0;
    }
    else
    {
        // Offset Current and Lock Detector Threshold for FracN - Operating Mode
        LD_VCT = 0;
        const double Icp = (25.0 * ICT_CP / 16.0) * PULSE;
        // Calculate Target Value for Offset Current, as 3 % of Pulse current value
        const double Icp_OFS = 0.03 * Icp;
        const double Icp_OFS_step = (25.0 * ICT_CP / 16.0) * 0.25;
        OFS = max(1, int(Icp_OFS / Icp_OFS_step));
    }

    setCP(PULSE, OFS, ICT_CP, profile);
    setLD(LD_VCT, profile);

    lime::info("LMS8001: optimization of CP-OFS and LD-VCT Settings: OFS=%d, LD_VCT=%d", OFS, LD_VCT);
    return OpStatus::Success;
}

/// @brief Automatically calculates Fast-Lock Mode parameters from BWEF argument. BWEF-BandWidth Extension Factor
OpStatus LMS8001::setFLOCK(double bwef, int flock_N, uint8_t profile)
{
    const int R3 = ReadPLL(R3_n, profile);
    const int R2 = ReadPLL(R2_n, profile);
    const int PULSE = ReadPLL(PULSE_n, profile);

    WritePLL(FLOCK_R3_n, min(int(R3 * bwef), 15), profile);
    WritePLL(FLOCK_R2_n, min(int(R2 * bwef), 15), profile);
    WritePLL(FLOCK_C1_n, ReadPLL(C1_n, profile), profile);
    WritePLL(FLOCK_C2_n, ReadPLL(C2_n, profile), profile);
    WritePLL(FLOCK_C3_n, ReadPLL(C3_n, profile), profile);
    WritePLL(FLOCK_PULSE_n, min(int(PULSE * pow(bwef, 2)), 63), profile);
    WritePLL(FLOCK_OFS_n, ReadPLL(OFS_n, profile), profile);

    WritePLL(FLOCK_VCO_SPDUP_n, 0, profile);
    WritePLL(FLOCK_N_n, min(flock_N, 1023), profile);
    return OpStatus::Success;
}

/***************************************************************************************************************
This method does complete configuration of LMS8001 IC PLL in 5 steps:
1. Runs VCO Coarse Frequency Tuning and Sets FF - DIV Ratios needed for generation of F_LO frequency
2. Centers VCO VTUNE voltage if needed
3. Optimizes PLL configuration for targeted LoopBW and Phase Margin(PM)
4. Optimize CP offset current and Lock - Detector threshold settings depending on chosen PLL operating mode
5. Sets Fast - Lock Settings
Steps 2 and 3 failing do not stop the configuration, the result is then an error.
****************************************************************************************************************/
OpStatus LMS8001::configPLL(double fLO,
    double fref,
    bool slfbenXBUF,
    bool genIQ,
    bool intMode,
    double loopBW,
    double pm,
    bool fitKVCO,
    double bwef,
    int flock_N,
    uint8_t profile)
{
    OpStatus result = OpStatus::Success;

    // Calculate Loop - Crossover frequency
    const double fc = loopBW / 1.65;

    // Set optimal VCO settings
    WritePLL(VDIV_SWVDD_n, 2, profile);
    WritePLL(VCO_AMP_n, 3, profile);
    WritePLL(VCO_AAC_EN_n, 1, profile);

    // Step 1 - Tune PLL to generate F_LO frequency at LODIST outputs that should be manualy enabled outside this method
    OpStatus status = setLOFREQ(fLO, fref, slfbenXBUF, genIQ, intMode, profile);
    if (status != OpStatus::Success)
        return ReportError(status, "PLL Tuning to F_LO=%.2f GHz failed.", fLO / 1.0e9);

    // Step 2 - Center VCO Tuning Voltage if needed
    status = centerVTUNE2(fref, slfbenXBUF, profile);
    if (status != OpStatus::Success)
        result = ReportError(status, "Centering VTUNE at F_LO=%.2f GHz failed.", fLO / 1.0e9);

    // Step 3 - Optimize PLL settings for targeted LoopBW
    status = optim_PLL_LoopBW(pm, fc, fitKVCO, profile);
    if (status != OpStatus::Success)
        result = ReportError(status,
            "Optimization of PLL at F_LO=%.2f GHz, LoopBW=%.2f kHz and PM=%.2f deg failed.",
            fLO / 1.0e9,
            loopBW / 1.0e3,
            pm);

    // Step 4 - Optimize CP offset current Lock Detector Threshold depending on operating mode chosen(IntN or FracN)
    status = optimCPandLD(profile);
    if (status != OpStatus::Success)
        return status;

    // Step 5 - Configure Fast - Lock Mode Registers
    status = setFLOCK(bwef, flock_N, profile);
    if (status != OpStatus::Success)
        return status;
    return result;
}

OpStatus LMS8001::SmartTune(double fLO, double loopBW, double pm, double bwef, bool genIQ, uint8_t profile)
{
    if (fLO <= 0 || loopBW <= 0 || pm <= 0 || bwef <= 0)
        return ReportError(OpStatus::InvalidValue, "LMS8001: LO frequency, loop bandwidth, phase margin and BWEF must be > 0");

    const double fref = mRefClk_MHz * 1e6;
    // Keep the clock buffer self bias, it depends on how the reference clock is coupled to the chip
    const bool slfbenXBUF = Get_SPI_Reg_bits(PLL_XBUF_SLFBEN);
    const bool intMode = ReadPLL(INTMOD_EN_n, profile);
    const int flock_N = ReadPLL(FLOCK_N_n, profile);
    const bool fitKVCO = true;

    OpStatus status = configPLL(round(fLO), fref, slfbenXBUF, genIQ, intMode, loopBW, pm, fitKVCO, bwef, flock_N, profile);

    // Setup (enable or disable) quadrature generation
    for (const LMS8Parameter* div1 : LO_OUTPUT_DIV1)
        WritePLL(*div1, !genIQ, profile);
    WritePLL(PLL_LODIST_EN_DIV2IQ_n, genIQ, profile);

    // Enable LO distribution
    if (status == OpStatus::Success)
        WritePLL(PLL_LODIST_EN_BIAS_n, 1, profile);
    return status;
}

} // namespace lime

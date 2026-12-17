#include "LMS8001.h"
#include "LMS8001_RegistersMap.h"

#include "INI.h"

#include <chrono>
#include <thread>
#include <vector>
#include <math.h>

#include "limesuiteng/Logger.h"
#include "limesuiteng/Register.h"

#include "comms/SPI/ISPI.h"
#include "comms/SPI/SPI_utilities.h"

// #define REF_CLK_MHZ 30.72
#define REF_CLK_MHZ 40.00

using namespace std;
using std::pow;

/************************************************************************
Calculates Configuration Parameters for FB-DIV for targeted VCO Frequency
*************************************************************************/
static void calc_fbdiv(double fVCO, int fref, bool intMode, bool pdiv2, int* nint, int* nfrac, int* nfix)
{
    if (pdiv2)
        *nfix = 2;
    else
        *nfix = 1;

    // Integer - N or Fractional - N Mode
    if (intMode)
    {
        *nint = round(fVCO / (*nfix) / fref);
        *nfrac = 0;
    }
    else
    {
        *nint = int(floor(fVCO / (*nfix) / fref));
        //      *nfrac = int(pow(2.0, 20) * (fVCO / (*nfix) / fref - *nint));
        *nfrac = int(round(pow(2.0, 20) * (fVCO / (*nfix) / fref - *nint)));
    }
}

namespace lime {

extern std::vector<const LMS8Parameter*> LMS8parameterList;

LMS8001::LMS8001(std::shared_ptr<ISPI> port)
    : controlPort(port)
    , mRegistersMap(new LMS8001_RegistersMap())
{
    mRefClk_MHz = REF_CLK_MHZ;
    tempSens_T0 = TEMPSENS_T0;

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

LMS8001::~LMS8001()
{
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
    stringstream ss;
    if (type.find("lms8001_minimal_config") == string::npos)
    {
        ss << "File " << filename << " not recognized" << endl;
        return OpStatus::Error;
    }

    const int fileVersion = parser.getAs("version"s, 0);

    vector<uint16_t> addrToWrite;
    vector<uint16_t> dataToWrite;

    if (fileVersion == 1)
    {
        parser.select("reference_clock");
        mRefClk_MHz = parser.getAs("ref_clk_mhz", REF_CLK_MHZ);

        parser.select("temp_sens_coeff");
        tempSens_T0 = parser.getAs("T0", TEMPSENS_T0);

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

    //msavic I commented this out so I can write the data from the GUI instead from the Board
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
    parser.set("T0", tempSens_T0);

    parser.save(filename);

    return status;
}

uint16_t LMS8001::Get_SPI_Reg_bits(const LMS8Parameter& param, bool fromChip, uint8_t channel, uint8_t PLLprofile, OpStatus* status)
{
    //msavic ABCD
    uint16_t address = param.address;
    if ((address >= 0x1000) && (address < 0x1020)) //Channel A
        address = address + channel * 0x0020;
    if ((address >= 0x2000) && (address < 0x2010)) //HLMIX A
        address = address + channel * 0x0010;
    if ((address >= 0x4100) && (address < 0x4110)) //PLL Profile 0
        address = address + PLLprofile * 0x0010;

    return Get_SPI_Reg_bits(address, param.msb, param.lsb, fromChip, status);
}

uint16_t LMS8001::Get_SPI_Reg_bits(uint16_t address, uint8_t msb, uint8_t lsb, bool fromChip, OpStatus* status)
{
    Register reg{ address, msb, lsb };
    return ReadRegister(controlPort.get(), reg, status);
}

OpStatus LMS8001::Modify_SPI_Reg_bits(
    const LMS8Parameter& param, const uint16_t value, bool fromChip, uint8_t channel, uint8_t PLLprofile)
{
    //msavic ABCD
    uint16_t address = param.address;
    if ((address >= 0x1000) && (address < 0x1020)) //Channel A
        address = address + channel * 0x0020;
    if ((address >= 0x2000) && (address < 0x2010)) //HLMIX A
        address = address + channel * 0x0010;
    if ((address >= 0x4100) && (address < 0x4110)) //PLL Profile 0
        address = address + PLLprofile * 0x0010;

    return Modify_SPI_Reg_bits(address, param.msb, param.lsb, value, fromChip);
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
    {
        //return ReportError(OpStatus::IOFailure, "No device connected"s);
        return OpStatus::Error;
    }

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

/// @brief Sets FF-DIV Modulus
OpStatus LMS8001::setFFDIV(int FFMOD, uint8_t channel, uint32_t profileIndex)
{
    int FF_DIV_val = FFMOD;

    OpStatus status;
    status = Modify_SPI_Reg_bits(FF_MOD_n, FF_DIV_val, true, channel, profileIndex);
    status = Modify_SPI_Reg_bits(FFCORE_MOD_n, FF_DIV_val, true, channel, profileIndex);

    bool en_PLL_EN_FFCORE_n = (FF_DIV_val > 0);
    bool en_FFDIV_SEL_n = (FF_DIV_val > 0);

    status = Modify_SPI_Reg_bits(FFDIV_SEL_n, en_FFDIV_SEL_n, true, channel, profileIndex);
    status = Modify_SPI_Reg_bits(PLL_EN_FFCORE_n, en_PLL_EN_FFCORE_n, true, channel, profileIndex);
    return status;
}

/// @brief Enables VCO Bias, XBUF and PLL Blocks
void LMS8001::enablePLL(bool pdiv2, bool intMode, bool slfbenXBUF, uint8_t channel, uint32_t profileIndex)
{
    // Define PLL Config
    // Enable VCO Biasing Block
    Modify_SPI_Reg_bits(EN_VCOBIAS, 1, true, channel, profileIndex);

    // Enable XBUF
    // Sets SLFBEN, when TCXO is AC - coupled to LMS8001 IC REFIN
    Modify_SPI_Reg_bits(PLL_XBUF_EN, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_XBUF_SLFBEN, slfbenXBUF, true, channel, profileIndex);

    // Define Desired PLL Profile
    // Enable Blocks
    Modify_SPI_Reg_bits(PLL_EN_VTUNE_COMP_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_EN_LD_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_EN_PFD_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_EN_CP_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_EN_VCO_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_EN_FFDIV_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_EN_FBDIV_n, 1, true, channel, profileIndex);

    Modify_SPI_Reg_bits(PLL_EN_FB_PDIV2_n, pdiv2, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_SDM_CLK_EN_n, !intMode, true, channel, profileIndex);
}

/// @brief Performs VCO Coarse Frequency Tuning Using On-Chip LMS8001 IC Calibration State-Machine
OpStatus LMS8001::vco_auto_ctune(uint8_t channel,
    uint32_t profileIndex,
    double fVCO,
    int fref,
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
    OpStatus result = OpStatus::Success;

    // Save the controls of the PLL profile multiplexer & restore it after the calibration
    int pll_cfg_sel0 = Get_SPI_Reg_bits(PLL_CFG_SEL0, true, channel);
    int pll_cfg_sel1 = Get_SPI_Reg_bits(PLL_CFG_SEL1, true, channel);
    int pll_cfg_sel2 = Get_SPI_Reg_bits(PLL_CFG_SEL2, true, channel);

    Modify_SPI_Reg_bits(PLL_CFG_SEL0, PLL_CFG_SEL0.defaultValue, true, channel);
    Modify_SPI_Reg_bits(PLL_CFG_SEL1, PLL_CFG_SEL1.defaultValue, true, channel);
    Modify_SPI_Reg_bits(PLL_CFG_SEL2, PLL_CFG_SEL2.defaultValue, true, channel);

    // Save the internal PLL profile control before the calibration, to be restored after calibration
    int sel_PLL_profile_internal = Get_SPI_Reg_bits(PLL_CFG_INT_SEL, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, profileIndex, true, channel, profileIndex);

    // Determine the FB - DIV configuration for targeted VCO frequency and F_REF reference frequency
    int nint, nfrac, nfix;
    calc_fbdiv(fVCO, fref, intMode, pdiv2, &nint, &nfrac, &nfix);

    // The exact value of targetec VCO frequency that will be used in automatic coarse - tune algorithm
    // If IntN - Mode is chosen, VCO will be locked to the closest integer multiple of reference frequency
    // double fVCO_target = nfix * (nint + nfrac / pow(2.0, 20)) * fref;

    // Calculate the fractional division words
    int nfrach = int(floor(nfrac / pow(2.0, 16)));
    int nfracl = int(nfrac - nfrach * pow(2.0, 16));

    // Enable PLL
    enablePLL(pdiv2, intMode, slfbenXBUF, channel, profileIndex);

    // Set the VCO tuning voltage value during coarse - tuning
    Modify_SPI_Reg_bits(VTUNE_VCT_n, vtune_vct, true, channel, profileIndex);

    // Define SDM & FB - DIV Modulus
    //ovdi!!!
    // We decided that in case that integer mode is possible, only the message is printed!
    //  bool en_INTMOD_EN = (intMode || (nfrac == 0));
    if (nfrac == 0)
        lime::warning("MESSAGE: Requested LO frequency can be generated in integer mode.");

    bool en_INTMOD_EN = intMode;

    Modify_SPI_Reg_bits(INTMOD_EN_n, en_INTMOD_EN, true, channel, profileIndex);

    Modify_SPI_Reg_bits(INTMOD_n, int(nint), true, channel, profileIndex);

    Modify_SPI_Reg_bits(FRACMODL_n, nfracl, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FRACMODH_n, nfrach, true, channel, profileIndex);

    // Reset PLL, Enable Calibration Mode
    Modify_SPI_Reg_bits(PLL_RSTN, 0, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_RSTN, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_CALIBRATION_EN, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(CTUNE_RES, 3, true, channel, profileIndex);

    // Write VCO AUTO - CAL Registers
    Modify_SPI_Reg_bits(VCO_SEL_FORCE, vco_sel_force, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_SEL_INIT, vco_sel_init, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FREQ_INIT_POS, freq_init_pos, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FREQ_INIT, freq_init, true, channel, profileIndex);

    Modify_SPI_Reg_bits(FREQ_SETTLING_N, freq_settling_N, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VTUNE_WAIT_N, vtune_wait_N, true, channel, profileIndex);

    Modify_SPI_Reg_bits(VCO_SEL_FREQ_MAX, vco_sel_freq_max, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_SEL_FREQ_MIN, vco_sel_freq_min, true, channel, profileIndex);

    // Start VCO Auto - Tuning Process
    Modify_SPI_Reg_bits(FCAL_START, 1, true, channel, profileIndex);

    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    //  If it is not, check again?

    //  If FCAL_START == 0 and
    //  VCO_SEL_FINAL_VAL == 1 and FREQ_FINAL_VAL == 1 then
    //  value from VCO_SEL_FINAL should be copied to VCO_SEL and
    //  value from FREQ_FINAL should be copied to VCO_FREQ

    int FCAL_start = Get_SPI_Reg_bits(FCAL_START, true, channel, profileIndex);
    int VCO_sel_final_val = Get_SPI_Reg_bits(VCO_SEL_FINAL_VAL, true, channel, profileIndex);
    int freq_sel_final_val = Get_SPI_Reg_bits(FREQ_FINAL_VAL, true, channel, profileIndex);
    if ((FCAL_start == 0) && (VCO_sel_final_val == 1) && (freq_sel_final_val == 1))
    {
        int VCO_final = Get_SPI_Reg_bits(VCO_SEL_FINAL, true, channel, profileIndex);
        int freq_final = Get_SPI_Reg_bits(FREQ_FINAL, true, channel, profileIndex);
        Modify_SPI_Reg_bits(VCO_SEL_n, VCO_final, true, channel, profileIndex);
        Modify_SPI_Reg_bits(VCO_FREQ_n, freq_final, true, channel, profileIndex);
    }
    else
    {
        lime::error("WARNING: Requested frequency could not be tuned.");
        result = OpStatus::Error;
    }

    Modify_SPI_Reg_bits(PLL_CALIBRATION_EN, 0, true, channel, profileIndex);

    // Return the internal PLL profile control to the original state (before the calibration)
    // status = Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, sel_PLL_profile_internal, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, sel_PLL_profile_internal, true);

    // Restore the controls of the PLL profile multiplexer & restore it after the calibration
    Modify_SPI_Reg_bits(PLL_CFG_SEL0, pll_cfg_sel0, true);
    Modify_SPI_Reg_bits(PLL_CFG_SEL1, pll_cfg_sel1, true);
    Modify_SPI_Reg_bits(PLL_CFG_SEL2, pll_cfg_sel2, true);

    lime::debug("Calibration finished.");
    return result;
}

/// @brief This methods configures PLL-LODIST subsystems of LMS8001 IC to generate desired LO frequency.
OpStatus LMS8001::setLOFREQ(double fLO, int fref, bool slfbenXBUF, bool genIQ, bool intMode, uint8_t channel, uint32_t profileIndex)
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
        DIV2IQ = 0;
    }

    int FFMOD = 0;
    double fVCO = fLO * pow(2, DIV2IQ) * pow(2, FFMOD);
    while (!((fVCO >= 4.1e9) && (fVCO <= 9.11e9)))
    {
        FFMOD++;
        fVCO = fLO * pow(2.0, DIV2IQ) * pow(2.0, FFMOD);
    }

    // Set FF - DIV Control Signals
    setFFDIV(FFMOD, channel, profileIndex);
    OpStatus status = vco_auto_ctune(channel, profileIndex, fVCO, fref, slfbenXBUF, intMode);

    if (status == OpStatus::Error)
        return ReportError(OpStatus::Error, "Setting LO Frequency failed.");
    return status;
}

/************************************************************************************************
Returns float that represents PLL feedback division ratio for configuration in PLL profile PINDEX
*************************************************************************************************/
double LMS8001::getNDIV(uint8_t channel, uint32_t profileIndex)
{
    int PDIV2 = Get_SPI_Reg_bits(PLL_EN_FB_PDIV2_n, true, channel, profileIndex);

    int NINT = Get_SPI_Reg_bits(INTMOD_n, true, channel, profileIndex);
    int nfrach = Get_SPI_Reg_bits(FRACMODH_n, true, channel, profileIndex);
    int nfracl = Get_SPI_Reg_bits(FRACMODL_n, true, channel, profileIndex);
    int NFRAC = nfrach * pow(2, 16) + nfracl;

    return pow(2.0, PDIV2) * 1.0 * (NINT * 1.0 + NFRAC * 1.0 / pow(2.0, 20));
}

/***************************************************************************************************************************************
This method should be used when coarse tuning algorithm converges to the subband at which PLL locks with VTUNE_HIGH = 1 or VTUNE_LOW = 1
If it's possible, this method tweaks different VCO setings in order to get PLL locked at desired frequency with VTUNE_HIGH=VTUNE_LOW=0
The purpose of this method is same as of centerVTUNE method.
Algorithm is different.
****************************************************************************************************************************************/
OpStatus LMS8001::centerVTUNE2(int fref, bool slfbenXBUF, uint8_t channel, uint32_t profileIndex)
{
    // Save the controls of the PLL profile multiplexer & restore it after the calibration
    int pll_cfg_sel0 = Get_SPI_Reg_bits(PLL_CFG_SEL0, true, channel);
    int pll_cfg_sel1 = Get_SPI_Reg_bits(PLL_CFG_SEL1, true, channel);
    int pll_cfg_sel2 = Get_SPI_Reg_bits(PLL_CFG_SEL2, true, channel);

    Modify_SPI_Reg_bits(PLL_CFG_SEL0, PLL_CFG_SEL0.defaultValue, true, channel);
    Modify_SPI_Reg_bits(PLL_CFG_SEL1, PLL_CFG_SEL1.defaultValue, true, channel);
    Modify_SPI_Reg_bits(PLL_CFG_SEL2, PLL_CFG_SEL2.defaultValue, true, channel);

    // Save the internal PLL profile control before the calibration, to be restored after calibration
    int sel_PLL_profile_internal = Get_SPI_Reg_bits(PLL_CFG_INT_SEL, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, profileIndex, true, channel, profileIndex);

    // Reset PLL
    Modify_SPI_Reg_bits(PLL_RSTN, 0, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_RSTN, 1, true, channel, profileIndex);

    // Get Initial value for VCO_FREQ<1:0> word
    int freq_init = Get_SPI_Reg_bits(VCO_FREQ_n, true, channel, profileIndex);

    // Get Initial value for VDIV_SWVDD<1:0> word
    int vdiv_swvdd_init = Get_SPI_Reg_bits(VDIV_SWVDD_n, true, channel, profileIndex);
    int sel_init = Get_SPI_Reg_bits(VCO_SEL_n, true, channel, profileIndex);

    // Get Initial Value for VCO_AMP<7:0> and VCO_AAC_EN
    int amp_init = Get_SPI_Reg_bits(VCO_AMP_n, true, channel, profileIndex);
    int aac_en_init = Get_SPI_Reg_bits(VCO_AAC_EN_n, true, channel, profileIndex);

    // Get Initial Value for INTMOD_EN
    int INTMOD_EN = Get_SPI_Reg_bits(INTMOD_EN_n, true, channel, profileIndex);

    // Get Initial Value for PDIV2_EN
    int PDIV2_EN = Get_SPI_Reg_bits(PLL_EN_FB_PDIV2_n, true, channel, profileIndex);

    // Get Initial Values stored in PLL_CAL_AUTO1 register
    int vco_sel_force_init = Get_SPI_Reg_bits(VCO_SEL_FORCE, true, channel, profileIndex);
    int vco_sel_init = Get_SPI_Reg_bits(VCO_SEL_INIT, true, channel, profileIndex);
    int vco_freq_init_pos = Get_SPI_Reg_bits(FREQ_INIT_POS, true, channel, profileIndex);
    int vco_freq_init = Get_SPI_Reg_bits(FREQ_INIT, true, channel, profileIndex);

    // Get VTUNE_HIGH, VTUNE_LOW, PLL_LOCK bit values
    int vtune_high = Get_SPI_Reg_bits(VTUNE_HIGH, true, channel, profileIndex);
    int vtune_low = Get_SPI_Reg_bits(VTUNE_LOW, true, channel, profileIndex);
    // int pll_lock = Get_SPI_Reg_bits(PLL_LOCK, true, channel, profileIndex);

    double fTarget = getNDIV(channel, profileIndex) * fref; //msavic - Is it OK for freq. to be int (maybe it should be double)?
    // int freq = freq_init;

    if ((vtune_high == 0) && (vtune_low == 0))
    {
        lime::info("Centering of VTUNE not needed.");

        // Return the internal PLL profile control to the original state (before the calibration)
        Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, sel_PLL_profile_internal, true);

        // Restore the controls of the PLL profile multiplexer & restore it after the calibration
        Modify_SPI_Reg_bits(PLL_CFG_SEL0, pll_cfg_sel0, true);
        Modify_SPI_Reg_bits(PLL_CFG_SEL1, pll_cfg_sel1, true);
        Modify_SPI_Reg_bits(PLL_CFG_SEL2, pll_cfg_sel2, true);

        return OpStatus::Success;
    }

    int swvdd_list[4] = { 3, 2, 1, 0 };
    int amp_list[4] = { 3, 2, 1, 0 };

    for (int i = 0; i < 4; i++)
    {
        int vdiv_swvdd = swvdd_list[i];
        if (!(vdiv_swvdd_init == vdiv_swvdd))
        {
            Modify_SPI_Reg_bits(VDIV_SWVDD_n, vdiv_swvdd, true, channel, profileIndex);
            int vtune_vct = 1;
            int vco_sel_force = 1;
            int freq_init_pos = 4;
            vco_auto_ctune(
                fTarget, fref, slfbenXBUF, INTMOD_EN, PDIV2_EN, vtune_vct, vco_sel_force, sel_init, freq_init_pos, freq_init);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            int vtune_high = Get_SPI_Reg_bits(VTUNE_HIGH, true, channel, profileIndex);
            int vtune_low = Get_SPI_Reg_bits(VTUNE_LOW, true, channel, profileIndex);
            // int pll_lock = Get_SPI_Reg_bits(PLL_LOCK, true, channel, profileIndex);

            if ((vtune_high == 0) && (vtune_low == 0))
            {
                lime::info("VTUNE voltage centered successfuly by changing VDIV_SWVDD value.\nNew value, VDIV_SWVDD<1:0> = %d",
                    vdiv_swvdd);

                // Set back PLL_CAL_AUTO1 to starting values
                Modify_SPI_Reg_bits(VCO_SEL_FORCE, vco_sel_force_init, true, channel, profileIndex);
                Modify_SPI_Reg_bits(VCO_SEL_INIT, vco_sel_init, true, channel, profileIndex);
                Modify_SPI_Reg_bits(FREQ_INIT_POS, vco_freq_init_pos, true, channel, profileIndex);
                Modify_SPI_Reg_bits(FREQ_INIT, vco_freq_init, true, channel, profileIndex);

                // Return the internal PLL profile control to the original state (before the calibration)
                Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, sel_PLL_profile_internal, true);

                // Restore the controls of the PLL profile multiplexer & restore it after the calibration
                Modify_SPI_Reg_bits(PLL_CFG_SEL0, pll_cfg_sel0, true);
                Modify_SPI_Reg_bits(PLL_CFG_SEL1, pll_cfg_sel1, true);
                Modify_SPI_Reg_bits(PLL_CFG_SEL2, pll_cfg_sel2, true);

                return OpStatus::Success;
            }
        }
    }
    // Set back VDIV_SWVDD<1:0> and FREQ<7:0> to inital values
    Modify_SPI_Reg_bits(VDIV_SWVDD_n, vdiv_swvdd_init, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_FREQ_n, freq_init, true, channel, profileIndex);

    for (int i = 0; i < 4; i++)
    {
        int amp = amp_list[i];
        if (!(amp_init == amp))
        {
            Modify_SPI_Reg_bits(VCO_AMP_n, amp, true, channel, profileIndex);
            Modify_SPI_Reg_bits(VCO_AAC_EN_n, 1, true, channel, profileIndex);
            int vtune_vct = 1;
            int vco_sel_force = 1;
            int freq_init_pos = 4;
            vco_auto_ctune(
                fTarget, fref, slfbenXBUF, INTMOD_EN, PDIV2_EN, vtune_vct, vco_sel_force, sel_init, freq_init_pos, freq_init);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            int vtune_high = Get_SPI_Reg_bits(VTUNE_HIGH, true, channel, profileIndex);
            int vtune_low = Get_SPI_Reg_bits(VTUNE_LOW, true, channel, profileIndex);
            // int pll_lock = Get_SPI_Reg_bits(PLL_LOCK, true, channel, profileIndex);

            if ((vtune_high == 0) && (vtune_low == 0))
            {
                lime::info("VTUNE voltage centered successfuly by changing VCO_AMP value.\nNew value, VCO_AMP = %d", amp);

                // Set back PLL_CAL_AUTO1 to starting values
                Modify_SPI_Reg_bits(VCO_SEL_FORCE, vco_sel_force_init, true, channel, profileIndex);
                Modify_SPI_Reg_bits(VCO_SEL_INIT, vco_sel_init, true, channel, profileIndex);
                Modify_SPI_Reg_bits(FREQ_INIT_POS, vco_freq_init_pos, true, channel, profileIndex);
                Modify_SPI_Reg_bits(FREQ_INIT, vco_freq_init, true, channel, profileIndex);

                // Return the internal PLL profile control to the original state (before the calibration)
                Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, sel_PLL_profile_internal, true);

                // Restore the controls of the PLL profile multiplexer & restore it after the calibration
                Modify_SPI_Reg_bits(PLL_CFG_SEL0, pll_cfg_sel0, true);
                Modify_SPI_Reg_bits(PLL_CFG_SEL1, pll_cfg_sel1, true);
                Modify_SPI_Reg_bits(PLL_CFG_SEL2, pll_cfg_sel2, true);

                return OpStatus::Success;
            }
        }
    }
    // Set back VCO_AMP, VCO_AAC_EN, and FREQ<7:0> to inital values
    Modify_SPI_Reg_bits(VCO_AMP_n, amp_init, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_AAC_EN_n, aac_en_init, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_FREQ_n, freq_init, true, channel, profileIndex);

    // Return the internal PLL profile control to the original state (before the calibration)
    Modify_SPI_Reg_bits(PLL_CFG_INT_SEL, sel_PLL_profile_internal, true);

    // Restore the controls of the PLL profile multiplexer & restore it after the calibration
    Modify_SPI_Reg_bits(PLL_CFG_SEL0, pll_cfg_sel0, true);
    Modify_SPI_Reg_bits(PLL_CFG_SEL1, pll_cfg_sel1, true);
    Modify_SPI_Reg_bits(PLL_CFG_SEL2, pll_cfg_sel2, true);

    lime::info("Centering VTUNE using VDIV_SWVDD and VCO_AMP failed. Returning to original settings and exiting.");
    return OpStatus::Error;
}

/// @brief Sets LPF Element Values
void LMS8001::setLPF(int C1, int C2, int R2, int C3, int R3, uint8_t channel, uint32_t profileIndex)
{
    Modify_SPI_Reg_bits(R3_n, R3, true, channel, profileIndex);
    Modify_SPI_Reg_bits(R2_n, R2, true, channel, profileIndex);
    Modify_SPI_Reg_bits(C2_n, C2, true, channel, profileIndex);
    Modify_SPI_Reg_bits(C1_n, C1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(C3_n, C3, true, channel, profileIndex);
}

/// @brief Sets CP Parameters
void LMS8001::setCP(int PULSE, int OFS, int ICT_CP, uint8_t channel, uint32_t profileIndex)
{
    Modify_SPI_Reg_bits(PULSE_n, PULSE, true, channel, profileIndex);
    Modify_SPI_Reg_bits(OFS_n, OFS, true, channel, profileIndex);
    Modify_SPI_Reg_bits(ICT_CP_n, ICT_CP, true, channel, profileIndex);

    if (OFS >= 1)
        Modify_SPI_Reg_bits(PLL_EN_CPOFS_n, 1, true, channel, profileIndex);
    else
        Modify_SPI_Reg_bits(PLL_EN_CPOFS_n, 0, true, channel, profileIndex);
}

/*****************************************************************************************************************************************************
This method finds optimal PLL configuration, CP pulse current and LPF element values.
Optimization finds maximal CP current which can results with targeted PLL Loop BW using Loop - Filter elements which can be implemented in LMS8001 IC.
Result should be PLL configuration with best phase noise performance for targeted loop bandwidth.
******************************************************************************************************************************************************/
OpStatus LMS8001::optim_PLL_LoopBW(double PM_deg, double fc, bool fitKVCO, uint8_t channel, uint32_t profileIndex)
{
    // Calculate Phase Margin in radians
    // Calculate angle frequency for fc
    double PM_rad = PM_deg * M_PI / 180.0;
    double wc = 2.0 * M_PI * fc;

    // Get initial CP current settings
    int PULSE_INIT = Get_SPI_Reg_bits(PULSE_n, true, channel, profileIndex);
    int OFS_INIT = Get_SPI_Reg_bits(OFS_n, true, channel, profileIndex);
    int ICT_CP_INIT = Get_SPI_Reg_bits(ICT_CP_n, true, channel, profileIndex);

    // Pulse control word of CP inside LMS8001 will be swept from 63 to 4.
    // First value that gives implementable PLL configuration will be used.
    int cp_pulse_vals[60];
    int cp_pulse_vals_No;
    int currindex = 0;
    for (int i = 63; i >= 4; i--)
    {
        cp_pulse_vals[currindex] = i;
        currindex++;
    }
    cp_pulse_vals_No = currindex;

    //msavic start 170213 - Moved from the loop to speed up
    // Check VCO_SEL and VCO_FREQ
    int vco_sel = Get_SPI_Reg_bits(VCO_SEL_n, true, channel, profileIndex);
    int vco_freq = Get_SPI_Reg_bits(VCO_FREQ_n, true, channel, profileIndex);

    double KVCO_avg;

    if (!fitKVCO)
    {
        if (vco_sel == 1)
            KVCO_avg = 44.404e6;
        else if (vco_sel == 2)
            KVCO_avg = 33.924e6;
        else if (vco_sel == 3)
            KVCO_avg = 41.455e6;
        else
        {
            lime::error("Ext. LO selected in PLL_PROFILE.");
            return OpStatus::Error;
        }
    }
    else
    {
        // Use Fitted Values for KVCO in Calculations
        int CBANK = vco_freq;
        if (vco_sel == 1)
            KVCO_avg = 24.71e6 * (2.09e-10 * pow(CBANK, 4) + 2.77e-09 * pow(CBANK, 3) + 1.13e-05 * pow(CBANK, 2) +
                                     3.73e-03 * CBANK + 1.01e+00);
        else if (vco_sel == 2)
            KVCO_avg = 21.05e6 * (-9.88e-11 * pow(CBANK, 4) + 1.46e-07 * pow(CBANK, 3) + (-2.14e-05) * pow(CBANK, 2) +
                                     5.08e-03 * CBANK + 9.99e-01);
        else if (vco_sel == 3)
            KVCO_avg = 32.00e6 * (-1.04e-10 * pow(CBANK, 4) + 8.72e-08 * pow(CBANK, 3) + (-4.68e-06) * pow(CBANK, 2) +
                                     3.68e-03 * CBANK + 1.00e+00);
        else
        {
            lime::error("Ext. LO selected in PLL_PROFILE.");
            return OpStatus::Error;
        }
    }

    // Read Feedback-Divider Modulus
    double N = getNDIV(channel, profileIndex);

    double Kvco = 2 * M_PI * KVCO_avg;

    double LMS8001_C1_STEP = 1.2e-12;
    double LMS8001_C2_STEP = 10.0e-12;
    double LMS8001_C3_STEP = 1.2e-12;
    double LMS8001_C2_FIX = 150.0e-12;
    double LMS8001_C3_FIX = 5.0e-12;
    double LMS8001_R2_0 = 24.6e3;
    double LMS8001_R3_0 = 14.9e3;

    //msavic end 170213 - Moved from the loop to speed up

    for (int i = 0; i < cp_pulse_vals_No; i++)
    {
        int cp_pulse = cp_pulse_vals[i];
        /* msavic 170213 - This is moved outside of the loop to speed up
        // Check VCO_SEL and VCO_FREQ
        int vco_sel = Get_SPI_Reg_bits(VCO_SEL_n, true, channel, profileIndex);
        int vco_freq = Get_SPI_Reg_bits(VCO_FREQ_n, true, channel, profileIndex);

        double KVCO_avg;

        if (!fitKVCO) {
            if (vco_sel == 1)
                KVCO_avg = 44.404e6;
            else if (vco_sel == 2)
                KVCO_avg = 33.924e6;
            else if (vco_sel == 3)
                KVCO_avg = 41.455e6;
            else {
                wxCommandEvent evt;
                evt.SetEventType(LOG_MESSAGE);
                evt.SetString(_("Ext. LO selected in PLL_PROFILE."));
                wxPostEvent(this, evt);

                return OpStatus::Error;
            }
        }
        else {
            // Use Fitted Values for KVCO in Calculations
            int CBANK = vco_freq;
            if (vco_sel == 1)
                KVCO_avg = 24.71e6*(2.09e-10*pow(CBANK, 4) + 2.77e-09*pow(CBANK, 3) + 1.13e-05*pow(CBANK, 2) + 3.73e-03*CBANK + 1.01e+00);
            else if (vco_sel == 2)
                KVCO_avg = 21.05e6 * (-9.88e-11*pow(CBANK, 4) + 1.46e-07*pow(CBANK, 3) + (-2.14e-05)*pow(CBANK, 2) + 5.08e-03*CBANK + 9.99e-01);
            else if (vco_sel == 3)
                KVCO_avg = 32.00e6 * (-1.04e-10*pow(CBANK, 4) + 8.72e-08*pow(CBANK, 3) + (-4.68e-06)*pow(CBANK, 2) + 3.68e-03*CBANK + 1.00e+00);
            else {
                wxCommandEvent evt;
                evt.SetEventType(LOG_MESSAGE);
                evt.SetString(_("Ext. LO selected in PLL_PROFILE."));
                wxPostEvent(this, evt);

                return OpStatus::Error;
            }
        }
*/
        // Read CP Current Value
        double Icp = ICT_CP_INIT * 25.0e-6 / 16.0 * cp_pulse;

        /* msavic 170213 - Moved outside the loop to speed up
        // Read Feedback-Divider Modulus
        double N = getNDIV();

        double Kvco = 2 * M_PI*KVCO_avg;
*/
        double Kphase = Icp / (2 * M_PI);

        double gamma = 1.045;
        double T31 = 0.1;

        // Approx. formula, Dean Banerjee
        double T1 = (1.0 / cos(PM_rad) - tan(PM_rad)) / (wc * (1 + T31));

        double T3 = T1 * T31;
        double T2 = gamma / ((pow(wc, 2)) * (T1 + T3));

        double A0 =
            (Kphase * Kvco) / ((pow(wc, 2)) * N) *
            sqrt((1 + (pow(wc, 2)) * (pow(T2, 2))) / ((1 + (pow(wc, 2)) * (pow(T1, 2))) * (1 + (pow(wc, 2)) * (pow(T3, 2)))));
        double A2 = A0 * T1 * T3;
        double A1 = A0 * (T1 + T3);

        double C1 = A2 / (pow(T2, 2)) * (1 + sqrt(1 + T2 / A2 * (T2 * A0 - A1)));
        double C3 = (-(pow(T2, 2)) * (pow(C1, 2)) + T2 * A1 * C1 - A2 * A0) / ((pow(T2, 2)) * C1 - A2);
        double C2 = A0 - C1 - C3;
        double R2 = T2 / C2;
        double R3 = A2 / (C1 * C3 * T2);

        /* msavic 170213 - Moved out of the loop to speed up
        double LMS8001_C1_STEP = 1.2e-12;
        double LMS8001_C2_STEP = 10.0e-12;
        double LMS8001_C3_STEP = 1.2e-12;
        double LMS8001_C2_FIX = 150.0e-12;
        double LMS8001_C3_FIX = 5.0e-12;
        double LMS8001_R2_0 = 24.6e3;
        double LMS8001_R3_0 = 14.9e3;
*/

        bool C1_cond = (LMS8001_C1_STEP <= C1) && (C1 <= 15.0 * LMS8001_C1_STEP);
        bool C2_cond = (LMS8001_C2_FIX <= C2) && (C2 <= LMS8001_C2_FIX + 15.0 * LMS8001_C2_STEP);
        bool C3_cond = (LMS8001_C3_FIX + LMS8001_C3_STEP <= C3) && (C3 <= LMS8001_C3_FIX + 15.0 * LMS8001_C3_STEP);
        bool R2_cond = (LMS8001_R2_0 / 15.0 <= R2) && (R2 <= LMS8001_R2_0);
        bool R3_cond = (LMS8001_R3_0 / 15.0 <= R3) && (R3 <= LMS8001_R3_0);

        if (C1_cond && C2_cond && C3_cond && R2_cond && R3_cond)
        {

            int C1_CODE = int(round(C1 / LMS8001_C1_STEP));
            int C2_CODE = int(round((C2 - LMS8001_C2_FIX) / LMS8001_C2_STEP));
            int C3_CODE = int(round((C3 - LMS8001_C3_FIX) / LMS8001_C3_STEP));
            C1_CODE = int(min(max(C1_CODE, 0), 15));
            C2_CODE = int(min(max(C2_CODE, 0), 15));
            C3_CODE = int(min(max(C3_CODE, 0), 15));

            int R2_CODE = int(round(LMS8001_R2_0 / R2));
            int R3_CODE = int(round(LMS8001_R3_0 / R3));
            R2_CODE = min(max(R2_CODE, 1), 15);
            R3_CODE = min(max(R3_CODE, 1), 15);

            // Set CP Pulse Current to the optimized value
            setCP(cp_pulse, OFS_INIT, ICT_CP_INIT, channel, profileIndex);

            // Set LPF Components to the optimized values
            setLPF(C1_CODE, C2_CODE, R2_CODE, C3_CODE, R3_CODE, channel, profileIndex);

            return OpStatus::Success;
        }
    }

    lime::error("PLL LoopBW Optimization failed. Some of the LPF components out of implementable range.");

    // Set back to initial settings of CP
    setCP(PULSE_INIT, OFS_INIT, ICT_CP_INIT, channel, profileIndex);

    return OpStatus::Error;
}

/******************************************
Sets Lock-Detector's Comparator Threashold
*******************************************/
void LMS8001::setLD(int LD_VCT, uint8_t channel, uint32_t profileIndex)
{
    Modify_SPI_Reg_bits(PLL_EN_LD_n, 1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(LD_VCT_n, LD_VCT, true, channel, profileIndex);
}

/**************************************************************************************************************************************************************************
This method checks if PLL works in fractional-N Mode. If this condition is true, it sets the offset CP current to optimize phase noise performance in FracN operation mode.
When CP offset current is used, it is recommended to set ICP_OFS ~3 % of ICP_PULSE
***************************************************************************************************************************************************************************/
OpStatus LMS8001::optimCPandLD(uint8_t channel, uint32_t profileIndex)
{
    // Check operating mode of LMS8001 PLL
    int INTMOD_EN = Get_SPI_Reg_bits(INTMOD_EN_n, true, channel, profileIndex);

    // Read CP current configuration
    int PULSE = Get_SPI_Reg_bits(PULSE_n, true, channel, profileIndex);
    int OFS = Get_SPI_Reg_bits(OFS_n, true, channel, profileIndex);
    int ICT_CP = Get_SPI_Reg_bits(ICT_CP_n, true, channel, profileIndex);

    // Read Lock Detector Threashold Voltage
    int LD_VCT = Get_SPI_Reg_bits(LD_VCT_n, true, channel, profileIndex);

    // Calculate OFS and LD_VCT optimal values
    if (INTMOD_EN)
    {
        // Set Offset Current and Lock Detector Threashold for IntN - Operating Mode
        LD_VCT = 2;
        OFS = 0;
    }
    else
    {
        // Set Offset Current and Lock Detector Threashold for IntN - Operating Mode
        LD_VCT = 0;
        double Icp = (25.0 * ICT_CP / 16.0) * PULSE;
        // Calculate Target Value for Offset Current, as 3 % of Pulse current value
        double Icp_OFS = 0.03 * Icp;
        double Icp_OFS_step = (25.0 * ICT_CP / 16.0) * 0.25;
        OFS = max(1, int(Icp_OFS / Icp_OFS_step));
    }

    setCP(PULSE, OFS, ICT_CP, channel, profileIndex);
    setLD(LD_VCT, channel, profileIndex);

    lime::info("Optimization of CP-OFS and LD-VCT Settings: OFS=%d, LD_VCT=%d", OFS, LD_VCT);
    return OpStatus::Success;
}

/// @brief Automatically calculates Fast-Lock Mode parameters from BWEF argument. BWEF-BandWidth Extension Factor
OpStatus LMS8001::setFLOCK(double bwef, int flock_N, uint8_t channel, uint32_t profileIndex)
{
    int R3 = Get_SPI_Reg_bits(R3_n, true, channel, profileIndex);
    int R2 = Get_SPI_Reg_bits(R2_n, true, channel, profileIndex);
    int C1 = Get_SPI_Reg_bits(C1_n, true, channel, profileIndex);
    int C2 = Get_SPI_Reg_bits(C2_n, true, channel, profileIndex);
    int C3 = Get_SPI_Reg_bits(C3_n, true, channel, profileIndex);

    int PULSE = Get_SPI_Reg_bits(PULSE_n, true, channel, profileIndex);
    int OFS = Get_SPI_Reg_bits(OFS_n, true, channel, profileIndex);

    int R3_FLOCK = min(int(R3 * bwef), 15);
    int R2_FLOCK = min(int(R2 * bwef), 15);

    int PULSE_FLOCK = min(int(PULSE * pow(bwef, 2)), 63);
    int OFS_FLOCK = OFS;

    Modify_SPI_Reg_bits(FLOCK_R3_n, R3_FLOCK, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_R2_n, R2_FLOCK, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_C1_n, C1, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_C2_n, C2, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_C3_n, C3, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_PULSE_n, PULSE_FLOCK, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_OFS_n, OFS_FLOCK, true, channel, profileIndex);

    Modify_SPI_Reg_bits(FLOCK_VCO_SPDUP_n, 0, true, channel, profileIndex);
    Modify_SPI_Reg_bits(FLOCK_N_n, min(flock_N, 1023), true, channel, profileIndex);

    return OpStatus::Success;
}

/***************************************************************************************************************
This method does complete configuration of LMS8001 IC PLL in 5 steps:
1. Runs VCO Coarse Frequency Tuning and Sets FF - DIV Ratios needed for generation of F_LO frequency
2. Centers VCO VTUNE voltage if needed
3. Optimizes PLL configuration for targeted LoopBW and Phase Margin(PM)
4. Optimize CP offset current and Lock - Detector threashold settings depending on chosen PLL operating mode
5. Sets Fast - Lock Settings
****************************************************************************************************************/
OpStatus LMS8001::configPLL(double fLO,
    int fref,
    bool slfbenXBUF,
    bool genIQ,
    bool intMode,
    int loopBW,
    double pm,
    bool fitKVCO,
    double bwef,
    int flock_N,
    uint8_t channel,
    uint32_t profileIndex)
{
    OpStatus status;

    status = OpStatus::Success;

    // Calculate Loop - Crossover frequency
    double fc = loopBW / 1.65;

    // Set optimal VCO settings
    Modify_SPI_Reg_bits(VDIV_SWVDD_n, 2, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_AMP_n, 3, true, channel, profileIndex);
    Modify_SPI_Reg_bits(VCO_AAC_EN_n, 1, true, channel, profileIndex);

    // Step 1 - Tune PLL to generate F_LO frequency at LODIST outputs that should be manualy enabled outside this method
    status = setLOFREQ(fLO, fref, slfbenXBUF, genIQ, intMode, channel, profileIndex);

    if (status != OpStatus::Success)
        return ReportError(status, "PLL Tuning to F_LO=%.2f GHz failed.", fLO / 1.0e9);

    // Step 2 - Center VCO Tuning Voltage if needed
    status = centerVTUNE2(fref, slfbenXBUF, channel, profileIndex);
    if (status != OpStatus::Success)
        return ReportError(status, "Centering VTUNE at F_LO=%.2f GHz failed.", fLO / 1.0e9);

    // Step 3 - Optimize PLL settings for targeted LoopBW
    status = optim_PLL_LoopBW(pm, fc, fitKVCO, channel, profileIndex);
    if (status != OpStatus::Success)
        return ReportError(status,
            "Optimization of PLL at F_LO=%.2f GHz, LoopBW=%.2f kHz and PM=%.2f deg failed.",
            fLO / 1.0e9,
            loopBW / 1.0e3,
            pm);

    // Step 4 - Optimize CP offset current Lock Detector Threashold depending on operating mode chosen(IntN or FracN)
    status = optimCPandLD(channel, profileIndex);
    if (status != OpStatus::Success)
        return status;

    // Step 5 - Configure Fast - Lock Mode Registers
    status = setFLOCK(bwef, flock_N, channel, profileIndex);
    return status;
}

OpStatus LMS8001::SmartTune(double fLO, double loopBW, double pm, double bwef, uint8_t channel, uint32_t profileIndex)
{
    int fref = mRefClk_MHz * 1e6;

    bool slfbenXBUF = Get_SPI_Reg_bits(PLL_XBUF_SLFBEN, true);
    bool genIQ = false; // chkSmartTuneGenIQ->GetValue(); GUI default off
    bool intMode = Get_SPI_Reg_bits(INTMOD_EN_n, true);

    bool fitKVCO = true;
    int flock_N = Get_SPI_Reg_bits(FLOCK_N_n, true);

    OpStatus status = configPLL(fLO, fref, slfbenXBUF, genIQ, intMode, loopBW, pm, fitKVCO, bwef, flock_N, channel, profileIndex);

    // Setup (enable or disable) quadrature generation
    Modify_SPI_Reg_bits(PLL_LODIST_FSP_OUT02_n, !genIQ, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_LODIST_FSP_OUT12_n, !genIQ, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_LODIST_FSP_OUT22_n, !genIQ, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_LODIST_FSP_OUT32_n, !genIQ, true, channel, profileIndex);
    Modify_SPI_Reg_bits(PLL_LODIST_EN_DIV2IQ_n, genIQ, true, channel, profileIndex);

    // Enable LO distribution
    if (status == OpStatus::Success)
        Modify_SPI_Reg_bits(PLL_LODIST_EN_BIAS_n, 1, true, channel, profileIndex);
    return status;
}

} // namespace lime

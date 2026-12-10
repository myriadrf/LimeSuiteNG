#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/Logger.h"
#include "LMS7002MCSR_Data.h"
#include <algorithm>
#include <cmath>

using namespace lime;
using namespace lime::LMS7002MCSR_Data;
using namespace std::literals::string_literals;

/// Frequency of the TxTSP NCO test tone that CalibrateTxGain() measures through the TBB loopback
static constexpr double txGainToneFrequency = 0.5e6;

/// @brief Chooses the RxTSP decimation (HBD_OVR_RXTSP) for the Tx gain calibration.
///
/// The RSSI is measured after the decimation filters, so the test tone has to stay well within their passband.
/// Decimation by 4 is used when the RxTSP clock allows it, a lower one or bypass otherwise. On boards where CGEN must
/// stay as it is, RxTSP can run at a few MHz only (LimeSDR-Micro: CGEN makes MCLK1 = DCS_CLK, RxTSP = CGEN / 4).
/// @param rxTSPClock_Hz The RxTSP clock frequency.
/// @return The HBD_OVR_RXTSP value: decimation 2^(value + 1), 7 for bypass.
static uint8_t CalibrateTxGainDecimation(double rxTSPClock_Hz)
{
    // decimated sample rate of at least 4 times the tone, so it is at most at 1/4 of the sample rate
    constexpr double minSampleRate = 4 * txGainToneFrequency;
    for (uint8_t hbd = 1;; --hbd)
    {
        if (rxTSPClock_Hz / (2 << hbd) >= minSampleRate)
            return hbd;
        if (hbd == 0)
            return 7; // bypass; at even lower clocks the tone aliases, which the RSSI (signal power) is insensitive to
    }
}

OpStatus LMS7002M::CalibrateTxGainSetup()
{
    int mac = Get_SPI_Reg_bits(LMS7002MCSR::MAC);

    uint16_t value = SPI_read(0x0020);
    if ((value & 3) == 1)
        value = value | 0x0014;
    else
        value = value | 0x0028;
    SPI_write(0x0020, value);

    //RxTSP
    SetDefaults(MemorySection::RxTSP);
    SetDefaults(MemorySection::RxNCO);
    Modify_SPI_Reg_bits(LMS7002MCSR::EN_RXTSP, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::AGC_MODE_RXTSP, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::AGC_AVG_RXTSP, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::HBD_OVR_RXTSP, CalibrateTxGainDecimation(GetReferenceClk_TSP(TRXDir::Rx)));
    Modify_SPI_Reg_bits(LMS7002MCSR::CMIX_BYP_RXTSP, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::AGC_BYP_RXTSP, 0);

    //TBB
    Modify_SPI_Reg_bits(LMS7002MCSR::CG_IAMP_TBB, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::LOOPB_TBB, 3);
    // Modify_SPI_Reg_bits(LMS7002MCSR::TSTIN_TBB, 0);

    //RFE
    // Modify_SPI_Reg_bits(LMS7002MCSR::EN_G_RFE, 0);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_LNA_RFE, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_TIA_RFE, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_QGEN_RFE, 1);
    Modify_SPI_Reg_bits(0x010D, 4, 1, 0xF);

    //RBB
    SetDefaults(MemorySection::RBB);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_LPFL_RBB, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::INPUT_CTL_PGA_RBB, 3);
    Modify_SPI_Reg_bits(LMS7002MCSR::G_PGA_RBB, 12);
    Modify_SPI_Reg_bits(LMS7002MCSR::RCC_CTL_PGA_RBB, 23);

    Modify_SPI_Reg_bits(LMS7002MCSR::OSW_PGA_RBB, 0);

    //TRF
    // Modify_SPI_Reg_bits(LMS7002MCSR::EN_G_TRF, 0);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_TXPAD_TRF, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_TLOBUF_TRF, 1);

    //AFE
    const int isel_dac_afe = Get_SPI_Reg_bits(LMS7002MCSR::ISEL_DAC_AFE);
    SetDefaults(MemorySection::AFE);
    Modify_SPI_Reg_bits(LMS7002MCSR::ISEL_DAC_AFE, isel_dac_afe);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_AFE, 0);
    Modify_SPI_Reg_bits(LMS7002MCSR::EN_G_AFE, 1);
    if (mac == 1)
    {
        Modify_SPI_Reg_bits(LMS7002MCSR::PD_RX_AFE1, 0);
        Modify_SPI_Reg_bits(LMS7002MCSR::PD_TX_AFE1, 0);
    }
    else if (mac == 2)
    {
        Modify_SPI_Reg_bits(LMS7002MCSR::PD_RX_AFE2, 0);
        Modify_SPI_Reg_bits(LMS7002MCSR::PD_TX_AFE2, 0);
    }

    //BIAS
    const int rp_calib_bias = Get_SPI_Reg_bits(LMS7002MCSR::RP_CALIB_BIAS);
    SetDefaults(MemorySection::BIAS);
    Modify_SPI_Reg_bits(LMS7002MCSR::RP_CALIB_BIAS, rp_calib_bias);

    //LDO
    //do nothing

    //XBUF
    //use configured xbuf settings

    //CGEN
    // SetDefaults(MemorySection::CGEN);
    // Don't trigger FPGA interface update, samples streaming is not required for this calibration, and because it would have to be restored.
    // After calibration, CGEN registers will be restored manually, that won't trigger FPGA update.
    // skipExternalDataInterfaceUpdate = true;
    // status = SetFrequencyCGEN(61.44e6);
    // skipExternalDataInterfaceUpdate = false;
    // if (status != OpStatus::Success)
    //     return status;

    //SXR
    Modify_SPI_Reg_bits(LMS7002MCSR::MAC, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::PD_VCO, 1);

    Modify_SPI_Reg_bits(LMS7002MCSR::MAC, mac);

    //TxTSP
    const int isinc = Get_SPI_Reg_bits(LMS7002MCSR::ISINC_BYP_TXTSP);
    const int txcmixGainLSB = Get_SPI_Reg_bits(LMS7002MCSR::CMIX_GAIN_TXTSP);
    const int txcmixGainMSB = Get_SPI_Reg_bits(LMS7002MCSR::CMIX_GAIN_TXTSP_R3);
    SetDefaults(MemorySection::TxTSP);
    SetDefaults(MemorySection::TxNCO);
    Modify_SPI_Reg_bits(LMS7002MCSR::EN_TXTSP, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::CMIX_GAIN_TXTSP, txcmixGainLSB);
    Modify_SPI_Reg_bits(LMS7002MCSR::CMIX_GAIN_TXTSP_R3, txcmixGainMSB);
    Modify_SPI_Reg_bits(LMS7002MCSR::ISINC_BYP_TXTSP, isinc);
    Modify_SPI_Reg_bits(LMS7002MCSR::TSGMODE_TXTSP, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::INSEL_TXTSP, 1);
    int16_t tsgValue = 0x7FFF;
    if (txcmixGainMSB == 0 && txcmixGainLSB == 1)
        tsgValue = 0x3FFF;
    else if (txcmixGainMSB == 1 && txcmixGainLSB == 0)
        tsgValue = 0x5A85;
    else
        tsgValue = 0x7FFF;
    LoadDC_REG_IQ(TRXDir::Tx, tsgValue, tsgValue);
    SetNCOFrequency(TRXDir::Tx, 0, txGainToneFrequency);
    Modify_SPI_Reg_bits(LMS7002MCSR::CMIX_BYP_TXTSP, 0);

    return OpStatus::Success;
}

///APPROXIMATE conversion
static constexpr uint32_t maxRSSI = 0x10669;
static float chip_rssi_to_dbfs(uint32_t rssi)
{
    if (rssi == 0)
        rssi = 1;
    return 20 * log10(float(rssi) / maxRSSI);
}

OpStatus LMS7002M::CalibrateTxGain()
{
    if (!controlPort)
    {
        lime::error("No device connected"s);
        return OpStatus::IOFailure;
    }
    OpStatus status;
    int cg_iamp = 1;
    auto registersBackup = BackupRegisterMap();
    status = CalibrateTxGainSetup();
    if (status == OpStatus::Success)
    {
        lime::debug("Calibrating CG_IAMP_TBB: CGEN %.3f MHz, TxTSP %.3f MHz, RxTSP %.3f MHz, HBD_OVR_RXTSP %i",
            GetFrequencyCGEN() / 1e6,
            GetReferenceClk_TSP(TRXDir::Tx) / 1e6,
            GetReferenceClk_TSP(TRXDir::Rx) / 1e6,
            Get_SPI_Reg_bits(LMS7002MCSR::HBD_OVR_RXTSP));
        Modify_SPI_Reg_bits(LMS7002MCSR::CG_IAMP_TBB, cg_iamp);
        uint32_t previousRSSI = GetRSSI();
        lime::debug("CG_IAMP_TBB(%i) RSSI:0x%08X  approx. %+2.2f dBFS", cg_iamp, previousRSSI, chip_rssi_to_dbfs(previousRSSI));

        while (GetRSSI() < 0xFD00)
        {
            ++cg_iamp;
            if (cg_iamp > 63)
                break;

            Modify_SPI_Reg_bits(LMS7002MCSR::CG_IAMP_TBB, cg_iamp);
            const uint32_t rssi = GetRSSI();
            lime::debug("CG_IAMP_TBB(%i) RSSI:0x%08X  approx. %+2.2f dBFS", cg_iamp, rssi, chip_rssi_to_dbfs(rssi));
            if (rssi >= 0xB000) // ~ -3dBFS
                break;
            previousRSSI = rssi;
        }
    }
    RestoreRegisterMap(registersBackup);

    int ind = GetActiveChannelIndex() % 2;

    if (status == OpStatus::Success)
    {
        opt_gain_tbb[ind] = std::clamp(cg_iamp, 1, 63); // can't allow opt_gain_tbb to be 0, it's used in division
        // the search can leave cg_iamp at 64, which the 6 bit CG_IAMP_TBB field would truncate to 0
        Modify_SPI_Reg_bits(LMS7002MCSR::CG_IAMP_TBB, opt_gain_tbb[ind]);
    }
    //logic reset
    Modify_SPI_Reg_bits(LMS7002MCSR::LRST_TX_A, 0);
    Modify_SPI_Reg_bits(LMS7002MCSR::LRST_TX_B, 0);
    Modify_SPI_Reg_bits(LMS7002MCSR::LRST_TX_A, 1);
    Modify_SPI_Reg_bits(LMS7002MCSR::LRST_TX_B, 1);

    return status;
}

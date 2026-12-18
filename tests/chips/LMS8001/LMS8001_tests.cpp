#include <gtest/gtest.h>

#include "chips/LMS8001/LMS8001.h"
#include "comms/SPI/ISPI.h"

#include <map>
#include <memory>
#include <vector>

using namespace lime;

namespace lime {
extern std::vector<const LMS8Parameter*> LMS8parameterList;
}

namespace {

/// @brief LMS8001 registers as a map, the VCO calibration state machine finishes as soon as it is started
class FakeLMS8001_SPI : public ISPI
{
  public:
    OpStatus Transact(const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override
    {
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint16_t address = (MOSI[i] >> 16) & 0x7FFF;
            if (MOSI[i] & (1u << 31))
                Write(address, MOSI[i] & 0xFFFF);
            else if (MISO)
                MISO[i] = registers[MOSI[i] & 0xFFFF];
        }
        return OpStatus::Success;
    }

    void Write(uint16_t address, uint16_t value)
    {
        constexpr uint16_t FCAL_START_BIT = 1 << 12;
        if (address == 0x4002 && (value & FCAL_START_BIT) && calibrationSucceeds)
        {
            // FCAL_START cleared, VCO_SEL_FINAL_VAL, VCO_SEL_FINAL, FREQ_FINAL_VAL, FREQ_FINAL set
            value = (1 << 11) | (calibratedVCOSel << 9) | (1 << 8) | calibratedFreq;
        }
        registers[address] = value;
    }

    std::map<uint16_t, uint16_t> registers;
    bool calibrationSucceeds = true;
    uint16_t calibratedVCOSel = 2;
    uint16_t calibratedFreq = 0x55;
};

class LMS8001_Fixture : public ::testing::Test
{
  protected:
    LMS8001_Fixture()
        : spi(std::make_shared<FakeLMS8001_SPI>())
        , chip(spi)
    {
    }

    uint16_t Get(const LMS8Parameter& param, uint8_t profile = 0) { return chip.Get_SPI_Reg_bits(param, true, 0, profile); }
    void Set(const LMS8Parameter& param, uint16_t value, uint8_t profile = 0)
    {
        ASSERT_EQ(chip.Modify_SPI_Reg_bits(param, value, true, 0, profile), OpStatus::Success);
    }

    std::shared_ptr<FakeLMS8001_SPI> spi;
    LMS8001 chip;
};

} // namespace

TEST(LMS8001, EveryParameterIsFoundByItsName)
{
    for (const LMS8Parameter* param : LMS8parameterList)
        EXPECT_EQ(LMS8001::FindParameter(param->name), param) << param->name;
    EXPECT_EQ(LMS8001::FindParameter("NO_SUCH_PARAMETER"), nullptr);
}

TEST_F(LMS8001_Fixture, TemperatureCalibrationMakesTheCodeReadAsTheTemperature)
{
    chip.CalibrateTemperatureSensor(113, 25.5);
    EXPECT_NEAR(chip.TemperatureFromCode(113), 25.5, 1e-9);

    chip.ResetTemperatureSensorCalibration();
    EXPECT_EQ(chip.GetTemperatureSensorOffset(), LMS8001::TEMPSENS_T0_DEFAULT);
}

TEST_F(LMS8001_Fixture, TemperatureMeasurementRestoresTheSensorEnables)
{
    Set(TEMP_READ, 100);
    Set(TEMP_SENS_EN, 0);
    Set(TEMP_SENS_CLKEN, 1);
    Set(PLL_XBUF_EN, 0);

    uint16_t code = 0;
    ASSERT_EQ(chip.MeasureTemperatureCode(code), OpStatus::Success);
    EXPECT_EQ(code, 100);
    EXPECT_EQ(Get(TEMP_START_CONV), 1);
    EXPECT_EQ(Get(TEMP_SENS_EN), 0);
    EXPECT_EQ(Get(TEMP_SENS_CLKEN), 1);
    EXPECT_EQ(Get(PLL_XBUF_EN), 0);
}

TEST_F(LMS8001_Fixture, QuadratureDividerIsEnabledWhileAnyLOOutputDividesBy2)
{
    constexpr uint8_t profile = 3;
    for (const LMS8Parameter* div1 :
        { &PLL_LODIST_FSP_OUT02_n, &PLL_LODIST_FSP_OUT12_n, &PLL_LODIST_FSP_OUT22_n, &PLL_LODIST_FSP_OUT32_n })
        Set(*div1, 1, profile);

    ASSERT_EQ(chip.SetLOOutputDivideBy2(2, true, profile), OpStatus::Success);
    EXPECT_EQ(Get(PLL_LODIST_FSP_OUT22_n, profile), 0);
    EXPECT_EQ(Get(PLL_LODIST_EN_DIV2IQ_n, profile), 1);
    EXPECT_EQ(Get(PLL_LODIST_EN_DIV2IQ_n, 0), 0) << "other profiles are not touched";

    ASSERT_EQ(chip.SetLOOutputDivideBy2(2, false, profile), OpStatus::Success);
    EXPECT_EQ(Get(PLL_LODIST_FSP_OUT22_n, profile), 1);
    EXPECT_EQ(Get(PLL_LODIST_EN_DIV2IQ_n, profile), 0);

    EXPECT_NE(chip.SetLOOutputDivideBy2(LMS8001::LO_OUTPUT_COUNT, true, profile), OpStatus::Success);
}

TEST_F(LMS8001_Fixture, FeedForwardDividerSetsItsCoreUnlessDebugged)
{
    ASSERT_EQ(chip.SetFeedForwardDivider(2, 1), OpStatus::Success);
    EXPECT_EQ(Get(FF_MOD_n, 1), 2);
    EXPECT_EQ(Get(FFCORE_MOD_n, 1), 2);
    EXPECT_EQ(Get(FFDIV_SEL_n, 1), 1);
    EXPECT_EQ(Get(PLL_EN_FFCORE_n, 1), 1);

    ASSERT_EQ(chip.SetFeedForwardDivider(0, 1, false), OpStatus::Success);
    EXPECT_EQ(Get(FF_MOD_n, 1), 0);
    EXPECT_EQ(Get(FFCORE_MOD_n, 1), 2);
    EXPECT_EQ(Get(FFDIV_SEL_n, 1), 1);
    EXPECT_EQ(Get(PLL_EN_FFCORE_n, 1), 0);
}

TEST_F(LMS8001_Fixture, FrequenciesFollowTheDividers)
{
    chip.SetReferenceClock_MHz(40);
    Set(INTMOD_n, 100);
    Set(FRACMODL_n, 0);
    Set(FRACMODH_n, 8); // 0.5
    Set(PLL_EN_FB_PDIV2_n, 0);
    Set(FF_MOD_n, 1);
    EXPECT_DOUBLE_EQ(chip.GetVCOFrequency(0), 4.02e9);
    EXPECT_DOUBLE_EQ(chip.GetPLLFrequency(0), 2.01e9);

    Set(PLL_LODIST_EN_OUT1_n, 1);
    Set(PLL_LODIST_FSP_OUT12_n, 1);
    EXPECT_DOUBLE_EQ(chip.GetLOOutputFrequency(1, 0), 2.01e9);
    Set(PLL_LODIST_FSP_OUT12_n, 0);
    EXPECT_DOUBLE_EQ(chip.GetLOOutputFrequency(1, 0), 1.005e9);
    Set(PLL_LODIST_EN_OUT1_n, 0);
    EXPECT_EQ(chip.GetLOOutputFrequency(1, 0), 0);

    Set(FLOCK_N_n, 400);
    EXPECT_DOUBLE_EQ(chip.GetFastLockTime(0), 10e-6);
}

TEST_F(LMS8001_Fixture, TuneVCOAppliesTheCalibrationAndRestoresTheProfileSelection)
{
    constexpr uint8_t profile = 5;
    chip.SetReferenceClock_MHz(40);
    Set(PLL_CFG_SEL0, 0x123);
    Set(PLL_CFG_SEL1, 0x456);
    Set(PLL_CFG_SEL2, 0x789);
    Set(PLL_CFG_INT_SEL, 2);
    Set(INTMOD_EN_n, 0, profile);

    ASSERT_EQ(chip.TuneVCO(4.5e9, profile), OpStatus::Success);
    EXPECT_EQ(Get(INTMOD_n, profile), 112);
    EXPECT_EQ(Get(FRACMODH_n, profile), 8);
    EXPECT_EQ(Get(FRACMODL_n, profile), 0);
    EXPECT_EQ(Get(VCO_SEL_n, profile), spi->calibratedVCOSel);
    EXPECT_EQ(Get(VCO_FREQ_n, profile), spi->calibratedFreq);
    EXPECT_EQ(Get(PLL_RSTN), 1);
    EXPECT_EQ(Get(PLL_CALIBRATION_EN), 0);
    EXPECT_EQ(Get(PLL_LODIST_EN_BIAS_n, profile), 1);

    EXPECT_EQ(Get(PLL_CFG_SEL0), 0x123);
    EXPECT_EQ(Get(PLL_CFG_SEL1), 0x456);
    EXPECT_EQ(Get(PLL_CFG_SEL2), 0x789);
    EXPECT_EQ(Get(PLL_CFG_INT_SEL), 2);
}

TEST_F(LMS8001_Fixture, FailedTuneVCORestoresTheProfileSelection)
{
    spi->calibrationSucceeds = false;
    Set(PLL_CFG_SEL0, 0x123);
    Set(PLL_CFG_INT_SEL, 2);

    EXPECT_NE(chip.TuneVCO(4.5e9, 1), OpStatus::Success);
    EXPECT_EQ(Get(PLL_CFG_SEL0), 0x123);
    EXPECT_EQ(Get(PLL_CFG_INT_SEL), 2);
    EXPECT_EQ(Get(PLL_CALIBRATION_EN), 0);
}

TEST_F(LMS8001_Fixture, ResetPLLProfileSelectionWritesTheDefaults)
{
    Set(PLL_CFG_SEL0, 0x123);
    Set(PLL_CFG_INT_SEL, 2);
    ASSERT_EQ(chip.ResetPLLProfileSelection(), OpStatus::Success);
    EXPECT_EQ(Get(PLL_CFG_SEL0), PLL_CFG_SEL0.defaultValue);
    EXPECT_EQ(Get(PLL_CFG_SEL1), PLL_CFG_SEL1.defaultValue);
    EXPECT_EQ(Get(PLL_CFG_SEL2), PLL_CFG_SEL2.defaultValue);
    EXPECT_EQ(Get(PLL_CFG_INT_SEL), PLL_CFG_INT_SEL.defaultValue);
}

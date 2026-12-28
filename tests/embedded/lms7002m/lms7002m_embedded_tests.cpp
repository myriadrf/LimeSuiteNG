#include "lms7002m_embedded_tests.h"

#include <array>

#include "limesuiteng/embedded/lms7002m/lms7002m.h"

#include "lms7002m/csr_data.h"
#include "lms7002m/spi.h"

using namespace lime::testing;

lms7002m_embedded::lms7002m_embedded()
{
}

void lms7002m_embedded::SetUp()
{
    lms7002m_hooks hooks{};
    memset(&hooks, 0, sizeof(hooks));

    hooks.spi16_userData = &spi_stub;
    hooks.spi16_transact = LMS7002M_SPI_STUB::spi16_transact;

    chip = lms7002m_create(&hooks);
    ASSERT_NE(chip, nullptr);
}

void lms7002m_embedded::TearDown()
{
    lms7002m_destroy(chip);
}

TEST_F(lms7002m_embedded, lms7002m_spi_write_ValueIsCorrect)
{
    const uint16_t writeAddr = 0x0020;
    const uint16_t writeValue = 0xABCD;
    spi_stub.registers[0][writeAddr] = 0xFFFF;
    lms7002m_spi_write(chip, writeAddr, writeValue);
    ASSERT_EQ(spi_stub.registers[0][writeAddr], writeValue);
}

TEST_F(lms7002m_embedded, lms7002m_spi_read_ValueIsCorrect)
{
    const uint16_t readAddr = 0x0020;
    spi_stub.registers[0][readAddr] = 0xFFFD;
    const uint16_t readValue = lms7002m_spi_read(chip, readAddr);
    ASSERT_EQ(readValue, spi_stub.registers[0][readAddr]);
}

TEST_F(lms7002m_embedded, lms7002m_spi_modify_ValueIsCorrect)
{
    const uint16_t addr = 0x0020;
    spi_stub.registers[0][addr] = 0x00FD;
    lms7002m_spi_modify(chip, addr, 12, 8, 0xA);
    ASSERT_EQ(spi_stub.registers[0][addr], 0x0AFD);
}

TEST_F(lms7002m_embedded, lms7002m_create_DoesNotModifyRegisters)
{
    ASSERT_EQ(spi_stub.writeCount, 0);
    ASSERT_EQ(spi_stub.readCount, 0);
}

TEST_F(lms7002m_embedded, lms7002m_destroy_DoesNotModifyRegisters)
{
    lms7002m_destroy(chip);
    chip = nullptr;
    ASSERT_EQ(spi_stub.writeCount, 0);
    ASSERT_EQ(spi_stub.readCount, 0);
}

TEST_F(lms7002m_embedded, ReferenceClock_SetGet_Matches)
{
    uint64_t testValue = 10e6;
    lime_Result result = lms7002m_set_reference_clock(chip, testValue);
    ASSERT_EQ(result, lime_Result_Success);
    uint64_t getValue = lms7002m_get_reference_clock(chip);
    ASSERT_EQ(getValue, testValue);
}

TEST_F(lms7002m_embedded, SetActiveChannel_ReportCorrectValue)
{
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    ASSERT_EQ(spi_stub.Get(0, LMS7002M_MAC), 1);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_B), lime_Result_Success);
    ASSERT_EQ(spi_stub.Get(0, LMS7002M_MAC), 2);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_AB), lime_Result_Success);
    ASSERT_EQ(spi_stub.Get(0, LMS7002M_MAC), 3);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_SXR), lime_Result_Success);
    ASSERT_EQ(spi_stub.Get(0, LMS7002M_MAC), 1);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_SXT), lime_Result_Success);
    ASSERT_EQ(spi_stub.Get(0, LMS7002M_MAC), 2);
}

TEST_F(lms7002m_embedded, GetActiveChannel_ReportCorrectValue)
{
    spi_stub.Set(0, LMS7002M_MAC, 1);
    ASSERT_EQ(lms7002m_get_active_channel(chip), LMS7002M_CHANNEL_A);
    spi_stub.Set(0, LMS7002M_MAC, 2);
    ASSERT_EQ(lms7002m_get_active_channel(chip), LMS7002M_CHANNEL_B);
    spi_stub.Set(0, LMS7002M_MAC, 3);
    ASSERT_EQ(lms7002m_get_active_channel(chip), LMS7002M_CHANNEL_AB);
    spi_stub.Set(0, LMS7002M_MAC, 1);
    ASSERT_EQ(lms7002m_get_active_channel(chip), LMS7002M_CHANNEL_SXR);
    spi_stub.Set(0, LMS7002M_MAC, 2);
    ASSERT_EQ(lms7002m_get_active_channel(chip), LMS7002M_CHANNEL_SXT);
}

TEST_F(lms7002m_embedded, lms7002m_tune_cgen_vco_ComparatorFail_ReportError)
{
    // Setting LMS7002M_VCO_CMPHO_CGEN, LMS7002M_VCO_CMPLO_CGEN values
    spi_stub.Set(0, { 0x008C, 13, 12 }, 0);
    ASSERT_NE(lms7002m_tune_cgen_vco(chip), lime_Result_Success);

    spi_stub.Set(0, { 0x008C, 13, 12 }, 1);
    ASSERT_NE(lms7002m_tune_cgen_vco(chip), lime_Result_Success);

    spi_stub.Set(0, { 0x008C, 13, 12 }, 3);
    ASSERT_NE(lms7002m_tune_cgen_vco(chip), lime_Result_Success);
}

TEST_F(lms7002m_embedded, lms7002m_tune_cgen_vco_ComparatorOk_ReportSuccess)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2);
    ASSERT_EQ(lms7002m_tune_cgen_vco(chip), lime_Result_Success);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_cgen_SetInvalidFreq_ReportError)
{
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 0), lime_Result_InvalidValue);
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 641e6), lime_Result_OutOfRange);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_cgen_SetValidFreq_ReportSuccess)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // allow tune success
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 122.88e6), lime_Result_Success);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_cgen_SetValidFreq_TuneFails_ReportError)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 0); // force tune failure
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 122.88e6), lime_Result_Error);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_cgen_SetGet_ValueMatch)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force tune success
    uint64_t expectedFreq = 122880000;
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, expectedFreq), lime_Result_Success);
    EXPECT_NEAR(lms7002m_get_frequency_cgen(chip), expectedFreq, 10);
}

TEST_F(lms7002m_embedded, lms7002m_set_nco_frequencies_SetGet_ValuesMatch)
{
    std::array<uint32_t, 16> freqs;
    for (size_t i = 0; i < freqs.size(); ++i)
        freqs[i] = i * 1e3;

    bool isTx = true;
    const int16_t phaseOffset = 123;
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_nco_frequencies(chip, isTx, freqs.data(), freqs.size(), phaseOffset), lime_Result_Success);

    std::array<uint32_t, 16> freqs_readback{};
    int16_t phaseOffset_readback{ 0 };
    ASSERT_EQ(lms7002m_get_nco_frequencies(chip, isTx, freqs_readback.data(), freqs_readback.size(), &phaseOffset_readback),
        lime_Result_Success);

    ASSERT_EQ(freqs_readback, freqs);
    ASSERT_EQ(phaseOffset_readback, phaseOffset);
}

TEST_F(lms7002m_embedded, lms7002m_set_nco_phases_SetGet_ValuesMatch)
{
    std::array<int16_t, 16> pho;
    for (size_t i = 0; i < pho.size(); ++i)
        pho[i] = -32768 + i * (65535 / 16);

    bool isTx = true;
    const uint32_t freqOffset = 123456;
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_nco_phases(chip, isTx, pho.data(), pho.size(), freqOffset), lime_Result_Success);

    std::array<int16_t, 16> pho_readback{};
    uint32_t freqOffset_readback{ 0 };
    ASSERT_EQ(
        lms7002m_get_nco_phases(chip, isTx, pho_readback.data(), pho_readback.size(), &freqOffset_readback), lime_Result_Success);

    ASSERT_EQ(pho_readback, pho);
    ASSERT_EQ(freqOffset, freqOffset);
}

TEST_F(lms7002m_embedded, lms7002m_set_gfir_coefficients_SetGet_ValuesMatch)
{
    std::array<int16_t, 120> coefs;
    for (size_t i = 0; i < coefs.size(); ++i)
        coefs[i] = -32768 + i * (65536 / 120);

    bool isTx = true;
    spi_stub.Set(0, LMS7002M_HBI_OVR_TXTSP, 4); // gfir coefficients count is dictated by oversampling
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_gfir_coefficients(chip, isTx, 2, coefs.data(), coefs.size()), lime_Result_Success);

    std::array<int16_t, 120> coefs_readback{};
    ASSERT_EQ(lms7002m_get_gfir_coefficients(chip, isTx, 2, coefs_readback.data(), coefs_readback.size()), lime_Result_Success);

    ASSERT_EQ(coefs_readback, coefs);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_sx_SetGet_ValueMatch)
{
    spi_stub.Set(0, { 0x0123, 13, 12 }, 2); // force tune success
    uint64_t expectedFreq = 1400000000;
    bool isTx = false;
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, isTx, expectedFreq), lime_Result_Success);
    EXPECT_NEAR(lms7002m_get_frequency_sx(chip, isTx), expectedFreq, 10);
}

static uint64_t ToQ20(double hz)
{
    return static_cast<uint64_t>(hz * (1 << 20) + 0.5);
}

static double FromQ20(uint64_t q20)
{
    return static_cast<double>(q20) / (1 << 20);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_sx_q20_FractionalFrequency_NearestPLLStep)
{
    spi_stub.Set(0, { 0x0123, 13, 12 }, 2); // force tune success
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720000), lime_Result_Success);
    // from the lowest LO to the highest, with and without EN_DIV2_DIVPROG
    for (const double freq : { 30000000.3, 35123456.789, 70000000.45, 433920000.123, 1400000000.5, 2450000000.7, 3800000000.9 })
    {
        ASSERT_EQ(lms7002m_set_frequency_sx_q20(chip, false, ToQ20(freq)), lime_Result_Success) << freq;
        const int div2 = spi_stub.Get(0, LMS7002M_EN_DIV2_DIVPROG);
        const int div_loch = spi_stub.Get(0, LMS7002M_DIV_LOCH);
        const double step = 30720000.0 * (1 << div2) / (1 << 20) / (2 << div_loch);
        EXPECT_NEAR(FromQ20(lms7002m_get_frequency_sx_q20(chip, false)), freq, step / 2 + 1e-5) << freq;
    }
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_sx_q20_SubHzChange_ChangesFrequency)
{
    spi_stub.Set(0, { 0x0123, 13, 12 }, 2); // force tune success
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720000), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_frequency_sx_q20(chip, false, ToQ20(35000000.0)), lime_Result_Success);
    const double first = FromQ20(lms7002m_get_frequency_sx_q20(chip, false));
    ASSERT_EQ(lms7002m_set_frequency_sx_q20(chip, false, ToQ20(35000000.5)), lime_Result_Success);
    const double second = FromQ20(lms7002m_get_frequency_sx_q20(chip, false));
    EXPECT_NEAR(second - first, 0.5, 0.25);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_sx_q20_SetReadback_KeepsRegisters)
{
    spi_stub.Set(0, { 0x0123, 13, 12 }, 2); // force tune success
    // reference clock not divisible by the output divider, so that the readback is rounded
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720001), lime_Result_Success);
    for (uint64_t freq = 30000000; freq < 3800000000; freq += 37654321)
    {
        ASSERT_EQ(lms7002m_set_frequency_sx(chip, false, freq), lime_Result_Success);
        const uint16_t frac = spi_stub.registers[0][0x011D];
        const uint16_t integer = spi_stub.registers[0][0x011E];
        ASSERT_EQ(lms7002m_set_frequency_sx_q20(chip, false, lms7002m_get_frequency_sx_q20(chip, false)), lime_Result_Success);
        ASSERT_EQ(spi_stub.registers[0][0x011D], frac) << freq;
        ASSERT_EQ(spi_stub.registers[0][0x011E], integer) << freq;
    }
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_sx_OutOfRange_ReportError)
{
    spi_stub.Set(0, { 0x0123, 13, 12 }, 2); // force tune success
    // the last ones would wrap into the valid range if the fixed point conversion or the VCO calculation overflowed
    for (const uint64_t freq :
        { uint64_t(0), uint64_t(1000000), uint64_t(4000000000), (uint64_t(1) << 44) + 1400000000, ~uint64_t(0) })
        EXPECT_NE(lms7002m_set_frequency_sx(chip, false, freq), lime_Result_Success) << freq;
    EXPECT_NE(lms7002m_set_frequency_sx_q20(chip, false, (uint64_t(1) << 63) + ToQ20(1400000000)), lime_Result_Success);
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_cgen_q20_FractionalFrequency_NearestPLLStep)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force tune success
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720000), lime_Result_Success);
    for (const double freq : { 4000000.3, 7654321.123, 30720000.5, 122880000.25, 491520000.75, 639999999.9 })
    {
        ASSERT_EQ(lms7002m_set_frequency_cgen_q20(chip, ToQ20(freq)), lime_Result_Success) << freq;
        const double step = 30720000.0 / (1 << 20) / (2 * (spi_stub.Get(0, LMS7002M_DIV_OUTCH_CGEN) + 1));
        const uint64_t readback = lms7002m_get_frequency_cgen_q20(chip);
        EXPECT_NEAR(FromQ20(readback), freq, step / 2 + 1e-5) << freq;

        const uint16_t frac = spi_stub.registers[0][0x0087];
        const uint16_t integer = spi_stub.registers[0][0x0088];
        ASSERT_EQ(lms7002m_set_frequency_cgen_q20(chip, readback), lime_Result_Success);
        EXPECT_EQ(spi_stub.registers[0][0x0087], frac) << freq;
        EXPECT_EQ(spi_stub.registers[0][0x0088], integer) << freq;
    }
}

TEST_F(lms7002m_embedded, lms7002m_set_frequency_cgen_q20_OutOfRange_ReportError)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force tune success
    EXPECT_EQ(lms7002m_set_frequency_cgen_q20(chip, 0), lime_Result_InvalidValue);
    EXPECT_NE(lms7002m_set_frequency_cgen_q20(chip, 1), lime_Result_Success);
    EXPECT_EQ(lms7002m_set_frequency_cgen_q20(chip, ToQ20(640000000) + 1), lime_Result_OutOfRange);
    EXPECT_EQ(lms7002m_set_frequency_cgen_q20(chip, ~uint64_t(0)), lime_Result_OutOfRange);
}

TEST_F(lms7002m_embedded, lms7002m_get_sample_rate_q20_FollowsFractionalCGEN)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force tune success
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720000), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_interface_frequency_q20(chip, ToQ20(8000001.0), 0, 0), lime_Result_Success);
    // ADC runs at CGEN / 4, decimation by 2
    EXPECT_NEAR(FromQ20(lms7002m_get_sample_rate_q20(chip, false, LMS7002M_CHANNEL_A)), 8000001.0 / 8, 0.05);
    EXPECT_EQ(lms7002m_get_sample_rate(chip, false, LMS7002M_CHANNEL_A), 1000000u);
}

TEST_F(lms7002m_embedded, lms7002m_set_nco_frequency_q20_FractionalFrequency_NearestNCOStep)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force tune success
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720000), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    spi_stub.Set(0, LMS7002M_EN_ADCCLKH_CLKGN, 1); // TxTSP clock is CGEN
    for (const double cgen : { 8000000.7, 122880000.0, 639999999.3 })
    {
        ASSERT_EQ(lms7002m_set_frequency_cgen_q20(chip, ToQ20(cgen)), lime_Result_Success);
        const double tsp = FromQ20(lms7002m_get_reference_clock_tsp_q20(chip, true));
        const double step = tsp / 4294967296.0;
        for (const double freq : { 0.0, 0.3, 1000.123, 1234567.891, 3999999.9, tsp / 2 })
        {
            ASSERT_EQ(lms7002m_set_nco_frequency_q20(chip, true, 3, ToQ20(freq)), lime_Result_Success) << cgen << " " << freq;
            const uint32_t fcw = (static_cast<uint32_t>(spi_stub.registers[0][0x0248]) << 16) | spi_stub.registers[0][0x0249];
            EXPECT_NEAR(fcw * step, freq, step / 2 + 2e-6) << cgen << " " << freq;
            const uint64_t readback = lms7002m_get_nco_frequency_q20(chip, true, 3);
            EXPECT_NEAR(FromQ20(readback), fcw * step, 2e-6) << cgen << " " << freq;

            ASSERT_EQ(lms7002m_set_nco_frequency_q20(chip, true, 3, readback), lime_Result_Success);
            EXPECT_EQ((static_cast<uint32_t>(spi_stub.registers[0][0x0248]) << 16) | spi_stub.registers[0][0x0249], fcw);
        }
        EXPECT_EQ(lms7002m_set_nco_frequency_q20(chip, true, 3, ToQ20(tsp / 2 + 0.001)), lime_Result_OutOfRange);
        EXPECT_EQ(lms7002m_set_nco_frequency_q20(chip, true, 3, ~uint64_t(0)), lime_Result_OutOfRange);
    }
}

TEST_F(lms7002m_embedded, lms7002m_set_nco_frequencies_q20_SetGet_ValuesMatch)
{
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force tune success
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 122880000), lime_Result_Success);
    std::array<uint64_t, 16> freqs;
    for (size_t i = 0; i < freqs.size(); ++i)
        freqs[i] = ToQ20(i * 1000.25);
    ASSERT_EQ(lms7002m_set_nco_frequencies_q20(chip, true, freqs.data(), freqs.size(), 123), lime_Result_Success);

    std::array<uint64_t, 16> readback{};
    int16_t phaseOffset{ 0 };
    ASSERT_EQ(lms7002m_get_nco_frequencies_q20(chip, true, readback.data(), readback.size(), &phaseOffset), lime_Result_Success);
    for (size_t i = 0; i < freqs.size(); ++i)
        EXPECT_NEAR(FromQ20(readback[i]), FromQ20(freqs[i]), 0.02);
    EXPECT_EQ(phaseOffset, 123);

    const std::array<int16_t, 16> pho{};
    ASSERT_EQ(lms7002m_set_nco_phases_q20(chip, true, pho.data(), pho.size(), ToQ20(5000.5)), lime_Result_Success);
    std::array<int16_t, 16> phoReadback{};
    uint64_t offset = 0;
    ASSERT_EQ(lms7002m_get_nco_phases_q20(chip, true, phoReadback.data(), phoReadback.size(), &offset), lime_Result_Success);
    EXPECT_NEAR(FromQ20(offset), 5000.5, 0.02);
}

// TX calibration used to crash with a division by zero when the measured
// RSSI is 0, for example with no signal present (issue #156). The stub
// reads RSSI registers as 0, which exercises exactly that condition.
TEST_F(lms7002m_embedded, lms7002m_calibrate_tx_ZeroRssi_FailsInsteadOfCrashing)
{
    ASSERT_EQ(lms7002m_set_reference_clock(chip, 30720000), lime_Result_Success);
    ASSERT_EQ(lms7002m_set_active_channel(chip, LMS7002M_CHANNEL_A), lime_Result_Success);
    spi_stub.Set(0, { 0x008C, 13, 12 }, 2); // force CGEN tune success
    spi_stub.Set(0, { 0x0123, 13, 12 }, 2); // force SX RX tune success
    spi_stub.Set(1, { 0x0123, 13, 12 }, 2); // force SX TX tune success
    spi_stub.Set(0, { 0x0103, 11, 10 }, 1); // select Tx BAND1
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1400000000), lime_Result_Success);

    const lime_Result result = lms7002m_calibrate_tx(chip, 5000000, false);

    ASSERT_NE(result, lime_Result_Success);
}

#include <gtest/gtest.h>

#include "chips/LMS7002M/TxIAMPGain.h"

using namespace lime::TxIAMPGain;

namespace {

/// Proportional to the code until it clips
struct SimulatedRSSI {
    double perCode;
    int measurements{ 0 };
    uint32_t operator()(int code)
    {
        ++measurements;
        return static_cast<uint32_t>(std::min(perCode * code, 67000.0));
    }
};

} // namespace

TEST(TxIAMPGain, FindsIdealCodeFromAnyStart)
{
    for (double ideal : { 2.0, 3.4, 6.7, 14.0, 21.0, 40.0, 60.0 })
    {
        for (int start = 0; start <= 70; ++start)
        {
            SimulatedRSSI rssi{ targetRSSI / ideal };
            const auto result = MeasureIdealCode(start, rssi);
            ASSERT_TRUE(result.has_value()) << ideal << " from " << start;
            EXPECT_NEAR(*result, ideal, 0.01 * ideal) << ideal << " from " << start;
            EXPECT_LE(rssi.measurements, 7) << ideal << " from " << start;
        }
    }
}

TEST(TxIAMPGain, GoodStartNeedsOneMeasurement)
{
    SimulatedRSSI rssi{ targetRSSI / 14.0 };
    EXPECT_TRUE(MeasureIdealCode(13, rssi).has_value());
    EXPECT_EQ(rssi.measurements, 1);
}

TEST(TxIAMPGain, IdealCodeOutOfRangeIsLimited)
{
    SimulatedRSSI weak{ targetRSSI / 100.0 };
    const auto high = MeasureIdealCode(10, weak);
    ASSERT_TRUE(high.has_value());
    EXPECT_EQ(SelectCode(*high, 10), maxCode);

    SimulatedRSSI strong{ 2 * targetRSSI };
    const auto low = MeasureIdealCode(10, strong);
    ASSERT_TRUE(low.has_value());
    EXPECT_EQ(SelectCode(*low, 10), minCode);
}

TEST(TxIAMPGain, UnresponsiveRSSIGivesNoResult)
{
    EXPECT_FALSE(MeasureIdealCode(14, [](int) { return 100u; }).has_value());
    EXPECT_FALSE(MeasureIdealCode(14, [](int) { return 0u; }).has_value());
    EXPECT_FALSE(MeasureIdealCode(14, [](int) { return 16000u; }).has_value()); // noise
}

TEST(TxIAMPGain, SelectedCodeDoesNotAlternate)
{
    // small changes around the middle between two codes keep whichever was selected first
    for (int first : { 13, 14 })
        for (double ideal : { 13.49, 13.51, 13.4, 13.6 })
            EXPECT_EQ(SelectCode(ideal, first), first);

    EXPECT_EQ(SelectCode(13.8, 13), 14);
    EXPECT_EQ(SelectCode(13.2, 14), 13);
    EXPECT_EQ(SelectCode(7.0, 14), 7);
    EXPECT_EQ(SelectCode(7.3, 0), 7); // 0 is not a valid code to keep
    EXPECT_EQ(SelectCode(0.4, 0), 1);
}

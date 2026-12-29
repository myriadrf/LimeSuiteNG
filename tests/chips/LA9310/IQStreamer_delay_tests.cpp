#include <gtest/gtest.h>

#include <iterator>

#include "chips/LA9310/firmware/IQStreamer.h"

using namespace lime;

// Group delays of the VSPA firmware's filter cascades, in converter samples, for oversampling x1..x128. The x1-x16
// values were confirmed on a LimeSDR-Micro with frontendDelayTest: before the firmware compensated them, the loopback
// delay grew with the oversampling by these amounts.
TEST(LA9310_IQStreamer, OversamplerDelay)
{
    const double rx[] = { 0, 3.5, 2.5, 16.5, 12.5, 68.5, 52.5, 276.5 };
    const double tx[] = { 0, 15.5, 31.5, 78.5, 157.5, 405.5, 661.5, 1413.5 };
    for (uint32_t pow2 = 0; pow2 < std::size(rx); ++pow2)
    {
        EXPECT_DOUBLE_EQ(LA9310_IQStreamer::GetOversamplerDelay(TRXDir::Rx, 1u << pow2), rx[pow2]) << "x" << (1u << pow2);
        EXPECT_DOUBLE_EQ(LA9310_IQStreamer::GetOversamplerDelay(TRXDir::Tx, 1u << pow2), tx[pow2]) << "x" << (1u << pow2);
    }
}

// The default Rx DC tracking window: about 10 ms, within the range the VSPA firmware supports
TEST(LA9310_IQStreamer, RxDCTrackingWindow)
{
    EXPECT_EQ(LA9310_IQStreamer::GetRxDCTrackingWindow(122.88e6), 20u);
    EXPECT_EQ(LA9310_IQStreamer::GetRxDCTrackingWindow(61.44e6), 19u);
    EXPECT_EQ(LA9310_IQStreamer::GetRxDCTrackingWindow(153.6e6), 21u);
    EXPECT_EQ(LA9310_IQStreamer::GetRxDCTrackingWindow(1e3), 12u);
    EXPECT_EQ(LA9310_IQStreamer::GetRxDCTrackingWindow(1e12), 22u);
    EXPECT_EQ(LA9310_IQStreamer::GetRxDCTrackingWindow(0), 22u);
}

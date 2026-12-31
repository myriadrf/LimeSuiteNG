#include <gtest/gtest.h>

#include "chips/LA9310/firmware/RxAGC_LA9310.h"

#include <chrono>

using namespace lime;
using namespace std::chrono_literals;

TEST(RxAGC_LA9310, DefaultConfigIsAcceptedByFirmware)
{
    const rx_agc_config_payload payload = RxAGC_LA9310::ToPayload(IRxAGC::Config());
    EXPECT_EQ(payload.channels, 0u);
    EXPECT_LE(payload.high_dbfs, -1);
    EXPECT_LT(payload.target_dbfs, payload.high_dbfs);
    EXPECT_LT(payload.low_dbfs, payload.target_dbfs);
    EXPECT_GE(payload.low_dbfs, RX_AGC_PEAK_MIN_DBFS);
    EXPECT_GE(payload.gain_min_db, RX_AGC_GAIN_MIN_DB);
    EXPECT_LE(payload.gain_max_db, RX_AGC_GAIN_MAX_DB);
    EXPECT_GE(payload.window_us, static_cast<uint32_t>(RX_AGC_WINDOW_MIN_US));
    EXPECT_LE(payload.window_us, static_cast<uint32_t>(RX_AGC_WINDOW_MAX_US));
    EXPECT_LE(payload.settle_us, static_cast<uint32_t>(RX_AGC_SETTLE_MAX_US));
    EXPECT_EQ(payload.decay_windows, 250u);
}

TEST(RxAGC_LA9310, DecayTimeIsAtLeastOneWindow)
{
    IRxAGC::Config config;
    config.window = 1000us;
    config.decayTime = 10us;
    EXPECT_EQ(RxAGC_LA9310::ToPayload(config).decay_windows, 1u);
    config.window = 0us;
    EXPECT_EQ(RxAGC_LA9310::ToPayload(config).decay_windows, 10u);
}

TEST(RxAGC_LA9310, NegativeTimesAreNotWrapped)
{
    IRxAGC::Config config;
    config.window = -5us;
    config.settleTime = -5us;
    const rx_agc_config_payload payload = RxAGC_LA9310::ToPayload(config);
    EXPECT_EQ(payload.window_us, 0u);
    EXPECT_EQ(payload.settle_us, 0u);
}

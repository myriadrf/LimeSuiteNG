#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "limesuiteng/RFSOCDescriptor.h"

using namespace lime;
using namespace std::literals::string_literals;

namespace {

RFSOCDescriptor MakeDescriptor()
{
    RFSOCDescriptor soc;
    soc.pathNames[TRXDir::Rx] = { "None"s, "High"s, "Low"s, "Wide"s, "LB1"s };
    soc.antennaRange[TRXDir::Rx]["High"s] = { 3.3e9, 3.8e9 };
    soc.antennaRange[TRXDir::Rx]["Low"s] = { 0.3e9, 2.2e9 };
    soc.antennaRange[TRXDir::Rx]["Wide"s] = { 0.7e9, 2.6e9 };
    return soc;
}

} // namespace

TEST(AntennaResponse, EvaluatesChebyshevPolynomialOfLogFrequency)
{
    const AntennaResponse response{ { 100e6, 400e6 }, { 100e6, 400e6 }, { 1, 2, 3, 4 } };
    // x = -1, 0, 1 at the start, the geometric mean and the end
    EXPECT_NEAR(response.Evaluate(100e6), 1 - 2 + 3 - 4, 1e-9);
    EXPECT_NEAR(response.Evaluate(200e6), 1 - 3, 1e-9);
    EXPECT_NEAR(response.Evaluate(400e6), 1 + 2 + 3 + 4, 1e-9);
    // x = 0.5: T2 = -0.5, T3 = -1
    EXPECT_NEAR(response.Evaluate(200e6 * std::sqrt(2)), 1 + 2 * 0.5 + 3 * -0.5 + 4 * -1, 1e-9);
}

TEST(AntennaResponse, IsNotExtrapolated)
{
    const AntennaResponse response{ { 100e6, 400e6 }, { 150e6, 300e6 }, { 1, 2 } };
    EXPECT_TRUE(std::isnan(response.Evaluate(149e6)));
    EXPECT_FALSE(std::isnan(response.Evaluate(150e6)));
    EXPECT_FALSE(std::isnan(response.Evaluate(300e6)));
    EXPECT_TRUE(std::isnan(response.Evaluate(301e6)));
    EXPECT_TRUE(std::isnan(response.Evaluate(std::nan(""))));
    EXPECT_TRUE(std::isnan(AntennaResponse{}.Evaluate(0)));
}

TEST(SelectAntenna, UsesRecommendedRangesWithoutResponses)
{
    const RFSOCDescriptor soc = MakeDescriptor();
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 500e6), 2);
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 1e9), 2); // both contain it, the narrowest range wins
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 2.45e9), 3);
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 3.5e9), 1);
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 100e6), 2); // none contains it, the closest
}

TEST(SelectAntenna, PrefersStrongestResponse)
{
    RFSOCDescriptor soc = MakeDescriptor();
    const Range<double> domain{ 1e9, 4e9 };
    soc.antennaResponse[TRXDir::Rx]["High"s] = { domain, { 1.5e9, 4e9 }, { 0, 10 } };
    soc.antennaResponse[TRXDir::Rx]["Low"s] = { domain, domain, { 0, -10 } };
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 1.9e9), 2);
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 2.1e9), 1); // outside of its recommended range
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 1.2e9), 2); // the only one with a known response
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Rx, 500e6), 2); // no known response, by the recommended range
}

TEST(SelectAntenna, NothingKnown)
{
    RFSOCDescriptor soc = MakeDescriptor();
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Tx, 1e9), -1);
    soc.pathNames[TRXDir::Tx] = { "None"s, "Band1"s };
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Tx, 1e9), -1);
    // responses and ranges of paths that the board does not have are ignored
    soc.antennaRange[TRXDir::Tx]["Band2"s] = { 0, 4e9 };
    soc.antennaResponse[TRXDir::Tx]["Band2"s] = { { 1e9, 4e9 }, { 1e9, 4e9 }, { 1 } };
    EXPECT_EQ(soc.SelectAntenna(TRXDir::Tx, 1.5e9), -1);
}

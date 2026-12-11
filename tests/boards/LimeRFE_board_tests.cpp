#include <gtest/gtest.h>

#include "boards/LimeRFE/LimeRFE.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>

using namespace lime;

namespace {

/// @brief Answers like the LimeRFE firmware (HW 1v31) does.
class FakeLimeRFE : public ILimeRFE_Comms
{
  public:
    explicit FakeLimeRFE(Link link = Link::Serial)
        : link(link)
    {
    }

    Link GetLink() const override { return link; }

    OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length) override
    {
        packets.emplace_back(request, request + length);
        std::vector<uint8_t> answer(length, 0);
        answer[0] = request[0];
        switch (request[0])
        {
        case 0xD2: // CONFIG
            answer[1] = configResult;
            if (configResult == 0)
                config.assign(request + 1, request + 10);
            break;
        case 0xD1: // MODE
            answer[1] = configResult;
            break;
        case 0xE3: // GET_CONFIG
            for (std::size_t i = 0; i < config.size(); ++i)
                answer[1 + i] = config[i];
            break;
        case 0xA1: // ADC1
            answer[1] = adc1 & 0xFF;
            answer[2] = adc1 >> 8;
            break;
        case 0xA2: // ADC2
            answer[1] = adc2 & 0xFF;
            answer[2] = adc2 >> 8;
            break;
        case 0xA3: // temperature, big endian
            answer[1] = static_cast<uint16_t>(temperature) >> 8;
            answer[2] = static_cast<uint16_t>(temperature) & 0xFF;
            break;
        case 0xB3: // GETGPIO
            answer[1] = 1;
            break;
        }
        std::copy(answer.begin(), answer.end(), reply);
        return OpStatus::Success;
    }

    Link link;
    std::vector<std::vector<uint8_t>> packets;
    std::vector<uint8_t> config = std::vector<uint8_t>(9, 0);
    uint8_t configResult{};
    uint16_t adc1{};
    uint16_t adc2{};
    int16_t temperature{};
};

} // namespace

TEST(LimeRFE, ConfigurePacketLayout)
{
    auto mcu = std::make_shared<FakeLimeRFE>();
    LimeRFE board(mcu);
    LimeRFE::BoardState state;
    state.rxChannel = LimeRFE::Channel::HAM_0145;
    state.txChannel = LimeRFE::Channel::HAM_0435;
    state.rxPort = LimeRFE::Port::TXRX;
    state.txPort = LimeRFE::Port::TX;
    state.mode = LimeRFE::Mode::TXRX;
    state.notch = true;
    state.attenuation = 3;
    state.swrEnable = true;
    state.swrSource = LimeRFE::SWRSource::Cellular;
    ASSERT_EQ(board.Configure(state), OpStatus::Success);
    ASSERT_EQ(mcu->packets.size(), 1u);
    EXPECT_EQ(mcu->packets[0], (std::vector<uint8_t>{ 0xD2, 5, 7, 1, 2, 3, 1, 3, 1, 1, 0, 0, 0, 0, 0, 0 }));

    LimeRFE::BoardState read;
    ASSERT_EQ(board.GetState(read), OpStatus::Success);
    EXPECT_EQ(read, state);
}

TEST(LimeRFE, RefusedConfigurationIsAnError)
{
    auto mcu = std::make_shared<FakeLimeRFE>();
    mcu->configResult = 3; // RX and TX on the same port in TXRX mode
    LimeRFE board(mcu);
    EXPECT_EQ(board.Configure(LimeRFE::BoardState{}), OpStatus::InvalidValue);
    EXPECT_EQ(board.SetMode(LimeRFE::Mode::TXRX), OpStatus::InvalidValue);
    LimeRFE::BoardState state;
    state.attenuation = LimeRFE::AttenuationMaxCode + 1;
    EXPECT_EQ(board.Configure(state), OpStatus::InvalidValue);
    EXPECT_EQ(mcu->packets.size(), 2u); // the bad attenuation is not sent
}

TEST(LimeRFE, ShortPackets)
{
    auto serial = std::make_shared<FakeLimeRFE>(ILimeRFE_Comms::Link::Serial);
    LimeRFE board(serial);
    ASSERT_EQ(board.SetMode(LimeRFE::Mode::RX), OpStatus::Success);
    ASSERT_EQ(board.SetFan(true), OpStatus::Success);
    EXPECT_EQ(serial->packets[0], (std::vector<uint8_t>{ 0xD1, 0 }));
    EXPECT_EQ(serial->packets[1], (std::vector<uint8_t>{ 0xC1, 1 }));

    // Over I2C the firmware only takes MODE as a short packet
    auto i2c = std::make_shared<FakeLimeRFE>(ILimeRFE_Comms::Link::I2C);
    LimeRFE i2cBoard(i2c);
    ASSERT_EQ(i2cBoard.SetMode(LimeRFE::Mode::RX), OpStatus::Success);
    ASSERT_EQ(i2cBoard.SetFan(true), OpStatus::Success);
    EXPECT_EQ(i2c->packets[0].size(), 2u);
    EXPECT_EQ(i2c->packets[1].size(), 16u);
    EXPECT_EQ(i2c->packets[1][1], 1);
}

TEST(LimeRFE, ADCTemperatureAndGPIO)
{
    auto mcu = std::make_shared<FakeLimeRFE>();
    mcu->adc1 = 0x3A5;
    mcu->adc2 = 0x012;
    mcu->temperature = -5;
    LimeRFE board(mcu);
    uint16_t value = 0;
    ASSERT_EQ(board.ReadADC(LimeRFE::ADC::Power, value), OpStatus::Success);
    EXPECT_EQ(value, 0x3A5);
    ASSERT_EQ(board.ReadADC(LimeRFE::ADC::Reflection, value), OpStatus::Success);
    EXPECT_EQ(value, 0x012);
    double temperature = 0;
    ASSERT_EQ(board.ReadTemperature(temperature), OpStatus::Success);
    EXPECT_DOUBLE_EQ(temperature, -5);

    bool level = false;
    ASSERT_EQ(board.GetGPIO(4, level), OpStatus::Success);
    EXPECT_TRUE(level);
    EXPECT_EQ(mcu->packets.back()[1], 4);
    ASSERT_EQ(board.ConfigureGPIO(1, LimeRFE::GPIODirection::Input), OpStatus::Success);
    EXPECT_EQ(mcu->packets.back(), (std::vector<uint8_t>{ 0xB1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 }));
    const std::size_t sent = mcu->packets.size();
    EXPECT_EQ(board.SetGPIO(2, true), OpStatus::InvalidValue);
    EXPECT_EQ(mcu->packets.size(), sent);
}

TEST(LimeRFE, PowerMeterAsLegacyLimeSuite)
{
    const LimeRFE::PowerMeterCalibration none;
    // ADC1 512 -> 2.5 V, ADC2 256 -> 1.25 V; 1 / (21 mV/dB * 2) dB per volt
    auto ext = LimeRFE::ComputePower(512, 256, LimeRFE::SWRSource::External, none);
    EXPECT_NEAR(ext.power_dBm, -87 + 2.5 / 0.042 + 21, 1e-9);
    EXPECT_TRUE(ext.hasReflection);
    EXPECT_NEAR(ext.returnLoss_dB, 1.25 / 0.042, 1e-9);
    EXPECT_NEAR(ext.gamma, std::pow(10, -ext.returnLoss_dB / 20), 1e-12);
    EXPECT_NEAR(ext.swr, (1 + ext.gamma) / (1 - ext.gamma), 1e-12);
    EXPECT_NEAR(ext.power_W, std::pow(10, (ext.power_dBm - 30) / 10), 1e-12);

    auto cell = LimeRFE::ComputePower(512, 256, LimeRFE::SWRSource::Cellular, { 0, 1.5, 0 });
    EXPECT_NEAR(cell.power_dBm, -89 + 2.5 / 0.042 + 25 + 1.5, 1e-9);
    EXPECT_FALSE(cell.hasReflection);

    EXPECT_TRUE(std::isinf(LimeRFE::ComputePower(0, 0, LimeRFE::SWRSource::External, none).swr));
}

TEST(LimeRFE, CalibratePowerMeter)
{
    auto mcu = std::make_shared<FakeLimeRFE>();
    mcu->adc1 = 512;
    mcu->adc2 = 256;
    LimeRFE board(mcu);
    ASSERT_EQ(board.CalibratePowerMeter(LimeRFE::SWRSource::External, 10.0, 15.0), OpStatus::Success);
    LimeRFE::PowerMeasurement m;
    ASSERT_EQ(board.ReadPowerMeter(LimeRFE::SWRSource::External, m), OpStatus::Success);
    EXPECT_NEAR(m.power_dBm, 10.0, 1e-9);
    EXPECT_NEAR(m.returnLoss_dB, 15.0, 1e-9);
    EXPECT_DOUBLE_EQ(board.GetPowerMeterCalibration().cellularPower_dB, 0);
}

TEST(LimeRFE, ChannelForFrequencyAsLegacyLimeSuite)
{
    using C = LimeRFE::Channel;
    using P = LimeRFE::Port;
    EXPECT_EQ(LimeRFE::ChannelForFrequency(145e6, false, P::TXRX), C::HAM_0145);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(600e6, false, P::TXRX), C::WB_1000);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(1800e6, true, P::TX), C::WB_4000);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(5e9, true, P::TX), C::WB_4000);
    // HF and 6 m TX only go out of J5
    EXPECT_EQ(LimeRFE::ChannelForFrequency(14e6, true, P::TX), C::WB_1000);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(14e6, true, P::TXRX_30MHz), C::HAM_0030);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(60e6, true, P::TXRX_30MHz), C::HAM_0070);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(2400e6, true, P::TXRX_30MHz), C::HAM_0030);
    // J5 RX carries the HAM channels up to 435 MHz
    EXPECT_EQ(LimeRFE::ChannelForFrequency(435e6, false, P::TXRX_30MHz), C::HAM_0435);
    EXPECT_EQ(LimeRFE::ChannelForFrequency(920e6, false, P::TXRX_30MHz), C::WB_1000);
}

TEST(LimeRFE, ConfigFileRoundTrip)
{
    LimeRFE::BoardState state;
    state.rxChannel = LimeRFE::Channel::CELL_BAND38;
    state.txChannel = LimeRFE::Channel::CELL_BAND38;
    state.mode = LimeRFE::Mode::TX;
    state.attenuation = 5;
    state.swrEnable = true;
    const LimeRFE::PowerMeterCalibration calibration{ 1.25, -2.5, 0.75 };
    const std::string filename = ::testing::TempDir() + "limerfe_test.ini";
    ASSERT_EQ(LimeRFE::WriteConfigFile(filename, state, calibration), OpStatus::Success);
    LimeRFE::BoardState readState;
    LimeRFE::PowerMeterCalibration readCalibration;
    ASSERT_EQ(LimeRFE::ReadConfigFile(filename, readState, readCalibration), OpStatus::Success);
    std::remove(filename.c_str());
    EXPECT_EQ(readState, state);
    EXPECT_EQ(readCalibration, calibration);
}

TEST(LimeRFE, LegacyConfigFile)
{
    // As the legacy LimeSuite GUI saves it, TX channel -1: the same as RX
    const std::string filename = ::testing::TempDir() + "limerfe_legacy.ini";
    std::ofstream(filename) << "[LimeRFE_Board_Settings]\nchannelIDRX=9\nchannelIDTX=-1\nselPortRX=1\nselPortTX=2\n"
                               "mode=3\nnotchOnOff=0\nattValue=2\nenableSWR=0\nsourceSWR=0\n"
                               "[LimeRFE_GUI_Settings]\nCellularPowerCorrection=0.000000\nPowerCorrection=-3.500000\n"
                               "GammaCorrection=0.000000\n";
    auto mcu = std::make_shared<FakeLimeRFE>();
    LimeRFE board(mcu);
    ASSERT_EQ(board.LoadConfig(filename), OpStatus::Success);
    std::remove(filename.c_str());
    EXPECT_EQ(mcu->packets.at(0), (std::vector<uint8_t>{ 0xD2, 9, 9, 1, 2, 3, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0 }));
    EXPECT_DOUBLE_EQ(board.GetPowerMeterCalibration().power_dB, -3.5);
}

TEST(LimeRFE, PortsAndNotchAsLegacyLimeSuiteGUI)
{
    using C = LimeRFE::Channel;
    using P = LimeRFE::Port;
    EXPECT_EQ(LimeRFE::GetPorts(C::CELL_BAND03, true), std::vector<P>{ P::TXRX });
    EXPECT_EQ(LimeRFE::GetPorts(C::HAM_0070, true), std::vector<P>{ P::TXRX_30MHz });
    EXPECT_EQ(LimeRFE::GetPorts(C::HAM_2400, true), (std::vector<P>{ P::TXRX, P::TX }));
    EXPECT_EQ(LimeRFE::GetPorts(C::HAM_0435, false), (std::vector<P>{ P::TXRX, P::TXRX_30MHz }));
    EXPECT_EQ(LimeRFE::GetPorts(C::WB_4000, false), std::vector<P>{ P::TXRX });
    EXPECT_TRUE(LimeRFE::HasNotch(C::WB_1000));
    EXPECT_FALSE(LimeRFE::HasNotch(C::HAM_0920));
    EXPECT_EQ(LimeRFE::GetChannelGroup(C::HAM_0030), LimeRFE::ChannelGroup::HAM);
    EXPECT_EQ(LimeRFE::GetChannelGroup(C::WB_4000), LimeRFE::ChannelGroup::Wideband);
    EXPECT_EQ(LimeRFE::GetChannelGroup(C::CELL_BAND38), LimeRFE::ChannelGroup::Cellular);
}

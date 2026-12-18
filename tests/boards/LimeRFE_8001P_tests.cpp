#include <gtest/gtest.h>

#include "boards/LimeRFE_8001P/LimeRFE_8001P.h"
#include "chips/LMS8001/LMS8001.h"
#include "chips/SC1905/SC1905.h"
#include "comms/SPI/ISPI.h"

#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

using namespace lime;

namespace {

/// @brief Records the packets and answers them like the board's MCU does.
class FakeComms : public ILimeRFE_Comms
{
  public:
    explicit FakeComms(bool serial)
        : mSerial(serial)
    {
    }

    Link GetLink() const override { return mSerial ? Link::Serial : Link::I2C; }

    OpStatus Transfer(const uint8_t* request, uint8_t* reply, std::size_t length) override
    {
        if (length == 64)
        {
            std::memcpy(reply, request, length);
            return ControlPacket(reply);
        }
        commands.emplace_back(request, request + length);
        std::vector<uint8_t> answer(length, 0);
        if (request[0] == 0x13) // GET_CONFIG_FULL
            std::memcpy(&answer[1], boardState.data(), boardState.size());
        else if (request[0] == 0x12) // SET_CONFIG_FULL
            std::memcpy(boardState.data(), &request[1], boardState.size());
        else if (request[0] == 0x61) // SC1905 message memory: result 0, read data 0xAB 0xCD
        {
            answer[1] = 0xAB;
            answer[2] = 0xCD;
        }
        else
            answer[0] = request[0];
        std::memcpy(reply, answer.data(), length);
        return OpStatus::Success;
    }

    OpStatus ControlPacket(uint8_t* packet)
    {
        packets.emplace_back(packet, packet + 64);
        packet[1] = 1; // completed
        if (packet[0] == (0x80 | 0x26)) // LMS8001 read: answer address + 0x1000
            for (int i = 0; i < packet[2]; ++i)
            {
                const uint16_t address = (packet[8 + i * 2] << 8) | packet[8 + i * 2 + 1];
                const uint16_t value = address + 0x1000;
                // replies are 4 bytes per block: address, value
                packet[8 + i * 4 + 2] = value >> 8;
                packet[8 + i * 4 + 3] = value;
            }
        return OpStatus::Success;
    }

    std::vector<std::vector<uint8_t>> commands;
    std::vector<std::vector<uint8_t>> packets;
    LimeRFE_8001P::RawState boardState{};

  private:
    bool mSerial;
};

class FakeI2C : public II2C
{
  public:
    OpStatus I2CWrite(uint16_t address, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t data_length) override
    {
        log.push_back({ true, address, offset_len, std::vector<uint8_t>(data, data + data_length) });
        return OpStatus::Success;
    }
    OpStatus I2CRead(uint16_t address, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t data_length) override
    {
        log.push_back({ false, address, offset_len, {} });
        for (uint32_t i = 0; i < data_length; ++i)
            data[i] = i < reply.size() ? reply[i] : 0;
        return OpStatus::Success;
    }
    struct Access {
        bool write;
        uint16_t address;
        uint8_t offset_len;
        std::vector<uint8_t> data;
    };
    std::vector<Access> log;
    std::vector<uint8_t> reply;
};

} // namespace

TEST(LimeRFE_8001P, PackStateMatchesBoardLayout)
{
    LimeRFE_8001P::BoardState state;
    state.channels[0].orxAttenuation = 5;
    state.channels[0].daA_B_CTRL = true;
    state.channels[1].txAttenuation = 127;
    state.channels[1].txrx = true;
    state.channels[1].sc1905_RESETn = true;
    state.channels[1].lnaEnable = true;
    state.extPLL_SSENn = true;
    state.activeChannel = 1;

    const LimeRFE_8001P::RawState raw = LimeRFE_8001P::PackState(state);
    EXPECT_EQ(raw[0], 0x08); // EXT_PLL_SSENn
    EXPECT_EQ(raw[1], 0x04); // SC1905_2_RESETn
    EXPECT_EQ(raw[3], 0x20); // LNA2_EN
    EXPECT_EQ(raw[4], 0x0B); // ORX1_ATT = 5 in bits 7..1, DA1_A_B_CTRL in bit 0
    EXPECT_EQ(raw[7], 0xFE); // TX2_ATT = 127
    EXPECT_EQ(raw[8], 0x02); // TXRX_2
    EXPECT_EQ(raw[9], 0x01); // active channel

    const LimeRFE_8001P::BoardState back = LimeRFE_8001P::UnpackState(raw);
    EXPECT_EQ(LimeRFE_8001P::PackState(back), raw);
}

TEST(LimeRFE_8001P, EveryStateBitRoundTrips)
{
    for (std::size_t byte = 0; byte < LimeRFE_8001P::StateSize; ++byte)
        for (int bit = 0; bit < 8; ++bit)
        {
            LimeRFE_8001P::RawState raw{};
            raw[byte] = 1 << bit;
            if ((byte == 1 && bit != 1 && bit != 2) || ((byte == 6 || byte == 7) && bit == 0) || (byte == 2 && bit > 3) ||
                (byte == 8 && bit > 1) || (byte == 9 && bit > 0))
                continue; // unused bits
            EXPECT_EQ(LimeRFE_8001P::PackState(LimeRFE_8001P::UnpackState(raw)), raw) << "byte " << byte << " bit " << bit;
        }
}

TEST(LimeRFE_8001P, ConfigFileRoundTrip)
{
    LimeRFE_8001P::BoardState state;
    state.channels[0].txAttenuation = 17;
    state.channels[1].orxAttenuation = 99;
    state.channels[0].lms8001_RESETn = true;
    state.channels[1].daB_EN = true;
    state.spi2_MCU_DIR_OUT_in = true;
    state.activeChannel = 1;

    const std::string filename = ::testing::TempDir() + "limerfe_8001p_test.ini";
    ASSERT_EQ(LimeRFE_8001P::WriteConfigFile(filename, state), OpStatus::Success);
    LimeRFE_8001P::BoardState read;
    ASSERT_EQ(LimeRFE_8001P::ReadConfigFile(filename, read), OpStatus::Success);
    std::remove(filename.c_str());
    EXPECT_EQ(LimeRFE_8001P::PackState(read), LimeRFE_8001P::PackState(state));
}

TEST(LimeRFE_8001P, LMS8001RoutesSPIToItsChannel)
{
    auto comms = std::make_shared<FakeComms>(true);
    LimeRFE_8001P board(comms);
    LMS8001* chip2 = board.GetLMS8001(1);
    ASSERT_NE(chip2, nullptr);

    ASSERT_EQ(chip2->SPI_write(0x0004, 0x0001), OpStatus::Success);
    // channel select first, then the LMS64C write packet with the command's MSB set
    ASSERT_EQ(comms->commands.size(), 1u);
    EXPECT_EQ(comms->commands[0][0], 0x16);
    EXPECT_EQ(comms->commands[0][1], 1);
    ASSERT_EQ(comms->packets.size(), 1u);
    const auto& wr = comms->packets[0];
    EXPECT_EQ(wr[0], 0xA5);
    EXPECT_EQ(wr[2], 1);
    EXPECT_EQ(wr[8], 0x00); // address without the SPI write flag
    EXPECT_EQ(wr[9], 0x04);
    EXPECT_EQ(wr[10], 0x00);
    EXPECT_EQ(wr[11], 0x01);

    OpStatus status = OpStatus::Error;
    EXPECT_EQ(chip2->SPI_read(0x0123, true, &status), 0x1123);
    EXPECT_EQ(status, OpStatus::Success);
    EXPECT_EQ(comms->commands.size(), 1u); // still routed, no new select
    EXPECT_EQ(comms->packets.back()[0], 0xA6);

    // the other chip makes the board switch the routing
    ASSERT_EQ(board.GetLMS8001(0)->SPI_write(0x0004, 0), OpStatus::Success);
    ASSERT_EQ(comms->commands.size(), 2u);
    EXPECT_EQ(comms->commands[1][0], 0x16);
    EXPECT_EQ(comms->commands[1][1], 0);
}

TEST(LimeRFE_8001P, NoSPIChipsWithoutControlPackets)
{
    LimeRFE_8001P board(std::make_shared<FakeComms>(false));
    EXPECT_FALSE(board.HasSPIPeripherals());
    EXPECT_EQ(board.GetLMS8001(0), nullptr);
    EXPECT_EQ(board.GetADF4002(), nullptr);
}

TEST(LimeRFE_8001P, SetAttenuationReadsModifiesWrites)
{
    auto comms = std::make_shared<FakeComms>(false);
    comms->boardState[4] = 0x01; // DA1_A_B_CTRL set, has to survive
    LimeRFE_8001P board(comms);
    ASSERT_EQ(board.SetORXAttenuation(0, 2.5), OpStatus::Success);
    EXPECT_EQ(comms->boardState[4], (10 << 1) | 1);
    double att = 0;
    ASSERT_EQ(board.GetORXAttenuation(0, att), OpStatus::Success);
    EXPECT_DOUBLE_EQ(att, 2.5);
}

TEST(LimeRFE_8001P, I2CCommandIsWrittenThenRead)
{
    auto i2c = std::make_shared<FakeI2C>();
    i2c->reply = { 0x11, 42, 0x03, 0, 0 }; // GET_INFO reply: firmware 42, hardware 3
    LimeRFE_8001P board(std::make_shared<LimeRFE_I2CComms>(i2c, 0x51));
    LimeRFE_8001P::BoardInfo info;
    ASSERT_EQ(board.GetInfo(info), OpStatus::Success);
    EXPECT_EQ(info.firmwareVersion, 42);
    EXPECT_EQ(info.hardwareVersion, 3);
    ASSERT_EQ(i2c->log.size(), 2u);
    EXPECT_TRUE(i2c->log[0].write);
    EXPECT_EQ(i2c->log[0].address, 0x51);
    EXPECT_EQ(i2c->log[0].offset_len, 0);
    ASSERT_EQ(i2c->log[0].data.size(), LimeRFE_8001P::CommandSize);
    EXPECT_EQ(i2c->log[0].data[0], 0x11);
    EXPECT_FALSE(i2c->log[1].write);
}

TEST(LimeRFE_8001P, LMS8001WriteToAddressZeroStartsAPacket)
{
    auto comms = std::make_shared<FakeComms>(true);
    LimeRFE_8001P board(comms);
    // In a 4 block write packet the firmware turns a non first block to 0x0000 into a read
    const uint32_t mosi[4]{
        1u << 31 | 0x0010u << 16 | 1, 1u << 31 | 0x0011u << 16 | 2, 1u << 31 | 0x0000u << 16 | 3, 1u << 31 | 0x0012u << 16 | 4
    };
    ASSERT_EQ(board.GetLMS8001_SPI(0)->Transact(mosi, nullptr, 4), OpStatus::Success);
    ASSERT_EQ(comms->packets.size(), 2u);
    EXPECT_EQ(comms->packets[0][2], 2); // 0x0010, 0x0011
    EXPECT_EQ(comms->packets[1][2], 2); // 0x0000 first, then 0x0012
    EXPECT_EQ(comms->packets[1][8], 0x00);
    EXPECT_EQ(comms->packets[1][9], 0x00);
    EXPECT_EQ(comms->packets[1][11], 3);
}

TEST(LimeRFE_8001P, SC1905RoutesToItsChannel)
{
    // over I2C too: the SC1905 goes through the MCU commands
    auto comms = std::make_shared<FakeComms>(false);
    LimeRFE_8001P board(comms);
    SC1905* chip = board.GetSC1905(1);
    ASSERT_NE(chip, nullptr);
    EXPECT_EQ(board.GetSC1905(2), nullptr);

    ASSERT_EQ(chip->WriteLE16(SC1905::EE_RFIN_OFFSET, 0x1234, true), OpStatus::Success);
    ASSERT_EQ(comms->commands.size(), 2u);
    EXPECT_EQ(comms->commands[0][0], 0x16); // channel select
    EXPECT_EQ(comms->commands[0][1], 1);
    const auto& wr = comms->commands[1];
    EXPECT_EQ(wr[0], 0x61);
    EXPECT_EQ(wr[1], 0); // write
    EXPECT_EQ(wr[2], 0xFC);
    EXPECT_EQ(wr[3], 0x19);
    EXPECT_EQ(wr[4], 2);
    EXPECT_EQ(wr[5], 0x34);
    EXPECT_EQ(wr[6], 0x12);
    EXPECT_EQ(wr[7], 1); // EEPROM

    uint16_t value = 0;
    ASSERT_EQ(chip->ReadBE16(SC1905::CENTER_FREQUENCY, value), OpStatus::Success);
    EXPECT_EQ(value, 0xABCD);
    ASSERT_EQ(comms->commands.size(), 3u); // still routed, no new select
    EXPECT_EQ(comms->commands[2][1], 1); // read
    EXPECT_EQ(comms->commands[2][4], 2);
}

TEST(LimeRFE_8001P, SC1905SpecialCommandChecksTheEcho)
{
    auto comms = std::make_shared<FakeComms>(false);
    LimeRFE_8001P board(comms);
    // the fake MCU answers with zeros, not the SC1905's echo
    EXPECT_NE(board.GetSC1905(0)->SpecialCommand(SC1905::Command::ClearWarning), OpStatus::Success);
    const auto& cmd = comms->commands.back();
    EXPECT_EQ(cmd[0], 0x63);
    EXPECT_EQ(cmd[1], 0x10);
    EXPECT_EQ(cmd[2], 0x03);
}

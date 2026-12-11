#include "LimeRFE_8001P.h"

#include "chips/ADF4002/ADF4002.h"
#include "chips/LMS8001/LMS8001.h"
#include "comms/SPI/ISPI.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/ToString.h"
#include "DeviceTreeNode.h"
#include "INI.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <thread>
#include <vector>

#ifndef _WIN32
    #include <fcntl.h>
    #include <poll.h>
    #include <termios.h>
    #include <unistd.h>
#endif

using namespace std::literals::string_literals;
using namespace std::literals::string_view_literals;

namespace lime {

namespace {

// MCU commands
constexpr uint8_t CMD_GET_INFO = 0x11;
constexpr uint8_t CMD_SET_CONFIG_FULL = 0x12;
constexpr uint8_t CMD_GET_CONFIG_FULL = 0x13;
constexpr uint8_t CMD_RESET = 0x14;
constexpr uint8_t CMD_LMS8_ENABLE = 0x15;
constexpr uint8_t CMD_SELECT_CHANNEL = 0x16;
constexpr uint8_t CMD_SC1905_SPI_MESSAGE_MEMORY = 0x61;
constexpr uint8_t CMD_SC1905_RESET = 0x62;
constexpr uint8_t CMD_SC1905_SPI_SPECIAL_COMMAND = 0x63;

// LMS64C packets share the serial link with the MCU commands, they are told apart by the command's MSB
constexpr uint8_t LMS64C_CMD_MASK = 0x80;
constexpr uint8_t LMS64C_CMD_LMS8001_WR = 0x25;
constexpr uint8_t LMS64C_CMD_LMS8001_RD = 0x26;
constexpr uint8_t LMS64C_CMD_ADF4002_WR = 0x31;
constexpr uint8_t LMS64C_STATUS_COMPLETED = 1;
constexpr std::size_t LMS64C_PACKET_SIZE = 64;
constexpr std::size_t LMS64C_HEADER_SIZE = 8;
constexpr std::size_t LMS64C_PAYLOAD_SIZE = LMS64C_PACKET_SIZE - LMS64C_HEADER_SIZE;

// The MCU needs this long to complete an SC1905 SPI transaction before its reply can be read over I2C
constexpr auto I2C_REPLY_DELAY = std::chrono::milliseconds(100);
constexpr int SERIAL_TIMEOUT_MS = 1000;

/// @brief Location of one bit in the raw board state.
struct StateBit {
    uint8_t byte;
    uint8_t bit;
};

// Shift register chain bytes 0..7, then the MCU byte and the MISC byte
constexpr StateBit SPI_2_MCU_DIR_OUT_in{ 0, 0 };
constexpr StateBit LMS8001_SSENn[2]{ { 0, 1 }, { 0, 2 } };
constexpr StateBit EXT_PLL_SSENn{ 0, 3 };
constexpr StateBit LMS8001_RESETn[2]{ { 0, 4 }, { 0, 5 } };
constexpr StateBit SC1905_SSENn[2]{ { 0, 6 }, { 0, 7 } };
constexpr StateBit SC1905_RESETn[2]{ { 1, 1 }, { 1, 2 } };
constexpr StateBit BYPASS_AMP[2]{ { 2, 0 }, { 2, 2 } };
constexpr StateBit DISABLE_AMP[2]{ { 2, 1 }, { 2, 3 } };
constexpr StateBit DA_A_EN[2]{ { 3, 0 }, { 3, 2 } };
constexpr StateBit DA_B_EN[2]{ { 3, 1 }, { 3, 3 } };
constexpr StateBit LNA_EN[2]{ { 3, 4 }, { 3, 5 } };
constexpr StateBit PDA_EN[2]{ { 3, 6 }, { 3, 7 } };
constexpr StateBit DA_A_B_CTRL[2]{ { 4, 0 }, { 5, 0 } };
constexpr uint8_t ORX_ATT_BYTE[2]{ 4, 5 }; // 7 bit codes in bits 7..1
constexpr uint8_t TX_ATT_BYTE[2]{ 6, 7 }; // 7 bit codes in bits 7..1
constexpr StateBit MCU_TXRX[2]{ { 8, 0 }, { 8, 1 } };
constexpr StateBit MISC_CHANNEL{ 9, 0 };

bool GetBit(const LimeRFE_8001P::RawState& state, StateBit b)
{
    return (state.at(b.byte) >> b.bit) & 1;
}

void SetBit(LimeRFE_8001P::RawState& state, StateBit b, bool value)
{
    if (value)
        state.at(b.byte) |= (1 << b.bit);
    else
        state.at(b.byte) &= ~(1 << b.bit);
}

uint8_t AttenuationToCode(double attenuation_dB)
{
    const double code = std::round(attenuation_dB / LimeRFE_8001P::AttenuationStep_dB);
    return static_cast<uint8_t>(std::clamp(code, 0.0, static_cast<double>(LimeRFE_8001P::AttenuationMaxCode)));
}

} // namespace

/*******************************************************************************
 * Transports
 ******************************************************************************/

LimeRFE_8001P_SerialComms::LimeRFE_8001P_SerialComms()
    : mFd(-1)
{
}

LimeRFE_8001P_SerialComms::~LimeRFE_8001P_SerialComms()
{
    Close();
}

#ifndef _WIN32
OpStatus LimeRFE_8001P_SerialComms::Open(const std::string& portPath)
{
    std::lock_guard<std::mutex> lock(mLock);
    if (mFd >= 0)
        return OpStatus::Success;

    int fd = open(portPath.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
    if (fd < 0)
        return ReportError(OpStatus::IOFailure, "LimeRFE-8001P: failed to open %s: %s", portPath.c_str(), strerror(errno));

    termios tty{};
    if (tcgetattr(fd, &tty) != 0)
    {
        close(fd);
        return ReportError(OpStatus::IOFailure, "LimeRFE-8001P: %s is not a serial port", portPath.c_str());
    }
    // Raw 8N1. The board is a USB CDC device, so the baud rate is only nominal.
    cfmakeraw(&tty);
    cfsetispeed(&tty, B9600);
    cfsetospeed(&tty, B9600);
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CREAD | CLOCAL;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tty) != 0)
    {
        close(fd);
        return ReportError(OpStatus::IOFailure, "LimeRFE-8001P: failed to configure %s", portPath.c_str());
    }
    tcflush(fd, TCIOFLUSH);
    mFd = fd;
    mPortPath = portPath;
    return OpStatus::Success;
}

void LimeRFE_8001P_SerialComms::Close()
{
    std::lock_guard<std::mutex> lock(mLock);
    if (mFd >= 0)
        close(mFd);
    mFd = -1;
}

OpStatus LimeRFE_8001P_SerialComms::Transfer(const uint8_t* request, uint8_t* reply, std::size_t length)
{
    std::lock_guard<std::mutex> lock(mLock);
    if (mFd < 0)
        return OpStatus::NotConnected;

    // Drop leftovers of an earlier transfer that timed out, so they are not taken as this reply
    tcflush(mFd, TCIFLUSH);

    std::size_t written = 0;
    while (written < length)
    {
        ssize_t n = write(mFd, request + written, length - written);
        if (n < 0)
        {
            if (errno == EINTR || errno == EAGAIN)
                continue;
            return ReportError(OpStatus::IOFailure, "LimeRFE-8001P: write failed: %s", strerror(errno));
        }
        written += n;
    }

    std::vector<uint8_t> buffer(length);
    std::size_t received = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(SERIAL_TIMEOUT_MS);
    while (received < length)
    {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
        if (remaining <= 0)
            return OpStatus::Timeout;
        pollfd pfd{ mFd, POLLIN, 0 };
        int ret = poll(&pfd, 1, static_cast<int>(remaining));
        if (ret < 0)
        {
            if (errno == EINTR)
                continue;
            return OpStatus::IOFailure;
        }
        if (ret == 0)
            return OpStatus::Timeout;
        ssize_t n = read(mFd, buffer.data() + received, length - received);
        if (n < 0)
        {
            if (errno == EINTR || errno == EAGAIN)
                continue;
            return OpStatus::IOFailure;
        }
        if (n == 0)
            return OpStatus::IOFailure; // device gone
        received += n;
    }
    std::memcpy(reply, buffer.data(), length);
    return OpStatus::Success;
}
#else
OpStatus LimeRFE_8001P_SerialComms::Open(const std::string& portPath)
{
    return ReportError(OpStatus::NotImplemented, "LimeRFE-8001P: serial ports are not supported on this platform");
}

void LimeRFE_8001P_SerialComms::Close()
{
}

OpStatus LimeRFE_8001P_SerialComms::Transfer(const uint8_t* request, uint8_t* reply, std::size_t length)
{
    return OpStatus::NotImplemented;
}
#endif

bool LimeRFE_8001P_SerialComms::IsOpen() const
{
    return mFd >= 0;
}

OpStatus LimeRFE_8001P_SerialComms::BoardCommand(const uint8_t* request, uint8_t* reply, std::size_t length)
{
    return Transfer(request, reply, length);
}

OpStatus LimeRFE_8001P_SerialComms::ControlPacket(uint8_t* packet, std::size_t length)
{
    return Transfer(packet, packet, length);
}

LimeRFE_8001P_I2CComms::LimeRFE_8001P_I2CComms(std::shared_ptr<II2C> port, uint16_t address)
    : mPort(port)
    , mAddress(address)
{
}

OpStatus LimeRFE_8001P_I2CComms::BoardCommand(const uint8_t* request, uint8_t* reply, std::size_t length)
{
    std::lock_guard<std::mutex> lock(mLock);
    OpStatus status = mPort->I2CWrite(mAddress, 0, 0, request, length);
    if (status != OpStatus::Success)
        return status;
    std::this_thread::sleep_for(I2C_REPLY_DELAY);
    return mPort->I2CRead(mAddress, 0, 0, reply, length);
}

SDRDevice_I2C::SDRDevice_I2C(SDRDevice* device, uint32_t bus)
    : mDevice(device)
    , mBus(bus)
{
}

OpStatus SDRDevice_I2C::I2CWrite(uint16_t address, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t data_length)
{
    return mDevice->I2CWrite(mBus, address, offset, offset_len, data, data_length);
}

OpStatus SDRDevice_I2C::I2CRead(uint16_t address, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t data_length)
{
    return mDevice->I2CRead(mBus, address, offset, offset_len, data, data_length);
}

/*******************************************************************************
 * SPI bridges to the board's chips, over LMS64C packets on the serial link
 ******************************************************************************/

/// @brief SPI of one channel's LMS8001. Routes the SPI to the channel before each transaction.
class LimeRFE_8001P_LMS8001_SPI : public ISPI
{
  public:
    LimeRFE_8001P_LMS8001_SPI(LimeRFE_8001P& board, std::shared_ptr<ILimeRFE_8001P_Comms> comms, uint8_t channel)
        : mBoard(board)
        , mComms(comms)
        , mChannel(channel)
    {
    }

    OpStatus Transact(const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override
    {
        std::lock_guard<std::recursive_mutex> lock(mBoard.mChannelLock);
        OpStatus status = mBoard.EnsureChannelSelected(mChannel);
        if (status != OpStatus::Success)
            return status;

        constexpr uint32_t maxBlocks = LMS64C_PAYLOAD_SIZE / 4; // = 14, for reads as well
        uint32_t src = 0;
        uint32_t dest = 0;
        while (src < count)
        {
            std::array<uint8_t, LMS64C_PACKET_SIZE> pkt{};
            const bool isWrite = MOSI[src] & (1u << 31);
            uint8_t blocks = 0;
            uint8_t* payload = &pkt[LMS64C_HEADER_SIZE];
            for (; blocks < maxBlocks && src < count; ++blocks, ++src)
            {
                if (static_cast<bool>(MOSI[src] & (1u << 31)) != isWrite)
                    break;
                // In a 4 block write the firmware takes a non first block to address 0x0000 as a read
                // (its workaround for padded packets), so such a write always starts its own packet.
                if (isWrite && blocks > 0 && ((MOSI[src] >> 16) & 0x7FFF) == 0)
                    break;
                // The firmware adds the SPI write flag itself, so the address goes without it
                if (isWrite)
                {
                    const uint16_t address = (MOSI[src] >> 16) & 0x7FFF;
                    payload[blocks * 4 + 0] = address >> 8;
                    payload[blocks * 4 + 1] = address;
                    payload[blocks * 4 + 2] = MOSI[src] >> 8;
                    payload[blocks * 4 + 3] = MOSI[src];
                }
                else
                {
                    const uint16_t readAddress = MOSI[src] & 0x7FFF;
                    payload[blocks * 2 + 0] = readAddress >> 8;
                    payload[blocks * 2 + 1] = readAddress;
                }
            }
            pkt[0] = LMS64C_CMD_MASK | (isWrite ? LMS64C_CMD_LMS8001_WR : LMS64C_CMD_LMS8001_RD);
            pkt[2] = blocks;

            status = mComms->ControlPacket(pkt.data(), pkt.size());
            if (status != OpStatus::Success)
                return status;
            if (pkt[1] != LMS64C_STATUS_COMPLETED)
                return ReportError(
                    OpStatus::Error, "LimeRFE-8001P: LMS8001 SPI %s failed, status %i", isWrite ? "write" : "read", pkt[1]);

            if (!isWrite && MISO)
                for (uint8_t i = 0; i < blocks && dest < count; ++i, ++dest)
                    MISO[dest] = (payload[i * 4 + 2] << 8) | payload[i * 4 + 3];
            else
                dest += blocks;
        }
        return OpStatus::Success;
    }

  private:
    LimeRFE_8001P& mBoard;
    std::shared_ptr<ILimeRFE_8001P_Comms> mComms;
    uint8_t mChannel;
};

/// @brief SPI of the ADF4002 reference PLL, takes 24 bit latch words. Write only.
class LimeRFE_8001P_ADF4002_SPI : public ISPI
{
  public:
    explicit LimeRFE_8001P_ADF4002_SPI(std::shared_ptr<ILimeRFE_8001P_Comms> comms)
        : mComms(comms)
    {
    }

    OpStatus Transact(const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override
    {
        constexpr uint32_t maxBlocks = LMS64C_PAYLOAD_SIZE / 3;
        uint32_t src = 0;
        while (src < count)
        {
            std::array<uint8_t, LMS64C_PACKET_SIZE> pkt{};
            uint8_t* payload = &pkt[LMS64C_HEADER_SIZE];
            uint8_t blocks = 0;
            for (; blocks < maxBlocks && src < count; ++blocks, ++src)
            {
                payload[blocks * 3 + 0] = MOSI[src] >> 16;
                payload[blocks * 3 + 1] = MOSI[src] >> 8;
                payload[blocks * 3 + 2] = MOSI[src];
            }
            pkt[0] = LMS64C_CMD_MASK | LMS64C_CMD_ADF4002_WR;
            pkt[2] = blocks;
            OpStatus status = mComms->ControlPacket(pkt.data(), pkt.size());
            if (status != OpStatus::Success)
                return status;
            if (pkt[1] != LMS64C_STATUS_COMPLETED)
                return ReportError(OpStatus::Error, "LimeRFE-8001P: ADF4002 write failed, status %i", pkt[1]);
        }
        return OpStatus::Success;
    }

  private:
    std::shared_ptr<ILimeRFE_8001P_Comms> mComms;
};

/*******************************************************************************
 * Board
 ******************************************************************************/

LimeRFE_8001P::LimeRFE_8001P(std::shared_ptr<ILimeRFE_8001P_Comms> comms, double lms8001RefClk_MHz)
    : mComms(comms)
    , mSelectedChannel(-1)
{
    if (!mComms->HasControlPackets())
        return;

    for (uint8_t ch = 0; ch < ChannelCount; ++ch)
    {
        mLMS8001_SPI.at(ch) = std::make_shared<LimeRFE_8001P_LMS8001_SPI>(*this, mComms, ch);
        mLMS8001.at(ch) = std::make_unique<LMS8001>(mLMS8001_SPI.at(ch));
        mLMS8001.at(ch)->mRefClk_MHz = lms8001RefClk_MHz;
    }
    mADF4002_SPI = std::make_shared<LimeRFE_8001P_ADF4002_SPI>(mComms);
    mADF4002 = std::make_unique<ADF4002>();
    mADF4002->Initialize(mADF4002_SPI, lms8001RefClk_MHz * 1e6);
}

LimeRFE_8001P::~LimeRFE_8001P() = default;

static std::unique_ptr<LimeRFE_8001P> ProbeBoard(std::shared_ptr<ILimeRFE_8001P_Comms> comms, const std::string& where)
{
    auto board = std::make_unique<LimeRFE_8001P>(comms);
    LimeRFE_8001P::BoardInfo info;
    OpStatus status = board->GetInfo(info);
    if (status != OpStatus::Success)
    {
        lime::error("LimeRFE-8001P: no answer from the board on %s (%s)", where.c_str(), ToString(status).c_str());
        return nullptr;
    }
    // An absent board reads back as all zeros or all ones
    if ((info.firmwareVersion == 0 && info.hardwareVersion == 0) || (info.firmwareVersion == 0xFF && info.hardwareVersion == 0xFF))
    {
        lime::error("LimeRFE-8001P: no board found on %s", where.c_str());
        return nullptr;
    }
    lime::info("LimeRFE-8001P on %s: firmware %i, hardware 0x%02X", where.c_str(), info.firmwareVersion, info.hardwareVersion);
    return board;
}

std::unique_ptr<LimeRFE_8001P> LimeRFE_8001P::OpenSerial(const std::string& portPath)
{
    auto comms = std::make_shared<LimeRFE_8001P_SerialComms>();
    if (comms->Open(portPath) != OpStatus::Success)
        return nullptr;
    return ProbeBoard(comms, portPath);
}

std::unique_ptr<LimeRFE_8001P> LimeRFE_8001P::OpenI2C(std::shared_ptr<II2C> port, uint16_t address)
{
    if (!port)
        return nullptr;
    char where[32];
    std::snprintf(where, sizeof(where), "I2C address 0x%02X", address);
    return ProbeBoard(std::make_shared<LimeRFE_8001P_I2CComms>(port, address), where);
}

std::unique_ptr<LimeRFE_8001P> LimeRFE_8001P::OpenI2C(SDRDevice* device, uint32_t bus, uint16_t address)
{
    if (!device)
        return nullptr;
    return OpenI2C(std::make_shared<SDRDevice_I2C>(device, bus), address);
}

bool LimeRFE_8001P::HasSPIPeripherals() const
{
    return mComms->HasControlPackets();
}

OpStatus LimeRFE_8001P::Command(uint8_t* packet)
{
    return mComms->BoardCommand(packet, packet, CommandSize);
}

OpStatus LimeRFE_8001P::GetInfo(BoardInfo& info)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_GET_INFO;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    info.firmwareVersion = buf[1];
    info.hardwareVersion = buf[2];
    info.status1 = buf[3];
    info.status2 = buf[4];
    return OpStatus::Success;
}

OpStatus LimeRFE_8001P::Reset()
{
    std::lock_guard<std::recursive_mutex> lock(mChannelLock);
    mSelectedChannel = -1;
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_RESET;
    return Command(buf.data());
}

OpStatus LimeRFE_8001P::EnableLMS8001(bool enable)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_LMS8_ENABLE;
    buf[1] = enable ? 1 : 0;
    return Command(buf.data());
}

OpStatus LimeRFE_8001P::SelectChannel(uint8_t channel)
{
    if (channel >= ChannelCount)
        return ReportError(OpStatus::InvalidValue, "LimeRFE-8001P: invalid channel %i", channel);
    std::lock_guard<std::recursive_mutex> lock(mChannelLock);
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_SELECT_CHANNEL;
    buf[1] = channel;
    OpStatus status = Command(buf.data());
    mSelectedChannel = status == OpStatus::Success ? channel : -1;
    return status;
}

OpStatus LimeRFE_8001P::EnsureChannelSelected(uint8_t channel)
{
    std::lock_guard<std::recursive_mutex> lock(mChannelLock);
    if (mSelectedChannel == channel)
        return OpStatus::Success;
    return SelectChannel(channel);
}

OpStatus LimeRFE_8001P::GetRawState(RawState& state)
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_GET_CONFIG_FULL;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    std::memcpy(state.data(), &buf[1], StateSize);
    std::lock_guard<std::recursive_mutex> lock(mChannelLock);
    mSelectedChannel = GetBit(state, MISC_CHANNEL);
    return OpStatus::Success;
}

OpStatus LimeRFE_8001P::SetRawState(const RawState& state)
{
    std::lock_guard<std::recursive_mutex> lock(mChannelLock);
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_SET_CONFIG_FULL;
    std::memcpy(&buf[1], state.data(), StateSize);
    OpStatus status = Command(buf.data());
    mSelectedChannel = status == OpStatus::Success ? GetBit(state, MISC_CHANNEL) : -1;
    return status;
}

OpStatus LimeRFE_8001P::GetState(BoardState& state)
{
    RawState raw{};
    OpStatus status = GetRawState(raw);
    if (status == OpStatus::Success)
        state = UnpackState(raw);
    return status;
}

OpStatus LimeRFE_8001P::SetState(const BoardState& state)
{
    return SetRawState(PackState(state));
}

LimeRFE_8001P::RawState LimeRFE_8001P::PackState(const BoardState& state)
{
    RawState raw{};
    SetBit(raw, SPI_2_MCU_DIR_OUT_in, state.spi2_MCU_DIR_OUT_in);
    SetBit(raw, EXT_PLL_SSENn, state.extPLL_SSENn);
    for (int i = 0; i < ChannelCount; ++i)
    {
        const ChannelState& ch = state.channels.at(i);
        SetBit(raw, LMS8001_SSENn[i], ch.lms8001_SSENn);
        SetBit(raw, LMS8001_RESETn[i], ch.lms8001_RESETn);
        SetBit(raw, SC1905_SSENn[i], ch.sc1905_SSENn);
        SetBit(raw, SC1905_RESETn[i], ch.sc1905_RESETn);
        SetBit(raw, BYPASS_AMP[i], ch.bypassAmp);
        SetBit(raw, DISABLE_AMP[i], ch.disableAmp);
        SetBit(raw, DA_A_EN[i], ch.daA_EN);
        SetBit(raw, DA_B_EN[i], ch.daB_EN);
        SetBit(raw, DA_A_B_CTRL[i], ch.daA_B_CTRL);
        SetBit(raw, LNA_EN[i], ch.lnaEnable);
        SetBit(raw, PDA_EN[i], ch.pdaEnable);
        raw.at(ORX_ATT_BYTE[i]) = (raw.at(ORX_ATT_BYTE[i]) & 0x01) | ((std::min(ch.orxAttenuation, AttenuationMaxCode)) << 1);
        raw.at(TX_ATT_BYTE[i]) = (raw.at(TX_ATT_BYTE[i]) & 0x01) | ((std::min(ch.txAttenuation, AttenuationMaxCode)) << 1);
        SetBit(raw, MCU_TXRX[i], ch.txrx);
    }
    SetBit(raw, MISC_CHANNEL, state.activeChannel != 0);
    return raw;
}

LimeRFE_8001P::BoardState LimeRFE_8001P::UnpackState(const RawState& raw)
{
    BoardState state;
    state.spi2_MCU_DIR_OUT_in = GetBit(raw, SPI_2_MCU_DIR_OUT_in);
    state.extPLL_SSENn = GetBit(raw, EXT_PLL_SSENn);
    for (int i = 0; i < ChannelCount; ++i)
    {
        ChannelState& ch = state.channels.at(i);
        ch.lms8001_SSENn = GetBit(raw, LMS8001_SSENn[i]);
        ch.lms8001_RESETn = GetBit(raw, LMS8001_RESETn[i]);
        ch.sc1905_SSENn = GetBit(raw, SC1905_SSENn[i]);
        ch.sc1905_RESETn = GetBit(raw, SC1905_RESETn[i]);
        ch.bypassAmp = GetBit(raw, BYPASS_AMP[i]);
        ch.disableAmp = GetBit(raw, DISABLE_AMP[i]);
        ch.daA_EN = GetBit(raw, DA_A_EN[i]);
        ch.daB_EN = GetBit(raw, DA_B_EN[i]);
        ch.daA_B_CTRL = GetBit(raw, DA_A_B_CTRL[i]);
        ch.lnaEnable = GetBit(raw, LNA_EN[i]);
        ch.pdaEnable = GetBit(raw, PDA_EN[i]);
        ch.orxAttenuation = raw.at(ORX_ATT_BYTE[i]) >> 1;
        ch.txAttenuation = raw.at(TX_ATT_BYTE[i]) >> 1;
        ch.txrx = GetBit(raw, MCU_TXRX[i]);
    }
    state.activeChannel = GetBit(raw, MISC_CHANNEL);
    return state;
}

// The .ini format of the LimeRFE_8001P stand alone application
static constexpr std::string_view INI_SECTION = "LimeRFE_8001P_Board_Settings"sv;

OpStatus LimeRFE_8001P::ReadConfigFile(const std::string& filename, BoardState& state)
{
    if (!std::ifstream(filename).good())
        return ReportError(OpStatus::FileNotFound, "LimeRFE-8001P: can't open %s", filename.c_str());

    INI parser(filename, true);
    if (!parser.select(std::string(INI_SECTION), true))
        return ReportError(OpStatus::InvalidValue, "LimeRFE-8001P: %s has no [%s] section", filename.c_str(), INI_SECTION.data());

    auto get = [&parser](const char* key) { return parser.getAs<int>(key, 0); };
    state = BoardState{};
    state.spi2_MCU_DIR_OUT_in = get("SPI_2_MCU_DIR_OUT_in");
    state.extPLL_SSENn = get("EXT_PLL_SSENn");
    for (int i = 0; i < ChannelCount; ++i)
    {
        const std::string n = std::to_string(i + 1);
        ChannelState& ch = state.channels.at(i);
        ch.lms8001_SSENn = get(("LMS8001_" + n + "_SSENn").c_str());
        ch.lms8001_RESETn = get(("LMS8001_" + n + "_RESETn").c_str());
        ch.sc1905_SSENn = get(("SC1905_" + n + "_SSENn").c_str());
        ch.sc1905_RESETn = get(("SC1905_" + n + "_RESETn").c_str());
        ch.bypassAmp = get(("BP_AMP" + n).c_str());
        ch.disableAmp = get(("SD_AMP" + n).c_str());
        ch.daA_EN = get(("DA" + n + "_A_EN").c_str());
        ch.daB_EN = get(("DA" + n + "_B_EN").c_str());
        ch.lnaEnable = get(("LNA" + n + "_EN").c_str());
        ch.pdaEnable = get(("PDA" + n + "_EN").c_str());
        ch.daA_B_CTRL = get(("DA" + n + "_A_B_CTRL").c_str());
        ch.orxAttenuation = std::clamp(get(("ORX" + n + "_ATT").c_str()), 0, static_cast<int>(AttenuationMaxCode));
        ch.txAttenuation = std::clamp(get(("TX" + n + "_ATT").c_str()), 0, static_cast<int>(AttenuationMaxCode));
        ch.txrx = get(("TXRX_" + n).c_str());
    }
    // The stand alone application's files have no active channel, it stays at channel 1
    state.activeChannel = std::clamp(get("ActiveChannel"), 0, ChannelCount - 1);
    return OpStatus::Success;
}

OpStatus LimeRFE_8001P::WriteConfigFile(const std::string& filename, const BoardState& state)
{
    std::ofstream out(filename);
    if (!out.good())
        return ReportError(OpStatus::IOFailure, "LimeRFE-8001P: can't write %s", filename.c_str());

    // Same key order as the stand alone application writes
    out << "[" << INI_SECTION << "]\n";
    auto put = [&out](const std::string& key, int value) { out << key << "=" << value << "\n"; };
    const ChannelState& ch1 = state.channels.at(0);
    const ChannelState& ch2 = state.channels.at(1);
    put("SPI_2_MCU_DIR_OUT_in", state.spi2_MCU_DIR_OUT_in);
    put("LMS8001_1_SSENn", ch1.lms8001_SSENn);
    put("LMS8001_2_SSENn", ch2.lms8001_SSENn);
    put("EXT_PLL_SSENn", state.extPLL_SSENn);
    put("LMS8001_1_RESETn", ch1.lms8001_RESETn);
    put("LMS8001_2_RESETn", ch2.lms8001_RESETn);
    put("SC1905_1_SSENn", ch1.sc1905_SSENn);
    put("SC1905_2_SSENn", ch2.sc1905_SSENn);
    put("SC1905_1_RESETn", ch1.sc1905_RESETn);
    put("SC1905_2_RESETn", ch2.sc1905_RESETn);
    put("BP_AMP1", ch1.bypassAmp);
    put("SD_AMP1", ch1.disableAmp);
    put("BP_AMP2", ch2.bypassAmp);
    put("SD_AMP2", ch2.disableAmp);
    put("DA1_A_EN", ch1.daA_EN);
    put("DA1_B_EN", ch1.daB_EN);
    put("DA2_A_EN", ch2.daA_EN);
    put("DA2_B_EN", ch2.daB_EN);
    put("LNA1_EN", ch1.lnaEnable);
    put("LNA2_EN", ch2.lnaEnable);
    put("PDA1_EN", ch1.pdaEnable);
    put("PDA2_EN", ch2.pdaEnable);
    put("DA1_A_B_CTRL", ch1.daA_B_CTRL);
    put("DA2_A_B_CTRL", ch2.daA_B_CTRL);
    put("ORX1_ATT", ch1.orxAttenuation);
    put("ORX2_ATT", ch2.orxAttenuation);
    put("TX1_ATT", ch1.txAttenuation);
    put("TX2_ATT", ch2.txAttenuation);
    put("TXRX_1", ch1.txrx);
    put("TXRX_2", ch2.txrx);
    put("ActiveChannel", state.activeChannel);
    out.close();
    if (out.fail())
        return ReportError(OpStatus::IOFailure, "LimeRFE-8001P: failed writing %s", filename.c_str());
    return OpStatus::Success;
}

OpStatus LimeRFE_8001P::LoadConfig(const std::string& filename)
{
    BoardState state;
    OpStatus status = ReadConfigFile(filename, state);
    if (status != OpStatus::Success)
        return status;
    return SetState(state);
}

OpStatus LimeRFE_8001P::SaveConfig(const std::string& filename)
{
    BoardState state;
    OpStatus status = GetState(state);
    if (status != OpStatus::Success)
        return status;
    return WriteConfigFile(filename, state);
}

OpStatus LimeRFE_8001P::SetTXAttenuation(uint8_t channel, double attenuation_dB)
{
    if (channel >= ChannelCount)
        return OpStatus::InvalidValue;
    BoardState state;
    OpStatus status = GetState(state);
    if (status != OpStatus::Success)
        return status;
    state.channels.at(channel).txAttenuation = AttenuationToCode(attenuation_dB);
    return SetState(state);
}

OpStatus LimeRFE_8001P::GetTXAttenuation(uint8_t channel, double& attenuation_dB)
{
    if (channel >= ChannelCount)
        return OpStatus::InvalidValue;
    BoardState state;
    OpStatus status = GetState(state);
    if (status == OpStatus::Success)
        attenuation_dB = state.channels.at(channel).txAttenuation * AttenuationStep_dB;
    return status;
}

OpStatus LimeRFE_8001P::SetORXAttenuation(uint8_t channel, double attenuation_dB)
{
    if (channel >= ChannelCount)
        return OpStatus::InvalidValue;
    BoardState state;
    OpStatus status = GetState(state);
    if (status != OpStatus::Success)
        return status;
    state.channels.at(channel).orxAttenuation = AttenuationToCode(attenuation_dB);
    return SetState(state);
}

OpStatus LimeRFE_8001P::GetORXAttenuation(uint8_t channel, double& attenuation_dB)
{
    if (channel >= ChannelCount)
        return OpStatus::InvalidValue;
    BoardState state;
    OpStatus status = GetState(state);
    if (status == OpStatus::Success)
        attenuation_dB = state.channels.at(channel).orxAttenuation * AttenuationStep_dB;
    return status;
}

OpStatus LimeRFE_8001P::SC1905_Enable(uint8_t channel, bool enable)
{
    if (channel >= ChannelCount)
        return OpStatus::InvalidValue;
    BoardState state;
    OpStatus status = GetState(state);
    if (status != OpStatus::Success)
        return status;
    state.channels.at(channel).sc1905_RESETn = enable;
    return SetState(state);
}

OpStatus LimeRFE_8001P::SC1905_Reset()
{
    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_SC1905_RESET;
    return Command(buf.data());
}

std::string_view LimeRFE_8001P::SC1905_ResultToString(uint8_t result)
{
    switch (result)
    {
    case 0:
        return "Success"sv;
    case 1:
        return "SC1905 RSR read error"sv;
    case 2:
        return "SC1905 CHK read error"sv;
    case 3:
        return "SC1905 EEPROM busy"sv;
    case 4:
        return "SC1905 EEPROM locked"sv;
    case 5:
        return "SC1905 EEPROM not locked"sv;
    default:
        return "Unknown SC1905 error"sv;
    }
}

static OpStatus SC1905_Message(
    ILimeRFE_8001P_Comms& comms, uint16_t address, uint8_t* value, uint8_t bytes, bool isRead, bool eeprom)
{
    if (bytes != 1 && bytes != 2)
        return OpStatus::InvalidValue;
    std::array<uint8_t, LimeRFE_8001P::CommandSize> buf{};
    buf[0] = CMD_SC1905_SPI_MESSAGE_MEMORY;
    buf[1] = isRead ? 1 : 0;
    buf[2] = address >> 8;
    buf[3] = address;
    buf[4] = bytes;
    if (!isRead)
    {
        buf[5] = value[0];
        if (bytes == 2)
            buf[6] = value[1];
    }
    buf[7] = eeprom ? 1 : 0;
    OpStatus status = comms.BoardCommand(buf.data(), buf.data(), buf.size());
    if (status != OpStatus::Success)
        return status;
    if (isRead)
    {
        value[0] = buf[1];
        if (bytes == 2)
            value[1] = buf[2];
    }
    // The first byte of the reply is the MCU's result code
    if (buf[0] != 0)
        return ReportError(OpStatus::Error,
            "LimeRFE-8001P: SC1905 %s 0x%04X: %s",
            isRead ? "read" : "write",
            address,
            LimeRFE_8001P::SC1905_ResultToString(buf[0]).data());
    return OpStatus::Success;
}

OpStatus LimeRFE_8001P::SC1905_Read(uint16_t address, uint8_t* value, uint8_t bytes, bool eeprom)
{
    return SC1905_Message(*mComms, address, value, bytes, true, eeprom);
}

OpStatus LimeRFE_8001P::SC1905_Write(uint16_t address, const uint8_t* value, uint8_t bytes, bool eeprom)
{
    uint8_t tmp[2]{ value[0], static_cast<uint8_t>(bytes == 2 ? value[1] : 0) };
    return SC1905_Message(*mComms, address, tmp, bytes, false, eeprom);
}

OpStatus LimeRFE_8001P::SC1905_SpecialCommand(SC1905Command command)
{
    uint8_t code = 0;
    switch (command)
    {
    case SC1905Command::ClearWarning:
        code = 0x03;
        break;
    case SC1905Command::ActivateOutputs:
        code = 0x04;
        break;
    case SC1905Command::WriteMaxPowerCalParamA:
        code = 0xF5;
        break;
    case SC1905Command::WriteMaxPowerCalParamB:
        code = 0xF6;
        break;
    case SC1905Command::ClearMaxPowerCalParamA:
        code = 0xF3;
        break;
    case SC1905Command::ClearMaxPowerCalParamB:
        code = 0xF4;
        break;
    default:
        return OpStatus::InvalidValue;
    }

    std::array<uint8_t, CommandSize> buf{};
    buf[0] = CMD_SC1905_SPI_SPECIAL_COMMAND;
    buf[1] = 0x10;
    buf[2] = code;
    OpStatus status = Command(buf.data());
    if (status != OpStatus::Success)
        return status;
    // The SC1905 echoes the command with the reply flag set
    if (buf[1] != 0x90 || buf[2] != code || buf[3] != 0 || buf[4] != 0)
        return ReportError(OpStatus::Error,
            "LimeRFE-8001P: SC1905 gave a wrong reply to special command 0x%02X: %02X %02X %02X %02X",
            code,
            buf[1],
            buf[2],
            buf[3],
            buf[4]);
    return OpStatus::Success;
}

OpStatus LimeRFE_8001P::SC1905_ApplyFrequency(uint8_t frequencyRange, uint16_t minFreq_MHz, uint16_t maxFreq_MHz)
{
    OpStatus status = SC1905_Write(0x010, &frequencyRange, 1);
    if (status != OpStatus::Success)
        return status;
    // In 0.5 MHz units, big endian
    const uint16_t minCode = minFreq_MHz * 2;
    const uint8_t minVal[2]{ static_cast<uint8_t>(minCode >> 8), static_cast<uint8_t>(minCode) };
    status = SC1905_Write(0x011, minVal, 2);
    if (status != OpStatus::Success)
        return status;
    const uint16_t maxCode = maxFreq_MHz * 2;
    const uint8_t maxVal[2]{ static_cast<uint8_t>(maxCode >> 8), static_cast<uint8_t>(maxCode) };
    return SC1905_Write(0x013, maxVal, 2);
}

std::string_view LimeRFE_8001P::SC1905_StatusToString(uint8_t status)
{
    switch (status)
    {
    case 0:
        return "INIT"sv;
    case 1:
        return "FSA"sv;
    case 3:
        return "TRACK"sv;
    case 6:
        return "CAL"sv;
    case 9:
        return "PDET"sv;
    default:
        return "Unknown"sv;
    }
}

std::string_view LimeRFE_8001P::SC1905_ErrorToString(uint8_t errorCode)
{
    switch (errorCode)
    {
    case 0:
        return "No Error"sv;
    case 3:
        return "EEPROM Corrupted"sv;
    case 5:
        return "Center Frequency outside the Defined Frequency Range"sv;
    case 13:
        return "Wrong CLK Setting"sv;
    default:
        return "Internal Chip Error"sv;
    }
}

std::string_view LimeRFE_8001P::SC1905_WarningToString(uint8_t warningCode)
{
    switch (warningCode)
    {
    case 0:
        return "No Warning"sv;
    case 44:
    case 48:
        return "Center Frequency Too Low"sv;
    case 62:
        return "IC Temperature Outside Allowed Range"sv;
    default:
        return "Internal Warning"sv;
    }
}

LMS8001* LimeRFE_8001P::GetLMS8001(uint8_t channel)
{
    if (channel >= ChannelCount)
        return nullptr;
    return mLMS8001.at(channel).get();
}

std::shared_ptr<ISPI> LimeRFE_8001P::GetLMS8001_SPI(uint8_t channel)
{
    if (channel >= ChannelCount)
        return nullptr;
    return mLMS8001_SPI.at(channel);
}

ADF4002* LimeRFE_8001P::GetADF4002()
{
    return mADF4002.get();
}

std::shared_ptr<DeviceTreeNode> LimeRFE_8001P::CreateDeviceTreeNode(const std::string& name)
{
    auto node = std::make_shared<DeviceTreeNode>(this, DeviceTreeClass, name);
    if (!HasSPIPeripherals())
        return node;
    for (uint8_t ch = 0; ch < ChannelCount; ++ch)
        node->children.push_back(
            std::make_shared<DeviceTreeNode>(mLMS8001.at(ch).get(), "LMS8001"sv, "LMS8001 #"s + std::to_string(ch + 1)));
    node->children.push_back(std::make_shared<DeviceTreeNode>(mADF4002.get(), "ADF4002"sv, "ADF4002"s));
    return node;
}

} // namespace lime

#include "FPGA/FPGA_common.h"
#include "comms/SPI/ISPI.h"
#include "protocols/LMSBoards.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/SDRDescriptor.h"
#include "WriteRegistersBatch.h"
#include "streaming/DataPacket.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <thread>
#include <vector>
#include <chrono>

using namespace std;
using namespace std::literals::string_literals;

namespace lime {

// 0x000A
const int RX_EN = 1; //controls both receiver and transmitter
const int TX_EN = 1 << 1; //used for wfm playback from fpga
// const int STREAM_LOAD = 1 << 2;
const int RX_PTRN_EN = 1 << 8;
const int TX_PTRN_EN = 1 << 9;

// 0x0009
const int SMPL_NR_CLR = 1; // rising edge clears
const int TXPCT_LOSS_CLR = 1 << 1; // 0 - normal operation, 1-clear

// 0x0023
const uint16_t PLLCFG_START = 0x1;
const uint16_t PHCFG_START = 0x2;
const uint16_t PLLRST_START = 0x4;
const uint16_t PHCFG_UPDN = 1 << 13;
const uint16_t PHCFG_MODE = 1 << 14;

const uint16_t busyAddr = 0x0021;
static const std::chrono::milliseconds busyPollPeriod(10); // time between checking "done" bit

// Does the FPGA have the "done" bit to indicate PLLCFG_START, PHCFG_START, PLLRST_START completion?
static constexpr bool HasWaitForDone(uint8_t targetDevice, uint8_t version, uint8_t revision)
{
    const uint16_t ver_rev = version << 8 | revision;
    // TODO: list devices that don't have it, as it's most likely that future devices will support this
    switch (static_cast<eLMS_DEV>(targetDevice))
    {
    case LMS_DEV_LIMESDRMINI:
    case LMS_DEV_LIMESDRMINI_V2:
        return ver_rev >= 0x030D; //3.13
    case LMS_DEV_LIMESDR_QPCIE:
    case LMS_DEV_LIMESDR_X3:
    case LMS_DEV_LIMESDR_XTRX:
    case LMS_DEV_EXTERNAL_SSDR:
        return true;
    default:
        return false;
    }
}

static constexpr bool HasFPGAClockPhaseSearch(uint8_t targetDevice, uint8_t version, uint8_t revision)
{
    const uint16_t ver_rev = version << 8 | revision;
    switch (static_cast<eLMS_DEV>(targetDevice))
    {
    case LMS_DEV_LIMESDR:
        return ver_rev > 0x20E;
    case LMS_DEV_LIMESDR_PCIE:
        return ver_rev > 0x206;
    case LMS_DEV_LIMESDR_QPCIE:
        return ver_rev > 0x102;
    case LMS_DEV_LIMESDR_CORE_SDR:
    case LMS_DEV_LIMESDRMINI:
    case LMS_DEV_LIMESDRMINI_V2:
    case LMS_DEV_LIMESDR_X3:
    case LMS_DEV_LIMESDR_XTRX:
    case LMS_DEV_EXTERNAL_SSDR:
        return true;
    default:
        return false;
    }
}

uint32_t GetPacketSizeForBusSize(uint32_t requestSamplesCount, uint32_t sampleSize, uint32_t channelCount, uint32_t busWidth)
{
    assert(busWidth > 0);
    const int frameSize = sampleSize * channelCount;
    const int headerSize = sizeof(StreamHeader);
    const uint32_t maxPacketSize = 4096;
    uint32_t samplesCount = std::min((maxPacketSize - headerSize) / frameSize, requestSamplesCount);

    uint32_t packetSize = headerSize + samplesCount * frameSize;
    // reduce samples count until the whole packet is multiple of bus width
    while (packetSize % busWidth && samplesCount > 0)
    {
        --samplesCount;
        packetSize -= frameSize;
    }
    return packetSize;
}

/// @brief Constructs the FPGA object.
/// @param fpgaSPI The FPGA communications interface.
/// @param lms7002mSPI The LMS7002M chip communications interface.
FPGA::FPGA(std::shared_ptr<ISPI> fpgaSPI, std::shared_ptr<ISPI> lms7002mSPI)
    : fpgaPort(fpgaSPI)
    , lms7002mPort(lms7002mSPI)
{
    const FPGA::GatewareInfo gw = GetGatewareInfo();
    mGatewareVersion = gw.version;
    mGatewareRevision = gw.revision;
    mHardwareVersion = gw.hardwareVersion;
}

/// @brief Writes the specified value into the specified address into the FPGA.
/// @param address The address to write to.
/// @param value The value to write.
/// @return The operation status.
OpStatus FPGA::WriteRegister(uint32_t address, uint32_t value)
{
    return WriteRegisters(&address, &value, 1);
}

/// @brief Reads a value from the specified address in the FPGA.
/// @param address The address to read from.
/// @return The value of the register (or -1 on failure).
int FPGA::ReadRegister(uint32_t address)
{
    uint32_t val;
    return ReadRegisters(&address, &val, 1) != OpStatus::Success ? -1 : val;
}

/// @brief Writes the given registers into the FPGA's memory.
/// @param addrs The addresses to write to.
/// @param data The values to write into the memory.
/// @param cnt The amount of values to write.
/// @return The status of the operation.
OpStatus FPGA::WriteRegisters(const uint32_t* addrs, const uint32_t* data, unsigned cnt)
{
    std::vector<uint32_t> spiBuffer(cnt);
    for (unsigned i = 0; i < cnt; i++)
        spiBuffer[i] = ((1 << 31) | (addrs[i]) << 16 | data[i]);
    return fpgaPort->Transact(spiBuffer.data(), nullptr, spiBuffer.size());
}

/// @brief Writes the given data blocks into LMS7002M chip.
/// @param data The data to write.
/// @param length The length of the data to write.
/// @return The status of the operation.
OpStatus FPGA::WriteLMS7002MSPI(const uint32_t* data, uint32_t length)
{
#ifndef NDEBUG
    for (uint32_t i = 0; i < length; ++i)
        assert(data[i] & (1 << 31));
#endif
    return lms7002mPort->Transact(data, nullptr, length);
}

/// @brief Reads the given addresses from the LMS7002M's memory.
/// @param writeData The addresses to read from.
/// @param readData The storage to store the read data.
/// @param length The length of the data to read.
/// @return The status of the operation.
OpStatus FPGA::ReadLMS7002MSPI(const uint32_t* writeData, uint32_t* readData, uint32_t length)
{
    return lms7002mPort->Transact(writeData, readData, length);
}

/// @brief Reads the given registers from the FPGA's memory.
/// @param addrs The addresses to read.
/// @param data The data array to write the read values to.
/// @param cnt The amount of registers to read.
/// @return The operation status.
OpStatus FPGA::ReadRegisters(const uint32_t* addrs, uint32_t* data, unsigned cnt)
{
    std::vector<uint32_t> spiBuffer(cnt);
    for (unsigned i = 0; i < cnt; i++)
        spiBuffer[i] = addrs[i];
    std::vector<uint32_t> reg_val(spiBuffer.size());
    OpStatus status = fpgaPort->Transact(spiBuffer.data(), reg_val.data(), spiBuffer.size());
    for (unsigned i = 0; i < cnt; i++)
        data[i] = reg_val[i] & 0xFFFF;
    return status;
}

/// @brief Tells the FPGA to start streaming sample data.
/// @return The operation status.
OpStatus FPGA::StartStreaming()
{
    lime::debug("FPGA: %s", __func__);
    int interface_ctrl_000A = ReadRegister(0x000A);
    if (interface_ctrl_000A < 0)
        return OpStatus::IOFailure;

    if ((interface_ctrl_000A & RX_EN) != 0)
    {
        lime::warning("FPGA stream is already started"s);
    }

    interface_ctrl_000A &= ~(TX_PTRN_EN | RX_PTRN_EN); // disable test patterns
    return WriteRegister(0x000A, interface_ctrl_000A | RX_EN);
}

/// @brief Tells the FPGA to stop streaming sample data.
/// @return The operation status.
OpStatus FPGA::StopStreaming()
{
    lime::debug("FPGA: %s", __func__);
    int interface_ctrl_000A = ReadRegister(0x000A);
    if (interface_ctrl_000A < 0)
        return OpStatus::IOFailure;
    const uint16_t flags = ~(RX_EN | TX_EN);
    return WriteRegister(0x000A, interface_ctrl_000A & flags);
}

/// @brief Resets the timestamp of the FPGA.
/// @return The operation status.
OpStatus FPGA::ResetTimestamp()
{
    lime::debug("FPGA: %s", __func__);
#ifndef NDEBUG
    int interface_ctrl_000A = ReadRegister(0x000A);
    if (interface_ctrl_000A < 0)
        return ReportError(OpStatus::IOFailure, "FPGA ResetTimestamp: failed to read registers"s);

    if (interface_ctrl_000A & RX_EN)
        return ReportError(OpStatus::Busy, "FPGA samples streaming must be stopped to reset timestamp"s);
#endif // NDEBUG
    //reset hardware timestamp to 0
    int interface_ctrl_0009 = ReadRegister(0x0009);
    if (interface_ctrl_0009 < 0)
        return ReportError(OpStatus::IOFailure, "FPGA ResetTimestamp: failed to read registers"s);
    const uint32_t flags = (TXPCT_LOSS_CLR | SMPL_NR_CLR);
    uint32_t addrs[] = { 0x0009, 0x0009, 0x0009 };
    uint32_t values[] = { interface_ctrl_0009 & (~flags), interface_ctrl_0009 | flags, interface_ctrl_0009 & (~flags) };
    return WriteRegisters(addrs, values, 3);
}

OpStatus FPGA::WaitTillDone(uint16_t pollAddr, uint16_t doneMask, uint16_t errorMask, const std::string& title)
{
    const auto timeout = chrono::seconds(3);
    auto t1 = chrono::high_resolution_clock::now();
    bool done = false;
    uint16_t error = 0;
    if (!title.empty())
    {
        lime::debug("%s", title.c_str());
    }
    do
    {
        const int readValue = ReadRegister(pollAddr);
        if (readValue < 0)
            return ReportError(OpStatus::IOFailure, "%s failed to read status register 0x%04X", title.c_str(), pollAddr);
        const uint16_t state = readValue;
        done = state & doneMask;
        error = state & errorMask;
        if (error != 0)
            return ReportError(
                OpStatus::Error, "%s error, reg:0x%04X=0x%04X, errorBits:0x%04X", title.c_str(), pollAddr, state, error);

        if (done)
        {
            break;
        }

        if ((std::chrono::high_resolution_clock::now() - t1) > timeout)
        {
            lime::warning("%s timeout", title.c_str());
            return OpStatus::Timeout;
        }
        else
            std::this_thread::sleep_for(busyPollPeriod);
    } while (!done);
    if (!title.empty())
    {
        lime::debug(title + " done"s);
    }
    return OpStatus::Success;
}

OpStatus FPGA::SetPllClock(uint8_t clockIndex, int nSteps, bool waitLock, bool doPhaseSearch, uint16_t& reg23val)
{
    WriteRegistersBatch batch(this);

    batch.WriteRegister(0x0023, reg23val & ~(PLLCFG_START | PHCFG_START));

    int cnt_ind = (clockIndex + 2) & 0x1F; //C0 index 2, C1 index 3...
    reg23val &= ~(0xF << 8);
    reg23val |= cnt_ind << 8;

    if (doPhaseSearch)
    {
        reg23val |= PHCFG_UPDN;
        reg23val |= PHCFG_MODE;
    }
    else
    {
        reg23val &= ~(PHCFG_MODE);
        if (nSteps >= 0)
            reg23val |= PHCFG_UPDN;
        else
            reg23val &= ~PHCFG_UPDN;
    }

    batch.WriteRegister(0x0023, reg23val); //PHCFG_UpDn, CNT_IND
    batch.WriteRegister(0x0024, abs(nSteps)); //CNT_PHASE
    batch.Flush();
    // TODO: could possibly write this in the same batch?
    if (WriteRegister(0x0023, reg23val | PHCFG_START) != OpStatus::Success)
        return ReportError(OpStatus::IOFailure, "FPGA SetPllClock: find phase, failed to write registers"s);

    const uint16_t doneMask = doPhaseSearch ? 0x4 : 0x1;
    const uint16_t errorMask = doPhaseSearch ? 0x8 : (0xFF << 7);

    OpStatus status = OpStatus::Success;
    if (waitLock)
    {
        const std::string title = "PLL Clock["s + std::to_string(clockIndex) + "] PHCFG_START"s;
        status = WaitTillDone(busyAddr, doneMask, errorMask, title);
    }
    else
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

    if (WriteRegister(0x0023, reg23val & ~PHCFG_START) != OpStatus::Success) // redundant clear
        return ReportError(OpStatus::IOFailure, "FPGA SetPllClock: failed to write registers"s);
    return status;
}

/** @brief Configures board FPGA clocks.
    @param pllIndex Index of FPGA PLL.
    @param inputFreq Input frequency.
    @param clocks List of clocks to configure.
    @return The operation status.
*/
OpStatus FPGA::SetPllFrequency(const uint8_t pllIndex, const double inputFreq, std::vector<FPGA_PLL_clock>& clocks)
{
    const uint8_t clockCount = clocks.size();
    lime::debug("FPGA SetPllFrequency: PLL[%i] input:%.3f MHz clockCount:%i", pllIndex, inputFreq / 1e6, clockCount);
    WriteRegistersBatch batch(this);
    if (!fpgaPort)
        return ReportError(OpStatus::IOFailure, "ConfigureFPGA_PLL: connection port is NULL"s);

    uint32_t gwAddr[3] = { 0, 1, 2 }; // TargetDevice, version, revision
    uint32_t gwVals[3];
    if (ReadRegisters(gwAddr, gwVals, 3) != OpStatus::Success)
        return ReportError(OpStatus::IOFailure, "FPGA SetPllFrequency: failed to read registers"s);
    const bool waitForDone = HasWaitForDone(gwVals[0], gwVals[1], gwVals[2]);
    bool willDoPhaseSearch = false;

    if (pllIndex > 15)
        return ReportError(OpStatus::OutOfRange, "FPGA SetPllFrequency: PLL index(%i) out of range [0-15]", pllIndex);

    //check if all clocks are above 5MHz
    const double PLLlowerLimit = 5e6;
    if (inputFreq < PLLlowerLimit)
        return ReportError(
            OpStatus::OutOfRange, "FPGA SetPllFrequency: PLL[%i] input frequency must be >=%g MHz", pllIndex, PLLlowerLimit / 1e6);
    for (int i = 0; i < clockCount; ++i)
    {
        lime::debug("CLK[%i] Fout:%.3f MHz bypass:%i phase:%g findPhase: %i",
            clocks[i].index,
            clocks[i].outFrequency / 1e6,
            clocks[i].bypass,
            clocks[i].phaseShift_deg,
            clocks[i].findPhase);
        willDoPhaseSearch |= clocks[i].findPhase;
        if (clocks[i].outFrequency < PLLlowerLimit && !clocks[i].bypass)
            return ReportError(OpStatus::OutOfRange,
                "FPGA SetPllFrequency: PLL[%i], clock[%i] must be >=%g MHz",
                pllIndex,
                i,
                PLLlowerLimit / 1e6);
    }

    const int drct_clk_ctrl_0005 = ReadRegister(0x0005);
    const int reg23 = ReadRegister(0x0023);
    const int reg25 = ReadRegister(0x0025);
    if (drct_clk_ctrl_0005 < 0 || reg23 < 0 || reg25 < 0)
        return ReportError(OpStatus::IOFailure, "FPGA SetPllFrequency: failed to read registers"s);
    uint16_t reg23val = reg23;

    //disable direct clock source
    batch.WriteRegister(0x0005, drct_clk_ctrl_0005 & ~(1 << pllIndex));
    reg23val &= ~(PLLCFG_START | PHCFG_START | PLLRST_START | PHCFG_UPDN); //clear controls
    reg23val &= ~(0x1F << 3); //clear PLL index
    reg23val |= pllIndex << 3;

    batch.WriteRegister(0x0025, reg25 | 0x80); // TODO: what's 0x80?
    batch.WriteRegister(0x0023, reg23val); //PLL_IND
    batch.Flush();

    if (!willDoPhaseSearch)
    {
        WriteRegister(0x0023, reg23val | PLLRST_START);
        if (waitForDone)
        {
            const std::string title = "FPGA PLL["s + std::to_string(pllIndex) + "] PLLRST_START"s;

            OpStatus status = WaitTillDone(busyAddr, 0x0001, 0xFF << 7, title);
            if (status != OpStatus::Success)
                return status;
        }
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        batch.WriteRegister(0x0023, reg23val & ~PLLRST_START); // redundant clear
    }

    //configure FPGA PLLs
    const double vcoLimits_Hz[2] = { 600e6, 1280e6 };

    // Collect all desired VCO frequencies
    std::map<uint64_t, uint8_t> desiredVCO; // <VCOfreq, demandByClocks>
    for (int i = 0; i < clockCount; ++i)
    {
        if (clocks[i].outFrequency == 0 || clocks[i].bypass)
            continue;

        unsigned long freq = clocks[i].outFrequency * ceil(vcoLimits_Hz[0] / clocks[i].outFrequency);
        // Fill VCO frequencies that have integer dividers of clock outputs
        while (freq >= vcoLimits_Hz[0] && freq <= vcoLimits_Hz[1])
        {
            auto it = desiredVCO.find(freq);
            if (it != desiredVCO.end())
                it->second++; // increase demand
            else // add new frequency demand
                desiredVCO.insert(std::pair<uint64_t, uint8_t>(freq, 1));
            freq += clocks[i].outFrequency;
        }
    }
    if (desiredVCO.size() == 0)
        return ReportError(OpStatus::InvalidValue, "FPGA SetPllFrequency: no suitable VCO frequencies found for requested clocks"s);

    // Find VCO that satisfies most outputs with integer dividers
    uint64_t bestFreqVCO = std::max_element(
        desiredVCO.begin(), desiredVCO.end(), [](const std::pair<uint64_t, uint8_t>& p1, const std::pair<uint64_t, uint8_t>& p2) {
            if (p1.second == p2.second)
                return p1.first < p2.first; // sort by VCO frequency
            return p1.second < p2.second;
        })->first;

    // Calculate coefficients to multiply input frequency*(M/N) up to VCO frequency
    const int N = 1;
    const int M = ceil(bestFreqVCO / inputFreq);

    // TODO: if multiple VCO frequencies would have the same demand, choose one with less deviation
    //const double deviation = fabs(bestFreqVCO - inputFreq * M / N);

    int mlow = M / 2;
    int mhigh = mlow + M % 2;
    const double Fvco = inputFreq * M / N; //actual VCO freq
    lime::debug("FPGA PLL[%i] M=%i, N=%i, Fvco=%.3f MHz (Requested %.3f MHz)", pllIndex, M, N, Fvco / 1e6, bestFreqVCO / 1e6);
    if (Fvco < vcoLimits_Hz[0] || Fvco > vcoLimits_Hz[1])
        return ReportError(OpStatus::OutOfRange,
            "FPGA SetPllFrequency: PLL[%i], VCO(%g MHz) out of range [%g:%g] MHz",
            pllIndex,
            Fvco / 1e6,
            vcoLimits_Hz[0] / 1e6,
            vcoLimits_Hz[1] / 1e6);

    uint16_t M_N_odd_byp = (M % 2 << 3) | (N % 2 << 1);
    if (M == 1)
        M_N_odd_byp |= 1 << 2; //bypass M
    if (N == 1)
        M_N_odd_byp |= 1; //bypass N
    batch.WriteRegister(0x0026, M_N_odd_byp);
    int nlow = N / 2;
    int nhigh = nlow + N % 2;
    batch.WriteRegister(0x002A, nhigh << 8 | nlow); //N_high_cnt, N_low_cnt
    batch.WriteRegister(0x002B, mhigh << 8 | mlow);

    uint16_t c7_c0_odds_byps = 0x5555; //bypass all C
    uint16_t c15_c8_odds_byps = 0x5555; //bypass all C

    // Set clock outputs
    for (int i = 0; i < clockCount; ++i)
    {
        // a bypassed or zero-frequency clock keeps its bypass bit and needs no divider;
        // computing C would divide by zero and cast infinity to int
        if (clocks[i].bypass || clocks[i].outFrequency == 0)
            continue;
        const int C = ceil(Fvco / clocks[i].outFrequency);
        if (i < 8)
        {
            if (!clocks[i].bypass && C != 1)
                c7_c0_odds_byps &= ~(1 << (i * 2)); //enable output
            c7_c0_odds_byps |= (C % 2) << (i * 2 + 1); //odd bit
        }
        else
        {
            if (!clocks[i].bypass && C != 1)
                c15_c8_odds_byps &= ~(1 << ((i - 8) * 2)); //enable output
            c15_c8_odds_byps |= (C % 2) << ((i - 8) * 2 + 1); //odd bit
        }
        const int clow = C / 2;
        const int chigh = clow + C % 2;
        batch.WriteRegister(0x002E + i, chigh << 8 | clow);
        clocks[i].rd_actualFrequency = (inputFreq * M / N) / (chigh + clow);
    }
    batch.WriteRegister(0x0027, c7_c0_odds_byps);
    batch.WriteRegister(0x0028, c15_c8_odds_byps);
    batch.Flush();

    // LimeSDR Mini, Mini v2: FPGA has only one PLL with 4 clocks
    // Other boards have separate PLL for Rx/Tx, each with 2 clocks
    bool startPLLconfig = clockCount != 4;
    for (const auto& clk : clocks)
    {
        if (clk.index == 3)
        {
            startPLLconfig = true;
            break;
        }
    }
    if (startPLLconfig)
        WriteRegister(0x0023, reg23val | PLLCFG_START);
    if (waitForDone) //wait for config to activate
    {
        const std::string title = "FPGA PLL["s + std::to_string(pllIndex) + "] PLLCFG_START"s;

        OpStatus status = WaitTillDone(busyAddr, 0x0001, 0xFF << 7, title);
        if (status != OpStatus::Success)
            return status;
    }
    else
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    WriteRegister(0x0023, reg23val & ~PLLCFG_START); // redundant clear

    for (int i = 0; i < clockCount; ++i)
    {
        if (clocks[i].bypass || clocks[i].outFrequency == 0)
            continue;
        int C = ceil(Fvco / clocks[i].outFrequency);
        float fOut_MHz = inputFreq / 1e6;
        float Fstep_us = 1 / (8 * fOut_MHz * C);
        float Fstep_deg = (360 * Fstep_us) / (1 / fOut_MHz);
        OpStatus status;
        int nSteps = 0;
        if (clocks[i].findPhase == false)
            nSteps = 0.49 + clocks[i].phaseShift_deg / Fstep_deg;
        else
            nSteps = (360.0 / Fstep_deg) - 0.5;
        status = SetPllClock(clocks[i].index, nSteps, waitForDone, clocks[i].findPhase, reg23val);
        if (status != OpStatus::Success)
            return status;
        if (clocks[i].findPhase && waitForDone)
            return OpStatus::Success;
    }
    return OpStatus::Success;
}

OpStatus FPGA::SetDirectClocking(int clockIndex)
{
    if (!fpgaPort)
        return ReportError(OpStatus::IOFailure, "SetDirectClocking: connection port is NULL"s);

    const int drct_clk_ctrl_0005 = ReadRegister(0x0005);
    if (drct_clk_ctrl_0005 < 0)
        return ReportError(OpStatus::IOFailure, "SetDirectClocking: failed to read registers"s);
    //enable direct clocking
    if (WriteRegister(0x0005, drct_clk_ctrl_0005 | (1 << clockIndex)) != OpStatus::Success)
        return ReportError(OpStatus::IOFailure, "SetDirectClocking: failed to write registers"s);
    return OpStatus::Success;
}

/// @brief Configures FPGA PLLs to LimeLight interface frequency.
/// @param txRate_Hz The transmit rate (in Hz).
/// @param rxRate_Hz The receive rate (in Hz).
/// @param txPhase The transmit phase offset (in degrees).
/// @param rxPhase The receive phase offset (in degrees).
/// @param chipIndex The chip to configure.
/// @return The operation status.
OpStatus FPGA::SetInterfaceFreq(double txRate_Hz, double rxRate_Hz, double txPhase, double rxPhase, int chipIndex)
{
    lime::debug("FPGA::SetInterfaceFreq tx:%.3f MHz rx:%.3f MHz txPhase:%g rxPhase:%g ch:%i",
        txRate_Hz / 1e6,
        rxRate_Hz / 1e6,
        txPhase,
        rxPhase,
        chipIndex);
    SelectModule(chipIndex);
    OpStatus status = OpStatus::Success;

    const uint32_t addr = 0x002A;
    uint32_t val = 0;
    if (ReadLMS7002MSPI(&addr, &val, 1) != OpStatus::Success)
        return ReportError(OpStatus::IOFailure, "FPGA SetInterfaceFreq: failed to read register 0x002A"s);
    bool bypassTx = (val & 0xF0) == 0x00;
    bool bypassRx = (val & 0x0F) == 0x0D;

    if (rxRate_Hz >= 5e6)
    {
        std::vector<FPGA::FPGA_PLL_clock> rxClocks(2);
        rxClocks[0].index = 0;
        rxClocks[0].outFrequency = bypassRx ? 2 * rxRate_Hz : rxRate_Hz;

        rxClocks[1].index = 1;
        rxClocks[1].outFrequency = rxClocks[0].outFrequency;
        rxClocks[1].phaseShift_deg = rxPhase;
        status = SetPllFrequency(1, rxRate_Hz, rxClocks);
    }
    else
        status = SetDirectClocking(1);

    if (status != OpStatus::Success)
        return status;

    if (txRate_Hz >= 5e6)
    {
        std::vector<FPGA::FPGA_PLL_clock> txClocks(2);
        txClocks[0].index = 0;
        txClocks[0].outFrequency = bypassTx ? 2 * txRate_Hz : txRate_Hz;

        txClocks[1].index = 1;
        txClocks[1].outFrequency = txClocks[0].outFrequency;
        txClocks[1].phaseShift_deg = txPhase;
        status = SetPllFrequency(0, txRate_Hz, txClocks);
    }
    else
        status = SetDirectClocking(0);
    return status;
}

/// @brief Configures FPGA PLLs to LimeLight interface frequency.
/// @param txRate_Hz The transmit rate (in Hz).
/// @param rxRate_Hz The receive rate (in Hz).
/// @param chipIndex The chip to configure.
/// @return The operation status.
OpStatus FPGA::SetInterfaceFreq(double txRate_Hz, double rxRate_Hz, int chipIndex)
{
    lime::debug("FPGA::SetInterfaceFreq tx:%.3f MHz rx:%.3f MHz channel:%i", txRate_Hz / 1e6, rxRate_Hz / 1e6, chipIndex);
    SelectModule(chipIndex);
    //PrintStackTrace();
    const int pll_ind = (chipIndex == 1) ? 2 : 0;
    const int txPLLindex = pll_ind;
    const int rxPLLindex = txPLLindex + 1;
    OpStatus status = OpStatus::Success;
    uint32_t reg20 = 0;
    bool bypassTx = false;
    bool bypassRx = false;
    bool phaseSearch = false;

    // TODO: magic numbers, are they device specific?
    const double rxPhC1 = 89.46;
    const double rxPhC2 = 1.24e-6;
    const double txPhC1 = 89.61;
    const double txPhC2 = 2.71e-7;

    const std::vector<uint32_t> spiAddr = {
        0x021, 0x022, 0x023, 0x024, 0x027, 0x02A, 0x82, 0x400, 0x40C, 0x40B, 0x400, 0x40B, 0x400
    };
    const int bakRegCnt = spiAddr.size() - 4;

    if (rxRate_Hz >= 5e6 && txRate_Hz >= 5e6)
    {
        uint32_t addr[3] = { 0, 1, 2 }; // TargetDevice, version, revision
        uint32_t vals[3];
        if (ReadRegisters(addr, vals, 3) != OpStatus::Success)
            return ReportError(OpStatus::IOFailure, "FPGA SetInterfaceFreq: failed to read registers"s);
        phaseSearch = HasFPGAClockPhaseSearch(vals[0], vals[1], vals[2]);
    }

    if (!phaseSearch)
        return SetInterfaceFreq(txRate_Hz, rxRate_Hz, txPhC1 + txPhC2 * txRate_Hz, rxPhC1 + rxPhC2 * rxRate_Hz, chipIndex);

    std::vector<uint32_t> dataRdA;
    std::vector<uint32_t> dataRdB;
    std::vector<uint32_t> dataWr;

    dataWr.resize(spiAddr.size());
    dataRdA.resize(bakRegCnt);
    dataRdB.clear();
    //backup registers
    dataWr[0] = 0x0020;
    if (ReadLMS7002MSPI(dataWr.data(), &reg20, 1) != OpStatus::Success)
        return ReportError(OpStatus::IOFailure, "FPGA SetInterfaceFreq: failed to back up register 0x0020"s);

    dataWr[0] = (1 << 31) | (0x0020u << 16) | 0xFFFD; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), 1);

    ReadLMS7002MSPI(spiAddr.data(), dataRdA.data(), bakRegCnt);

    {
        const uint32_t addr = 0x002A;
        uint32_t val = 0;
        if (ReadLMS7002MSPI(&addr, &val, 1) != OpStatus::Success)
            return ReportError(OpStatus::IOFailure, "FPGA SetInterfaceFreq: failed to read register 0x002A"s);
        bypassTx = (val & 0xF0) == 0x00;
        bypassRx = (val & 0x0F) == 0x0D;
    }

    dataWr[0] = (1 << 31) | (0x0020u << 16) | 0xFFFE; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), 1);

    for (int i = 0; i < bakRegCnt; ++i)
        if (spiAddr[i] >= 0x100)
            dataRdB.push_back(spiAddr[i]);
    ReadLMS7002MSPI(dataRdB.data(), dataRdB.data(), dataRdB.size());

    dataWr[0] = (1 << 31) | (0x0020u << 16) | 0xFFFF; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), 1);

    {
        std::vector<uint32_t> spiData = {
            0x0E9F, 0x0FFF, 0x5550, 0xE4E4, 0xE4E4, 0x0086, 0x8001, 0x028D, 0x00FF, 0x5555, 0x02CD, 0xAAAA, 0x02ED
        };
        if (bypassRx)
            spiData[5] = 0xD;
        //Load test config
        const int setRegCnt = spiData.size();
        for (int i = 0; i < setRegCnt; ++i)
            dataWr[i] = (1 << 31) | (spiAddr[i] << 16) | spiData[i]; //msbit 1=SPI write
        WriteLMS7002MSPI(dataWr.data(), setRegCnt);
    }

    bool phaseSearchSuccess = false;
    // FPGA Rx PLL, needs to have two clocks configured.
    // CLK1 needs to do phase search
    std::vector<lime::FPGA::FPGA_PLL_clock> rxClocks(2);
    rxClocks[0].index = 0;
    rxClocks[0].outFrequency = bypassRx ? 2 * rxRate_Hz : rxRate_Hz;
    rxClocks[0].phaseShift_deg = rxPhC1 + rxPhC2 * rxRate_Hz;
    rxClocks[0].findPhase = false;

    rxClocks[1] = rxClocks[0];
    rxClocks[1].index = 1;
    rxClocks[1].findPhase = true;

    const int pllConfigRetryCount = 2;
    for (int i = 0; i < pllConfigRetryCount; i++) // attempt phase search multiple times
    {
        if (SetPllFrequency(rxPLLindex, rxRate_Hz, rxClocks) == OpStatus::Success)
        {
            phaseSearchSuccess = true;
            break;
        }
        else
        {
            lime::debug("Retry%i: SetPllFrequency", i);
            std::this_thread::sleep_for(busyPollPeriod);
        }
    }

    if (!phaseSearchSuccess)
    {
        lime::error("LML RX phase search FAIL"s);
        status = OpStatus::Error;
        rxClocks[0].index = 0;
        rxClocks[0].phaseShift_deg = 0;
        rxClocks[0].findPhase = false;
        rxClocks[1].findPhase = false;
        OpStatus status = SetPllFrequency(rxPLLindex, rxRate_Hz, rxClocks);
        if (status != OpStatus::Success)
            return status;
    }

    const int readValue = ReadRegister(0x000A);
    if (readValue < 0)
        return ReportError(OpStatus::IOFailure, "FPGA SetInterfaceFreq: failed to read registers"s);
    const uint16_t reg_000A = readValue;
    WriteRegister(0x000A, reg_000A & ~(RX_EN | TX_EN | TX_PTRN_EN | RX_PTRN_EN)); // clear test patterns
    {
        std::vector<uint32_t> spiData = { 0x0E9F, 0x0FFF, 0x5550, 0xE4E4, 0xE4E4, 0x0484, 0x8001 };
        if (bypassTx)
            spiData[5] ^= 0x80;
        if (bypassRx)
            spiData[5] ^= 0x9;
        //Load test config
        const int setRegCnt = spiData.size();
        for (int i = 0; i < setRegCnt; ++i)
            dataWr[i] = (1 << 31) | (spiAddr[i] << 16) | spiData[i]; //msbit 1=SPI write
        WriteLMS7002MSPI(dataWr.data(), setRegCnt);
    }

    phaseSearchSuccess = false;
    // FPGA Tx PLL, needs to have two clocks configured.
    // any one of the clocks needs to do phase search
    std::vector<lime::FPGA::FPGA_PLL_clock> txClocks(2);
    txClocks[0].index = 0;
    txClocks[0].outFrequency = bypassTx ? 2 * txRate_Hz : txRate_Hz;
    txClocks[0].phaseShift_deg = txPhC1 + txPhC2 * txRate_Hz;
    txClocks[0].findPhase = false;

    txClocks[1] = txClocks[0];
    txClocks[1].index = 1;
    txClocks[1].findPhase = true;
    WriteRegister(0x000A, reg_000A | TX_PTRN_EN);

    for (int i = 0; i < pllConfigRetryCount; i++)
    {
        if (SetPllFrequency(txPLLindex, txRate_Hz, txClocks) == OpStatus::Success)
        {
            phaseSearchSuccess = true;
            break;
        }

        lime::debug("Retry%i: SetPllFrequency", i);
        std::this_thread::sleep_for(busyPollPeriod);
    }

    if (!phaseSearchSuccess)
    {
        lime::error("LML TX phase search FAIL"s);
        status = OpStatus::Error;
        txClocks[0].phaseShift_deg = 0;
        txClocks[0].findPhase = false;
        txClocks[1].phaseShift_deg = 0;
        txClocks[1].findPhase = false;
        OpStatus status = SetPllFrequency(txPLLindex, txRate_Hz, txClocks);
        if (status != OpStatus::Success)
            return status;
    }

    //Restore registers
    dataWr[0] = (1 << 31) | (0x0020u << 16) | 0xFFFD; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), 1);
    for (int i = 0; i < bakRegCnt; ++i)
        dataWr[i] = (1 << 31) | (spiAddr[i] << 16) | dataRdA[i]; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), bakRegCnt);
    dataWr[0] = (1 << 31) | (0x0020u << 16) | 0xFFFE; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), 1);

    int k = 0;
    for (int i = 0; i < bakRegCnt; ++i)
        if (spiAddr[i] >= 0x100)
        {
            dataWr[k] = (1 << 31) | (spiAddr[i] << 16) | dataRdB[k]; //msbit 1=SPI write
            k++;
        }
    WriteLMS7002MSPI(dataWr.data(), k);
    dataWr[0] = (1 << 31) | (0x0020u << 16) | reg20; //msbit 1=SPI write
    WriteLMS7002MSPI(dataWr.data(), 1);
    WriteRegister(0x000A, reg_000A);
    return status;
}

int FPGA::ReadRawStreamData(char* buffer, unsigned length, int epIndex, int timeout_ms)
{
    SelectModule(epIndex);
    StopStreaming();
    // TODO: connection->ResetStreamBuffers();
    WriteRegister(0x0008, 0x0100 | 0x2);
    WriteRegister(0x0007, 1);
    StartStreaming();
    int totalBytesReceived = 0; // TODO: connection->ReceiveData(buffer,length, epIndex, timeout_ms);
    StopStreaming();
    // TODO: connection->AbortReading(epIndex);
    return totalBytesReceived;
}

double FPGA::DetectRefClk(double fx3Clk)
{
    lime::debug("FPGA::DetectRefClk fx3Clk:%g", fx3Clk);
    const double fx3Cnt = 16777210; //fixed fx3 counter in FPGA
    const std::array<double, 5> clkTbl = { 10e6, 30.72e6, 38.4e6, 40e6, 52e6 };
    const uint32_t addr[] = { 0x61, 0x63 };
    const uint32_t vals[] = { 0x0, 0x0 };
    if (WriteRegisters(addr, vals, 2) != OpStatus::Success)
        return -1;

    auto start = std::chrono::steady_clock::now();
    if (WriteRegister(0x61, 0x4) != OpStatus::Success)
        return -1;

    while (1) //wait for test to finish
    {
        int completed = ReadRegister(0x65);
        if (completed < 0)
            return -1;
        if (completed & 0x4)
            break;

        auto end = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed_seconds = end - start;
        if (elapsed_seconds.count() > 0.5) //timeout
            return -1;
    }

    const uint32_t addr2[] = { 0x72, 0x73 };
    uint32_t vals2[2];
    if (ReadRegisters(addr2, vals2, 2) != OpStatus::Success)
        return -1;

    double count = (vals2[0] | (vals2[1] << 16)); //cock counter
    count *= fx3Clk / fx3Cnt; //estimate ref clock based on FX3 Clock
    lime::debug("Estimated reference clock %1.4f MHz", count / 1e6);

    // Pick the closest known frequency, but only if the measurement is within
    // tolerance of it. Otherwise silently choosing the nearest entry would
    // configure a wrong clock and skew all derived frequencies.
    std::size_t bestIndex = 0;
    double bestDelta = fabs(count - clkTbl[0]);
    for (std::size_t i = 1; i < clkTbl.size(); ++i)
    {
        const double delta = fabs(count - clkTbl[i]);
        if (delta < bestDelta)
        {
            bestDelta = delta;
            bestIndex = i;
        }
    }

    const double tolerance = clkTbl[bestIndex] * 0.01; // 1%
    if (bestDelta > tolerance)
    {
        lime::error("FPGA::DetectRefClk measured %1.4f MHz does not match any known reference clock (closest %1.2f MHz)",
            count / 1e6,
            clkTbl[bestIndex] / 1e6);
        return -1;
    }
    lime::info("Reference clock %1.2f MHz", clkTbl[bestIndex] / 1e6);
    return clkTbl[bestIndex];
}

/// @brief Gets the information about the gateware of the device from the FPGA.
/// @return The gateware information of the FPGA.
FPGA::GatewareInfo FPGA::GetGatewareInfo()
{
    GatewareInfo info{};
    info.boardID = 0;
    info.version = 0;
    info.revision = 0;
    info.hardwareVersion = 0;

    const uint32_t addrs[4] = { 0x0000, 0x0001, 0x0002, 0x0003 };
    uint32_t data[4];
    if (ReadRegisters(addrs, data, 4) != OpStatus::Success)
        return info;

    info.boardID = data[0];
    info.version = data[1];
    info.revision = data[2];
    info.hardwareVersion = data[3] & 0xF;
    // const uint8_t BOM_version = (data[3] >> 4) & 0x7; // bill of materials
    return info;
}

/// @brief Converts the Gateware information descriptor into an SDR Device descriptor.
/// @param gw The gateware information to convert.
/// @param[out] desc The descriptor to output the information to.
void FPGA::GatewareToDescriptor(const FPGA::GatewareInfo& gw, SDRDescriptor& desc)
{
    desc.gatewareTargetBoard = GetDeviceName(static_cast<eLMS_DEV>(gw.boardID));
    desc.gatewareVersion = std::to_string(gw.version);
    desc.gatewareRevision = std::to_string(gw.revision);
    desc.hardwareVersion = std::to_string(gw.hardwareVersion);
}

OpStatus FPGA::SelectModule(uint8_t chipIndex)
{
    return WriteRegister(0xFFFF, 1 << chipIndex);
}

/// @brief Enables which submodules SPI should be written to.
/// @param enableMask bit mask of which module SPI should be active.
/// If multiple submodules are enabled, reading operations are undefined.
OpStatus FPGA::SubmoduleSPIEnableMask(uint16_t enableMask)
{
    return WriteRegister(0xFFFF, enableMask);
}

/// @brief Returns flags of current gateware supported features.
/// Same device FPGA gateware can be equiped with different set of functionality,
/// use these flags to check which functionality can be used.
GatewareFeatures FPGA::GetFeatures() const
{
    return mFeatures;
}

/// @brief Set flags of current gateware supported features.
void FPGA::SetFeatures(const GatewareFeatures& flags)
{
    mFeatures = flags;
}

/// @brief Sets up the variable receive packet size (if the device supports it)
/// @param packetSize The target size of the packet
/// @param payloadSize The side of the whole payload
/// @param sampleSize The size of a single sample
/// @param chipId The ID of the chip to set up
/// @return The packet size after the changes (returns @p packetSize if not supported)
uint32_t FPGA::SetUpVariableRxSize(uint32_t requestSamplesCount, int sampleSize, int channelCount, uint8_t chipId)
{
    constexpr uint32_t headerSize = sizeof(StreamHeader);
    constexpr uint32_t defaultPacketSize = 4096;
    if (sampleSize <= 0 || channelCount <= 0)
    {
        lime::error("SetUpVariableRxSize: invalid sample size (%i) or channel count (%i)", sampleSize, channelCount);
        return defaultPacketSize;
    }
    const int busSize = mFeatures.databusWidth;
    uint32_t packetSize = GetPacketSizeForBusSize(requestSamplesCount, sampleSize, channelCount, busSize);
    if (packetSize <= headerSize || packetSize > defaultPacketSize)
    {
        lime::error("SetUpVariableRxSize: computed invalid packet size (%u), using %u", packetSize, defaultPacketSize);
        packetSize = defaultPacketSize;
    }

    const uint32_t iqSamplesCount = (packetSize - headerSize) / (sampleSize * 2);
    SelectModule(chipId);
    uint32_t requestAddr[] = { 0x0019, 0x000E };
    uint32_t requestData[] = { packetSize, iqSamplesCount };
    if (WriteRegisters(requestAddr, requestData, 2) != OpStatus::Success)
        lime::error("SetUpVariableRxSize: failed to write packet size registers"s);

    return packetSize;
}

OpStatus FPGA::OEMTestSetup(TestID testId, double timeout)
{
    uint16_t completed;
    uint32_t addr[] = { 0x61, 0x63 };
    uint32_t vals[] = { 0x0, 0x0 };
    uint16_t test = static_cast<uint16_t>(testId);
    if (WriteRegisters(addr, vals, 2) != OpStatus::Success)
        return OpStatus::IOFailure;

    auto start = std::chrono::steady_clock::now();
    if (WriteRegister(0x61, test) != OpStatus::Success)
        return OpStatus::IOFailure;

    if (timeout < 0)
        return OpStatus::Success;

    while (1)
    {
        const int readValue = ReadRegister(0x65);
        if (readValue < 0)
            return ReportError(OpStatus::IOFailure, "FPGA OEMTestSetup: failed to read test status"s);
        completed = readValue;
        if ((completed & test) == test)
            return OpStatus::Success;

        auto end = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed_seconds = end - start;
        if (elapsed_seconds.count() > timeout)
            return OpStatus::Error;
    }
}

OpStatus FPGA::ConfigureSamplesStream(uint32_t channelsEnableMask, lime::DataFormat samplesFormat, bool sisoddr, bool trxiqpulse)
{
    // int channelCount = 0;
    // for (int i = 0; i < 8; ++i)
    // {
    //     if (channelsEnableMask & (1 << i))
    //         ++channelCount;
    // }
    bool MIMO_EN = 1; // channelCount > 1;
    bool TRXIQ_PULSE_ON = trxiqpulse;
    bool DDR_EN = 0;

    if (sisoddr)
    {
        MIMO_EN = 0;
        TRXIQ_PULSE_ON = 0;
        DDR_EN = 1;
    }

    uint16_t reg8 = 0;
    reg8 |= MIMO_EN << 8; // MIMO_EN: 0-OFF, 1-ON
    reg8 |= (TRXIQ_PULSE_ON ? 1 : 0) << 7; // TRIQ_PULSE: 0-OFF, 1-ON
    reg8 |= (DDR_EN ? 1 : 0) << 6; // DDR_EN: 0-SDR, 1-DDR
    reg8 |= 0 << 5; // MODE: 0-TRXIQ, 1-JESD207 (not implemented)

    uint16_t smpl_width;
    switch (samplesFormat)
    {
    case DataFormat::I12:
        smpl_width = 2;
        break;
    case DataFormat::I16:
    default:
        smpl_width = 0;
        break;
    }
    reg8 |= smpl_width;

    uint32_t addrs[] = { 0x0008, 0x0007 };
    uint32_t values[] = { reg8, channelsEnableMask };
    return WriteRegisters(addrs, values, 2);
}

OpStatus FPGA::ResetPacketCounters(uint16_t chipId)
{
    lime::debug("FPGA: %s", __func__);
    // reset Tx received/dropped packets counters
    const uint16_t startAddress = 0x7FE1 + (chipId * 5);
    uint32_t addrs[] = { startAddress, startAddress, startAddress };
    uint32_t values[] = { 0, 3, 0 };
    return WriteRegisters(addrs, values, 3);
}

OpStatus FPGA::StopWaveformPlayback()
{
    lime::debug("FPGA: %s", __func__);
    return WriteRegister(0x000D, 0); //stop WFM
}

OpStatus FPGA::ReadTxPacketCounters(uint16_t chipId, uint32_t* fpgaTxPktIngressCount, uint32_t* fpgaTxPktDropCounter)
{
    SubmoduleSPIEnableMask(1 << chipId);
    const uint16_t addr = 0x7FE1 + chipId * 5;
    const uint32_t addrs[] = { addr + 1u, addr + 2u, addr + 3u, addr + 4u };
    uint32_t values[4];
    OpStatus status = ReadRegisters(addrs, values, 4);
    if (status != OpStatus::Success)
        return status;
    if (fpgaTxPktIngressCount)
        *fpgaTxPktIngressCount = (values[0] << 16) | values[1];
    if (fpgaTxPktDropCounter)
        *fpgaTxPktDropCounter = (values[2] << 16) | values[3];
    return status;
}

} //namespace lime

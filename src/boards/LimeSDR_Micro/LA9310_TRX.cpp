#include "LA9310_TRX.h"

#include "streaming/AvgRmsCounter.h"
#include "comms/IDMA.h"
#include "FPGA/FPGA_common.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/StreamMeta.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/IToneGenerator.h"
#include "chips/LMS7002M/LMS7002MCSR_Data.h"
#include "protocols/LMSBoards.h"
#include "threadHelper.h"
#include "utilities/DeltaVariable.h"
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <iostream>

#include "streaming/samplesConversion.h"

#include "streaming/BufferInterleaving.h"
#include "chips/LA9310/firmware/m4_commands.h"
#include "chips/LA9310/firmware/LA9310_FW_Impl.h"
#include "chips/LA9310/firmware/IQStreamer_DMA.h"
#include "chips/LA9310/PHYTimer.h"
#include "chips/LA9310/vspa/VSPA_mailbox.h"
#include "chips/LA9310/firmware/proxy_data.h"
#include "comms/PCIe/LA9310_PCIe.h"
#include "chips/LA9310/firmware/m4_events.h"

#include <algorithm>
#include <cassert>
#include <ciso646>
#include <complex>
#include <queue>
#include <cstdio>
#include <memory>
#include <pthread.h>
#include <time.h>
#include <cinttypes>

using namespace std::literals::string_literals;

namespace lime {

using namespace std;
using namespace std::chrono;

static constexpr bool showStats{ false };
static constexpr bool addZeroesToBurstEnds = true;

static constexpr int statsPeriod_ms{ 1000 };
// 12-bit packed Rx samples (fw_config_t::rx_packed12) come in blocks of 768 samples, 3 bytes each
static constexpr uint32_t RxPacked12BlockSamples{ 768 };
static constexpr uint32_t RxPacked12BlockBytes{ RxPacked12BlockSamples * 3 };

static constexpr int64_t ts_to_us(int64_t fs, int64_t ts)
{
    int64_t n = (ts / fs);
    int64_t r = (ts % fs);
    return n * 1000000 + ((r * 1000000) / fs);
}

template<class T> static uint32_t indexListToMask(const std::vector<T>& indexes)
{
    uint32_t mask = 0;
    for (T bitIndex : indexes)
        mask |= 1 << bitIndex;
    return mask;
}

static int ReadySlots(uint32_t writer, uint32_t reader, uint32_t ringSize)
{
    writer &= (ringSize - 1);
    reader &= (ringSize - 1);
    assert(writer < ringSize);
    assert(reader < ringSize);
    if (writer >= reader)
        return writer - reader;
    else
        return ringSize - reader + writer;
}

// LIME_TX_TRACE=<file>: binary timing trace of the Tx/Rx paths for offline correlation (diagnostic, off by default).
// Records are 32 bytes {t_ns CLOCK_MONOTONIC, a, b, c, d|type<<24}; a lock-free ring drained by a low-priority thread.
// Types: 'W' Transmit() entry (a=ts b=rxpos c=count d=flush|fifo<<1), 'w' Transmit() return (a=ts c=pushed),
// 'S' TCD submit (a=txts b=rxpos c=bytes|req16<<16 d=flags|pending<<8|fifo<<16), 'M' firmware counters changed (monitor
// thread, a=done b=rxpos c=udr d=drop|0<<12; staging: proxy tx_udr/tx_drop), 'D' Rx DMA buffer (a=rx ts end b=diff), 'R' Rx read return (a=ts
// c=count), 'I' Tx loop start (a=done raw), 'U' underrun seen by the Tx loop (a=udr b=rxpos).
namespace {
struct TraceRec {
    uint64_t t;
    int64_t a;
    int64_t b;
    uint32_t c;
    uint32_t d;
};
struct TraceSlot {
    std::atomic<uint64_t> seq{ 0 };
    TraceRec r;
};
class TxTrace
{
  public:
    static TxTrace& Get()
    {
        static TxTrace t;
        return t;
    }
    bool on() const { return enabled; }
    static uint64_t now()
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return uint64_t(ts.tv_sec) * 1000000000ull + ts.tv_nsec;
    }
    void add(char type, int64_t a, int64_t b = 0, uint32_t c = 0, uint32_t d = 0)
    {
        if (!enabled)
            return;
        const uint64_t i = head.fetch_add(1, std::memory_order_relaxed);
        TraceSlot& s = ring[i & mask];
        s.r = TraceRec{ now(), a, b, c, (d & 0xFFFFFF) | (uint32_t(uint8_t(type)) << 24) };
        s.seq.store(i + 1, std::memory_order_release);
    }

  private:
    static constexpr uint64_t size = 1u << 20;
    static constexpr uint64_t mask = size - 1;
    bool enabled{ false };
    std::atomic<uint64_t> head{ 0 };
    std::unique_ptr<TraceSlot[]> ring;
    FILE* f{ nullptr };
    std::thread drain;
    TxTrace()
    {
        const char* path = std::getenv("LIME_TX_TRACE");
        if (!path || !*path)
            return;
        f = fopen(path, "wb");
        if (!f)
            return;
        ring.reset(new TraceSlot[size]);
        enabled = true;
        drain = std::thread([this] {
            uint64_t n = 0, dropped = 0;
            std::vector<TraceRec> buf;
            buf.reserve(8192);
            for (;;)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                const uint64_t h = head.load(std::memory_order_acquire);
                while (n < h)
                {
                    TraceSlot& s = ring[n & mask];
                    const uint64_t q = s.seq.load(std::memory_order_acquire);
                    if (q == n + 1)
                    {
                        buf.push_back(s.r);
                        ++n;
                    }
                    else if (q > n + 1 || h - n > size)
                    {
                        ++dropped;
                        ++n;
                    }
                    else
                        break; // producer still writing
                    if (buf.size() == 8192)
                    {
                        fwrite(buf.data(), sizeof(TraceRec), buf.size(), f);
                        buf.clear();
                    }
                }
                if (!buf.empty())
                {
                    fwrite(buf.data(), sizeof(TraceRec), buf.size(), f);
                    buf.clear();
                }
                fflush(f);
            }
        });
#ifdef __linux__
        pthread_setname_np(drain.native_handle(), "lime:Trc");
#endif
        drain.detach();
    }
};
} // namespace

struct DMATransactionCounter {
    uint64_t requests{ 0 };
    uint64_t completed{ 0 };
};

/// @brief Constructs a new LA9310_TRX object.
/// @param rx The DMA communications interface to receive the data from.
/// @param tx The DMA communications interface to send the data to.
/// @param f The FPGA to use in this stream.
/// @param chip The LMS7002M chip to use in this stream.
/// @param moduleIndex The ID of the chip to use.
LA9310_TRX::LA9310_TRX(std::shared_ptr<LA9310_IQStreamer> iqstreamer, std::shared_ptr<LA9310_PCIe> pcie)
    : iqstreamer(iqstreamer)
    , pcie(pcie)
    , mCallback_logMessage(nullptr)
    , mStreamEnabled(false)
{
    mTimestampOffset = 0;

    // The firmware posts its counters there, the CPU polls them without syncing
    if (pcie->AllocDMABuffer(sizeof(proxy_data_t), proxy_mem, DMAPool::Uncached, DMADirection::FromDevice) == OpStatus::Success)
        iqstreamer->SetProxyDataBuffer(proxy_mem);

    // Separate buffers for each direction, so that their syncs do only the cache maintenance that's needed. The Rx
    // buffers are sized by RxSetup().
    constexpr uint32_t slice_size = 1024 * 1024;
    if (pcie->AllocDMABuffer(slice_size, txiqflood_mem, DMAPool::Cached, DMADirection::ToDevice) != OpStatus::Success)
    {
        txiqflood_mem = DMA_Buffer();
        return;
    }
    memset(txiqflood_mem.va<void*>(), 0x55, txiqflood_mem.size());
    pcie->DMA_SyncForDevice(txiqflood_mem);
}

LA9310_TRX::~LA9310_TRX()
{
    Stop();
    Teardown();
    if (proxy_mem.size() != 0)
        iqstreamer->ClearProxyDataBuffer();
    pcie->FreeDMABuffer(proxy_mem);
    for (DMA_Buffer& laneMem : rx_lane_dma_mem)
        pcie->FreeDMABuffer(laneMem);
    pcie->FreeDMABuffer(txiqflood_mem);
}

/// @brief Gets the current timestamp of the hardware.
/// @return The current timestamp of the hardware.
uint64_t LA9310_TRX::GetHardwareTimestamp() const
{
    return iqstreamer->GetHardwareTimestamp() + mTimestampOffset;
}

/// @brief Sets the hardware timestamp.
/// @param now The current timestamp to set.
/// @return The status of the operation.
OpStatus LA9310_TRX::SetHardwareTimestamp(const uint64_t now)
{
    mTimestampOffset = now - iqstreamer->GetHardwareTimestamp();
    return OpStatus::Success;
}

/// @brief Sets up the stream of this looper.
/// @param cfg The configuration settings to set up the stream with.
/// @return The status of the operation.
OpStatus LA9310_TRX::Setup(const StreamConfig& cfg)
{
    if (mStreamEnabled)
        return ReportError(OpStatus::Busy, "Samples streaming already running"s);

    if (txiqflood_mem.size() == 0 || proxy_mem.size() == 0)
        return ReportError(OpStatus::NoMemory, "No DMA memory, device might be in use by another stream"s);

    OpStatus status;

    // if (cfg.linkFormat != DataFormat::I16)
    //     return ReportError(OpStatus::InvalidValue, "Unsupported stream link format"s);

    mTx.packetsToBatch = 6;
    mRx.packetsToBatch = 6;

    bool needTx = cfg.channels.at(TRXDir::Tx).size() > 0;
    bool needRx = cfg.channels.at(TRXDir::Rx).size() > 0;

    mConfig = cfg;
    // The link is 16 bit, user can select if the values within are 16bit or 12bit fullscale. Firmware that packs the Rx
    // samples to 12 bits streams Rx only.
    mRxPacked12 = iqstreamer->IsRxPacked12();
    mConfig.linkFormat = mRxPacked12 ? DataFormat::I12 : DataFormat::I16;
    if (mRxPacked12 && needTx)
        return ReportError(
            OpStatus::NotSupported, "LimeSDR-Micro: the VSPA firmware packs Rx samples to 12 bits, it can't stream Tx");

    if (!needTx && !needRx)
        return OpStatus::Success;

    status = OpStatus::Success;
    RxTeardown();
    if (needRx)
        status = RxSetup();

    if (status != OpStatus::Success)
    {
        printf("Rx setup failed\n");
        return status;
    }

    TxTeardown();
    if (needTx)
    {
        // The tone generator keeps running after the program that started it (limeConfig --txtone) and while it runs
        // the VSPA reads no streamed samples: every Transmit() would wait for DMA buffers that never free. The stream
        // takes the DAC back. Stopping a tone also aborts the Tx lane, so before TxSetup() arms it; the VSPA ignores the
        // request when no tone runs.
        std::shared_ptr<IToneGenerator> tone = iqstreamer->GetTxToneGenerator(0);
        if (!tone || tone->Enabled(false) != OpStatus::Success)
            lime::warning("Failed to stop the Tx tone generator, Tx samples might not be transmitted"s);
        status = TxSetup();
    }

    if (status != OpStatus::Success)
    {
        printf("Tx setup failed\n");
        return status;
    }

    mNeedsRearm = false; // setup has just armed the pipelines
    return status;
}

const StreamConfig& LA9310_TRX::GetConfig() const
{
    return mConfig;
}

/// @brief Starts the stream of this looper.
OpStatus LA9310_TRX::Start()
{
    OpStatus status;
    if (mStreamEnabled)
        return OpStatus::Success;

    if (mPrepareStart)
        mPrepareStart();
    status = StageStart();
    if (status != OpStatus::Success)
        return status;

    // The stream time counts the samples of the Tx channel, the one whose timestamps the firmware schedules, or of the
    // first Rx channel. Configured before anything is submitted: Tx submissions are held back by its horizon.
    const auto& txChannels = mConfig.channels.at(TRXDir::Tx);
    const auto& rxChannels = mConfig.channels.at(TRXDir::Rx);
    if (!txChannels.empty())
        iqstreamer->ConfigureStreamClock(TRXDir::Tx, ApiToVSPATxChannel(txChannels.front()), mConfig.hintSampleRate);
    else if (!rxChannels.empty())
        iqstreamer->ConfigureStreamClock(TRXDir::Rx, ApiToVSPARxChannel(rxChannels.front()), mConfig.hintSampleRate);

    mRx.terminate.store(false, std::memory_order_relaxed);
    mTx.terminate.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(streamMutex);
        mStreamEnabled = true;
        streamActive.notify_all();
    }
    if (mRxDirect.enabled)
    {
        std::lock_guard<std::mutex> lock(mRxDirect.mutex);
        mRxDirect.periodStart = std::chrono::steady_clock::now();
        mRxDirect.running.store(true, std::memory_order_release);
    }
    if (mTxDirect.enabled)
    {
        // batches written before the start go first
        std::lock_guard<std::mutex> lock(mTxDirect.mutex);
        mTxDirect.periodStart = std::chrono::steady_clock::now();
        mTxDirect.running.store(true, std::memory_order_relaxed);
        if (TxDirectSubmitPending() != OpStatus::Success)
            lime::error("Tx: failed to submit samples written before the stream start"s);
    }

    // VSPA start
    const mbox_opc_e command = MBOX_OPC_STREAM_START;
    uint32_t hiword = command << 24;
    uint32_t loword = 0;

    if (mConfig.extraConfig.waitPPS)
    {
        hiword |= 0x1;
        PHYTimer& phytimer = iqstreamer->fw->phytimer;
        const uint32_t last_pps_in = phytimer.GetTimerControl(13).ReadCounter();
        uint32_t phytime_now = phytimer.GetTimerControl(10).ReadCounter();
        if (phytime_now - last_pps_in < mConfig.hintSampleRate * 0.8)
        {
            loword = last_pps_in + mConfig.hintSampleRate; // expected next PPS in time
        }
        else
        {
            loword = last_pps_in + 2 * mConfig.hintSampleRate; // skip to second PPS
        }
    }

    uint64_t value = (uint64_t(hiword) << 32) | loword;
    uint64_t result = 0;
    const uint32_t phytimeBefore = iqstreamer->ReadPhyTimer();
    status = iqstreamer->fw->mailbox->Message(0, 0, value, &result);
    if (status != OpStatus::Success)
        return status;

    uint32_t origin = 0;
    if (iqstreamer->ReadStreamOrigin(&origin))
        iqstreamer->StartStreamClock(origin); // exact, the firmware has set it before replying
    else if (mConfig.extraConfig.waitPPS)
        iqstreamer->StartStreamClock(loword);
    else
    {
        // Older firmware: it takes the origin 256 ticks after the PHY timer value at which it handles the command, some
        // time within the command's round trip
        const uint32_t phytimeAfter = iqstreamer->ReadPhyTimer();
        iqstreamer->StartStreamClock(phytimeBefore + (phytimeAfter - phytimeBefore) / 2 + 256);
    }
    return status;
}

/// @brief Arms the VSPA pipelines so the stream is ready to start.
/// Setup() leaves the pipelines armed, Stop() aborts them, so they need to be armed again before the next start.
OpStatus LA9310_TRX::StageStart()
{
    if (mStreamEnabled || !mNeedsRearm)
        return OpStatus::Success;

    OpStatus status = RxArm();
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to arm Rx pipelines"s);
    status = TxArm();
    if (status != OpStatus::Success)
        return ReportError(status, "Failed to arm Tx pipeline"s);
    mNeedsRearm = false;
    return OpStatus::Success;
}

/// @brief Stops the stream and cleans up all the memory.
void LA9310_TRX::Stop()
{
    if (!mStreamEnabled)
        return;
    mStreamEnabled = false;

    if (mRx.stage.load(std::memory_order_relaxed) == Stream::ReadyStage::Active)
    {
        mRx.terminate.store(true, std::memory_order_relaxed);
        {
            std::unique_lock lck{ mRx.mutex };
            while (mRx.stage.load(std::memory_order_relaxed) == Stream::ReadyStage::Active)
                mRx.cv.wait(lck);
        }

        if (mCallback_logMessage)
        {
            char msg[256];
            std::snprintf(msg, sizeof(msg), "Rx%i stop: packetsIn: %" PRIi64, 0, mRx.stats.packets);
            mCallback_logMessage(LogLevel::Verbose, msg);
        }
    }

    if (mRxDirect.enabled)
    {
        // Receive() sees running cleared within a Wait() step and returns
        mRxDirect.running.store(false, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(mRxDirect.mutex);
        RxDirectRelease();
        RxDirectReset();
    }

    // wait for loop ends
    if (mTx.stage.load(std::memory_order_relaxed) == Stream::ReadyStage::Active)
    {
        mTx.terminate.store(true, std::memory_order_relaxed);
        if (mTx.fifo)
            mTx.fifo->wakeReader(); // the Tx loop may be waiting for samples
        {
            std::unique_lock lck{ mTx.mutex };
            while (mTx.stage.load(std::memory_order_relaxed) == Stream::ReadyStage::Active)
                mTx.cv.wait(lck);
        }
    }

    if (mTxDirect.enabled)
    {
        // Transmit() sees running cleared within a Wait() step and returns, nothing is submitted after the abort below
        mTxDirect.running.store(false, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(mTxDirect.mutex);
        TxDirectReset();
    }

    uint32_t txStopMask = 0;
    for (uint32_t ch : mConfig.channels.at(TRXDir::Tx))
        txStopMask |= (1 << ch);

    uint32_t rxStopMask = 0;
    for (uint32_t ch : mConfig.channels.at(TRXDir::Rx))
        rxStopMask |= (1 << ch);

    OpStatus status = iqstreamer->PipelineEnable(rxStopMask, txStopMask, false);
    if (status != OpStatus::Success)
    {
        printf("failed to disable stream\n");
    }
    mNeedsRearm = true;
    iqstreamer->StopStreamClock();

    for (int i = 0; i < 4; ++i)
    {
        if (iqstreamer->rx_dma[i])
            iqstreamer->rx_dma[i]->Enable(false);
    }

    if (iqstreamer->tx_dma)
        iqstreamer->tx_dma->Enable(false);

    if (mRx.stagingPacket != nullptr)
    {
        mRx.packetsPool->push(mRx.stagingPacket, true);
        mRx.stagingPacket = nullptr;
    }
    if (mRx.fifo)
    {
        while (mRx.fifo->pop(&mRx.stagingPacket, false))
            mRx.packetsPool->push(mRx.stagingPacket, true);
        mRx.fifo->clear();
        mRx.stagingPacket = nullptr;
    }
    if (mTx.stagingPacket != nullptr)
    {
        mTx.packetsPool->push(mTx.stagingPacket, true);
        mTx.stagingPacket = nullptr;
    }
    if (mTx.fifo)
    {
        while (mTx.fifo->pop(&mTx.stagingPacket, false))
            mTx.packetsPool->push(mTx.stagingPacket, true);
        mTx.fifo->clear();
        mTx.stagingPacket = nullptr;
    }

    mRx.lastTimestamp.store(0, std::memory_order_relaxed);
}

/// @brief Stops all the running streams and clears up the memory.
void LA9310_TRX::Teardown()
{
    RxTeardown();
    TxTeardown();
}

std::vector<DMA_Buffer> SubdivideBuffer(DMA_Buffer buf, size_t blockSize, size_t maxBlockCount)
{
    std::vector<DMA_Buffer> blocks;
    maxBlockCount = std::min(maxBlockCount, buf.size() / blockSize);
    blocks.resize(maxBlockCount);
    for (size_t i = 0; i < blocks.size(); ++i)
    {
        blocks[i] = buf.subspan(0, blockSize);
        buf = buf.subspan(blockSize, buf.size() - blockSize);
    }
    return blocks;
}

/// @brief Primes the VSPA Rx pipelines and fills their DMA tables, so they are ready for stream start.
/// Called on Setup(), and by StageStart() after Stop(), because Stop() aborts the pipelines.
OpStatus LA9310_TRX::RxArm()
{
    mRx.lastTimestamp.store(0, std::memory_order_relaxed);
    mRxNextTs = -1;
    mRxGapFilled = 0;
    {
        // priming resets the VSPA's done counters
        std::lock_guard<std::mutex> lock(mRxDirect.mutex);
        RxDirectReset();
    }

    const uint32_t laneCount = mConfig.channels.at(TRXDir::Rx).size();
    if (laneCount == 0)
        return OpStatus::Success;

    const uint32_t rx_lanes_mask = ~((~0u) << laneCount);
    // priming resets the lanes' TCD FIFOs and DMA counters
    OpStatus status = iqstreamer->PipelineEnable(rx_lanes_mask, 0, true);
    if (status != OpStatus::Success)
        return status;

    const uint32_t xfer_size = mRxArgs.packetSize * mRxArgs.packetsToBatch;
    for (uint32_t l = 0; l < laneCount; ++l)
    {
        // prefill DMA table, for continuous operation
        for (size_t i = 0; i < rx_buffers[l].size(); ++i)
        {
            status = iqstreamer->rx_dma[l]->SubmitTransfer(rx_buffers[l][i], xfer_size, 0, 0);
            if (status != OpStatus::Success)
            {
                printf("Failed rx tcd prefil\n");
                return status;
            }
            pcie->DMA_SyncForDevice(rx_buffers[l][i]);
        }
    }
    return OpStatus::Success;
}

OpStatus LA9310_TRX::RxSetup()
{
    OpStatus status;
    status = iqstreamer->PipelineEnable(0xF, 0x0, false);
    // IQStreamer_DMA::Wait() of the Rx lanes
    pcie->EnableEvents(1 << M4_EVENT::VSPA_DDR_WRITE_DONE, 1 << M4_EVENT::VSPA_DDR_WRITE_DONE);

    {
        int pipeIndex = 0;
        for (int channelIndex : mConfig.channels.at(TRXDir::Rx))
        {
            auto rxdma = iqstreamer->rx_dma[pipeIndex];
            if (!rxdma)
                return OpStatus::NotSupported;

            status = rxdma->Enable(false);
            if (status != OpStatus::Success)
                return status;

            // 12-bit packing keeps the top bits of 16-bit full scale samples, I12 is scaled down when reading them
            status = iqstreamer->SetPipelineSampleFormat(TRXDir::Rx, pipeIndex, mRxPacked12 ? DataFormat::I16 : mConfig.format);
            if (status != OpStatus::Success)
            {
                if (status == OpStatus::NotSupported)
                {
                    // hardware does not natively provide requested format, CPU will do the conversion.
                }
                else
                    return status;
            }

            status = iqstreamer->SetPipelineChannel(TRXDir::Rx, pipeIndex++, ApiToVSPARxChannel(channelIndex));
            if (status != OpStatus::Success)
                return status;
        }
    }

    mRx.fifo = std::make_unique<PacketsFIFO<StreamPacket*>>(512);
    mRx.terminate.store(false, std::memory_order_relaxed);

    mRx.lastTimestamp.store(0, std::memory_order_relaxed);
    mRxNextTs = -1;
    mRxGapFilled = 0;
    {
        const char* gf = std::getenv("LIME_RX_GAP_FILL");
        mRxGapFill = !(gf && gf[0] == '0');
    }
    {
        // TDD at high sample rates: the VSPA drops the Rx samples that overlap Tx bursts, Receive() returns zeros for
        // them (with gap fill)
        const char* hd = std::getenv("LIME_HALF_DUPLEX");
        mRxHalfDuplex = hd && hd[0] == '1';
        mRxHalfDuplexGaps = 0;
        status = iqstreamer->SetRxHalfDuplex(mRxHalfDuplex);
        if (status == OpStatus::NotSupported)
        {
            lime::warning("Rx: VSPA firmware does not support half duplex, streaming full duplex");
            mRxHalfDuplex = false;
        }
        else if (status != OpStatus::Success)
            return status;
        if (mRxHalfDuplex)
            lime::info("Rx: half duplex, Rx samples overlapping Tx bursts are dropped");
    }
    const int chCount = std::max(mConfig.channels.at(lime::TRXDir::Rx).size(), mConfig.channels.at(lime::TRXDir::Tx).size());
    const int sampleSize = mRxPacked12 ? 3 : 4; // bytes per IQ pair in the DMA buffers

    // A packed transfer is made of whole 768-sample blocks, so they are the packets
    uint32_t packetSize = mRxPacked12 ? RxPacked12BlockBytes : 2048;
    mRx.samplesInPkt = (packetSize) / (sampleSize * chCount);

    // The VSPA fills the lane's DMA buffers in turn without waiting for the reader, which may fall behind by
    // rxBufferCount - 1 transfers. Size the transfers so that those last at least rxMinBufferedTime. A transfer is made
    // of whole packets (the VSPA writes a packet per DDR burst), its output block reports it.
    constexpr uint32_t rxBufferCount = MFIFO_SIZE; // a TCD and an output block slot per buffer
    constexpr double rxMinBufferedTime = 0.005;
    constexpr uint32_t rxMaxPacketsToBatch = 64; // 128 KiB transfers, rxBufferCount of them stay within the 4 MiB a
        // contiguous DMA buffer can have, and they fit a StreamPacket
    uint32_t packetsToBatch = 8; // without a sample rate hint
    if (mConfig.hintSampleRate > 0)
    {
        const double bytesPerTransfer = rxMinBufferedTime * mConfig.hintSampleRate * sampleSize / (rxBufferCount - 1);
        packetsToBatch = std::ceil(bytesPerTransfer / packetSize);
    }
    // larger transfers can be asked for, smaller ones would buffer less
    packetsToBatch = std::max<uint32_t>(packetsToBatch, mConfig.extraConfig.rx.packetsInBatch);
    // The iATU has regions for two 4 MiB arenas of these buffers, and Tx takes 1 MiB of the first one: with two lanes the
    // first has to fit next to it. That is 4.9 ms at 2 x 153.6 MS/s.
    constexpr uint32_t rxMaxLaneBytesMIMO = 3 * 1024 * 1024;
    uint32_t maxPacketsToBatch = rxMaxPacketsToBatch;
    if (mConfig.channels.at(TRXDir::Rx).size() > 1)
        maxPacketsToBatch = std::min(maxPacketsToBatch, rxMaxLaneBytesMIMO / (rxBufferCount * packetSize));
    mRx.packetsToBatch = std::clamp<uint32_t>(packetsToBatch, 1, maxPacketsToBatch);
    const uint32_t dmaBatchSize = mRx.packetsToBatch * packetSize;

    // The VSPA writes into the buffers until its pipelines are disabled (above), a lane's buffers are one contiguous
    // DMA buffer, separate for each lane to keep within the 4 MiB limit
    for (uint32_t l = 0; l < 4; ++l)
    {
        rx_buffers[l].clear();
        pcie->FreeDMABuffer(rx_lane_dma_mem[l]);
        rx_lane_dma_mem[l] = DMA_Buffer();
    }
    for (uint32_t l = 0; l < mConfig.channels.at(TRXDir::Rx).size(); ++l)
    {
        if (pcie->AllocDMABuffer(rxBufferCount * dmaBatchSize, rx_lane_dma_mem[l], DMAPool::Cached, DMADirection::FromDevice) !=
            OpStatus::Success)
        {
            rx_lane_dma_mem[l] = DMA_Buffer();
            return ReportError(OpStatus::NoMemory, "Rx: no DMA memory for %u bytes", rxBufferCount * dmaBatchSize);
        }
        rx_buffers[l] = SubdivideBuffer(rx_lane_dma_mem[l], dmaBatchSize, rxBufferCount);
    }

    mRxArgs.packetSize = packetSize;
    mRxArgs.packetsToBatch = mRx.packetsToBatch;
    {
        const char* useThread = std::getenv("LIME_RX_THREAD");
        std::lock_guard<std::mutex> lock(mRxDirect.mutex);
        // the Rx thread does not unpack 12-bit samples
        mRxDirect.enabled = mRxPacked12 || !(useThread && useThread[0] == '1');
        mRxDirect.running.store(false, std::memory_order_relaxed);
    }
    status = RxArm();
    if (status != OpStatus::Success)
        return status;

    const char* linkName = mConfig.linkFormat == DataFormat::I12 ? "I12" : "I16";
    if (mRxPacked12)
        linkName = "I12 packed";
    char msg[256];
    std::snprintf(msg,
        sizeof(msg),
        "%s Rx%i Setup: rxSamplesInPkt:%i rxPacketsInBatch:%i, DMA_ReadSize:%i x %zu, buffered:%.2f ms, link:%s, FS:%f, %s\n",
        "la9310",
        0,
        mRx.samplesInPkt,
        mRx.packetsToBatch,
        mRx.packetsToBatch * packetSize,
        rx_buffers[0].size(),
        mConfig.hintSampleRate > 0 ? 1e3 * (rx_buffers[0].size() - 1) * dmaBatchSize / sampleSize / mConfig.hintSampleRate : 0.0,
        linkName,
        mConfig.hintSampleRate,
        mRxDirect.enabled ? "direct" : "Rx thread");
    if (showStats)
        printf("%s", msg);
    if (mCallback_logMessage)
        mCallback_logMessage(LogLevel::Verbose, msg);

    mRxArgs.bufferSize = 4096;
    mRxArgs.packetSize = packetSize;
    mRxArgs.packetsToBatch = mRx.packetsToBatch;
    mRxArgs.samplesInPacket = mRx.samplesInPkt;

    if (mRxDirect.enabled)
    {
        bool useOutputBlocks = true;
        for (size_t c = 0; c < mConfig.channels.at(TRXDir::Rx).size(); ++c)
            useOutputBlocks &= iqstreamer->rx_dma[c]->HasOutputBlocks();
        if (!useOutputBlocks)
            lime::warning("Rx: VSPA firmware does not report samples timestamps, timestamps will not reflect lost samples");
        return OpStatus::Success; // Receive() reads the DMA buffers itself, no Rx thread or packets FIFO
    }

    mRx.packetsPool = std::make_unique<PacketsFIFO<StreamPacket*>>(1024);
    const uint32_t userSampleSize = mConfig.format == DataFormat::F32 ? sizeof(lime::complex32f_t) : sizeof(lime::complex16_t);
    for (uint32_t i = 0; i < mRx.packetsPool->max_size(); ++i)
        mRx.packetsPool->push(new StreamPacket(1024 * 32, chCount, userSampleSize)); // holds a transfer of rxMaxPacketsToBatch

    // The VSPA reuses the Rx buffers without waiting for this thread: a reader delayed by more than the buffers
    // hold (5 ms) loses samples. REALTIME scheduling is safe only when the worker blocks on the DMA events (usePoll): a
    // spinning realtime thread can exceed its kernel scheduling slot and trigger RT throttling. The policy is set
    // explicitly in both cases so the worker does not inherit REALTIME from the host process. HIGH is realtime priority
    // 82: within common RLIMIT_RTPRIO grants (e.g. 95), unlike HIGHEST (99, which the kernel's own threads use).
    const auto schedulingPolicy = mConfig.extraConfig.usePoll ? ThreadPolicy::REALTIME : ThreadPolicy::DEFAULT;
    mRx.terminate.store(false, std::memory_order_relaxed);
    mRx.terminateWorker.store(false, std::memory_order_relaxed);

    auto RxLoopFunction = std::bind(&LA9310_TRX::RxWorkLoop, this);
    mRx.thread = std::thread(RxLoopFunction);
    if (SetOSThreadPriority(ThreadPriority::HIGH, schedulingPolicy, &mRx.thread) != 0 && schedulingPolicy == ThreadPolicy::REALTIME)
        lime::warning("Rx: no permission for realtime scheduling (RLIMIT_RTPRIO), samples may be lost when the system is busy");
#ifdef __linux__
    char threadName[16]; // limited to 16 chars, including null byte.
    snprintf(threadName, sizeof(threadName), "lime:Rx%i", 0);
    pthread_setname_np(mRx.thread.native_handle(), threadName);
#endif

    // wait for Rx thread to be ready
    {
        std::unique_lock lck{ mRx.mutex };
        while (mRx.stage.load(std::memory_order_relaxed) < Stream::ReadyStage::WorkerReady)
            mRx.cv.wait(lck);
    }

    return OpStatus::Success;
}

void LA9310_TRX::RxWorkLoop()
{
    // signal that thread is ready for work
    {
        std::unique_lock lck{ mRx.mutex };

        // signal that thread is ready for work
        mRx.stage.store(Stream::ReadyStage::WorkerReady, std::memory_order_relaxed);
        mRx.cv.notify_all();
    }

    while (!mRx.terminateWorker.load(std::memory_order_relaxed))
    {
        // thread ready for work, just wait for stream enable
        {
            std::unique_lock lk{ streamMutex };
            while (!mStreamEnabled && !mRx.terminateWorker.load(std::memory_order_relaxed))
                streamActive.wait_for(lk, std::chrono::milliseconds(100));
        }
        if (!mStreamEnabled)
            continue;

        mRx.stage.store(Stream::ReadyStage::Active, std::memory_order_relaxed);
        ReceivePacketsLoop();

        std::unique_lock lck{ mRx.mutex };
        mRx.stage.store(Stream::ReadyStage::WorkerReady, std::memory_order_relaxed);
        mRx.cv.notify_all();
    }
    mRx.stage.store(Stream::ReadyStage::Disabled, std::memory_order_relaxed);
}

/** @brief Function dedicated for receiving data samples from board */
void LA9310_TRX::ReceivePacketsLoop()
{
    // VSPA_iqplayer& vspa = la9310->vspa;

    DataConversion conversion{};
    conversion.srcFormat = mConfig.linkFormat;
    conversion.destFormat = mConfig.format;
    conversion.channelCount = std::max(mConfig.channels.at(lime::TRXDir::Tx).size(), mConfig.channels.at(lime::TRXDir::Rx).size());

    const uint32_t readSize = mRxArgs.packetSize * mRxArgs.packetsToBatch;

    StreamStats& stats = mRx.stats;
    auto& fifo = mRx.fifo;

    DeltaVariable<int32_t> overrun(0);
    DeltaVariable<int32_t> loss(0);

    auto t1{ std::chrono::steady_clock::now() };
    auto t2 = t1;

    int32_t Bps = 0;
    StreamPacket* outputPkt = nullptr;

    assert(mRx.stagingPacket == nullptr); // should be clean start
    assert(fifo->empty());

    uint64_t timestamp = 0;

    uint32_t lastHwIndex = 0;
    DMATransactionCounter counters;

    // auto& dma_buffers = mRxArgs.buffers;
    counters.requests = 0; //dma_buffers.size();
    const int bufferCount = rx_buffers[0].size();
    const int chCount = mConfig.channels.at(TRXDir::Rx).size();
    // The VSPA writes into the Rx buffers in turn and doesn't wait for this reader. When the reader is bufferCount
    // transfers behind, the oldest unread buffer is being overwritten. Unread buffers this far behind are dropped,
    // leaving one transfer's time to copy the next. The output block descriptors last MFIFO_SIZE transfers.
    const int64_t maxBacklog = bufferCount - 1;
    assert(bufferCount <= MFIFO_SIZE);

    // use last pipeline for pacing data, once it has it, previous pipelines are also ready
    auto pacing_dma = iqstreamer->rx_dma[chCount - 1];

    // Firmware reports each completed buffer's samples timestamp and size,
    // if it's not available, timestamps are derived from received samples count.
    bool useOutputBlocks = true;
    for (int c = 0; c < chCount; ++c)
        useOutputBlocks &= iqstreamer->rx_dma[c]->HasOutputBlocks();
    if (!useOutputBlocks)
        lime::warning("Rx: VSPA firmware does not report samples timestamps, timestamps will not reflect lost samples");

    while (mRx.terminate.load(std::memory_order_relaxed) == false)
    {
        auto dma{ pacing_dma->GetCounters() };
        int64_t counterDiff = ReadySlots(dma.transfersCompleted, lastHwIndex, 65536);
        lastHwIndex = dma.transfersCompleted;
        counters.completed += counterDiff;

        const int bytesTransferred = counterDiff * readSize * chCount;
        if (counterDiff > 0)
        {
            Bps += bytesTransferred;
            stats.bytesTransferred += bytesTransferred;
        }

        // print stats
        t2 = std::chrono::steady_clock::now();
        const auto timePeriod{ std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count() };
        if (timePeriod >= statsPeriod_ms)
        {
            t1 = t2;
            Timespec rfnow;
            double dataRateBps = 1000.0 * Bps / timePeriod;
            stats.dataRate_Bps = dataRateBps;
            char msg[512];
            std::snprintf(msg,
                sizeof(msg) - 1,
                "%s Rx%i: %3.3f MB/s | TS:%" PRIu64 " pkt:%" PRIi64 " o:%i(%+i) l:%i(%+i) dma:%" PRIu64 "/%" PRIu64 "(+%" PRIu64
                ") swFIFO:%" PRIuPTR " now:%f (%li) gapfill:%" PRIu64 " hdgap:%" PRIu64,
                "la9310",
                0,
                stats.dataRate_Bps / 1e6,
                stats.timestamp,
                stats.packets,
                overrun.value(),
                overrun.delta(),
                loss.value(),
                loss.delta(),
                counters.requests,
                counters.completed,
                counters.completed - counters.requests,
                fifo->size(),
                rfnow.GetSeconds() + rfnow.GetFracSeconds(),
                rfnow.GetTicks(),
                mRxGapFilled,
                mRxHalfDuplexGaps);
            if (showStats)
                printf("%s\n", msg);
            if (mCallback_logMessage)
            {
                bool showAsWarning = overrun.delta() || loss.delta();
                LogLevel level = showAsWarning ? LogLevel::Warning : LogLevel::Debug;
                mCallback_logMessage(level, msg);
            }
            overrun.checkpoint();
            loss.checkpoint();
            Bps = 0;
        }

        if (counters.completed - counters.requests == 0)
        {
            if (mConfig.extraConfig.usePoll)
                pacing_dma->Wait();
            else
                std::this_thread::yield();
            continue;
        }

        if (static_cast<int64_t>(counters.completed - counters.requests) >= maxBacklog)
        {
            // Reader overrun: continue from the newest completed transfer. The timestamp check below counts the gap
            // as a loss.
            const int64_t dropped = counters.completed - 1 - counters.requests;
            lime::debug("Rx: reader overrun, dropped %" PRIi64 " buffers", dropped);
            counters.requests = counters.completed - 1;
            ++stats.overrun;
            overrun.add(1);
        }

        if (outputPkt == nullptr)
        {
            if (!mRx.packetsPool->pop(&outputPkt, false) || outputPkt == nullptr)
            {
                lime::warning("Rx%i: packets fifo full.", 0);
                continue;
            }
        }
        outputPkt->Reset();

        const uint64_t currentBufferIndex{ counters.requests % bufferCount };

        uint32_t samplesProduced = readSize / sizeof(complex16_t);
        if (useOutputBlocks)
        {
            const dma_tcd_t block = iqstreamer->rx_dma[0]->GetOutputBlock(counters.requests);
            uint32_t blockSize = std::min(block.size, readSize);
            // all lanes are sampled together, but use only samples that are available in all of them
            for (int c = 1; c < chCount; ++c)
                blockSize = std::min(blockSize, iqstreamer->rx_dma[c]->GetOutputBlock(counters.requests).size);
            samplesProduced = blockSize / sizeof(complex16_t);

            uint64_t block_ts = uint64_t(block.timestamp_msb) << 32 | block.timestamp_lsb;
            if ((block.flags & IQSTREAM_HALF_DUPLEX_GAP) && block_ts > timestamp)
                ++mRxHalfDuplexGaps;
            else if (timestamp != block_ts)
            {
                lime::debug("Rx: samples discontinuity, expected TS:%" PRIu64 ", got:%" PRIu64 " (%+" PRIi64 ")",
                    timestamp,
                    block_ts,
                    int64_t(block_ts - timestamp));
                ++stats.loss;
                loss.add(1);
            }
            timestamp = block_ts;
        }

        if (samplesProduced == 0)
        {
            // buffer was completed without any samples, nothing to output
            ++counters.requests;
            continue;
        }

        assert(mConfig.hintSampleRate > 0);
        outputPkt->meta.timestamp = Timespec(0, timestamp, mConfig.hintSampleRate);
        timestamp += samplesProduced;

        for (int c = 0; c < chCount; ++c)
        {
            pcie->DMA_SyncForCPU(rx_buffers[c].at(currentBufferIndex));
            if (conversion.destFormat == DataFormat::F32)
            {
                auto dest = reinterpret_cast<lime::complex32f_t* const*>(outputPkt->samples.back());
                auto src = rx_buffers[c].at(currentBufferIndex).va<lime::complex16_t>();
                for (uint32_t i = 0; i < samplesProduced; ++i)
                    Rescale(dest[c][i], src[i]);
            }
            else if (conversion.destFormat == DataFormat::I12)
            {
                auto dest = reinterpret_cast<lime::complex12_t* const*>(outputPkt->samples.back());
                auto src = rx_buffers[c].at(currentBufferIndex).va<lime::complex16_t>();
                // downscale is done by VSPA, so can do straight memcpy
                std::memcpy(static_cast<void*>(dest[c]), src, samplesProduced * sizeof(complex16_t));
            }
            else
            {
                auto dest = reinterpret_cast<lime::complex16_t* const*>(outputPkt->samples.back());
                auto src = rx_buffers[c].at(currentBufferIndex).va<lime::complex16_t>();
                memcpy(dest[c], src, samplesProduced * sizeof(complex16_t));
            }
            pcie->DMA_SyncForDevice(rx_buffers[c].at(currentBufferIndex));
        }
        outputPkt->samples.SetSize(outputPkt->samples.size() + samplesProduced);

        stats.timestamp = timestamp;
        mRx.lastTimestamp.store(timestamp, std::memory_order_relaxed);
        TxTrace::Get().add('D', stats.timestamp, counterDiff);
        if (fifo->push(outputPkt, false))
        {
            outputPkt = nullptr;
        }
        else
        {
            ++stats.overrun;
            overrun.add(1);
        }
        ++counters.requests;

        // one callback for the entire batch
        // if (reportProblems && mConfig.statusCallback)
        //     mConfig.statusCallback(false, &stats, mConfig.userData);
        // std::this_thread::yield();
    }
}

void LA9310_TRX::RxTeardown()
{
    if (mRx.stage.load(std::memory_order_relaxed) != Stream::ReadyStage::Disabled)
    {
        mRx.terminateWorker.store(true, std::memory_order_relaxed);
        {
            std::unique_lock lck{ streamMutex };
            mRx.terminateWorker.store(true, std::memory_order_relaxed);
            streamActive.notify_all();
        }

        mRx.terminate.store(true, std::memory_order_relaxed);
        try
        {
            if (mRx.thread.joinable())
                mRx.thread.join();
        } catch (...)
        {
            lime::error("Failed to join LA9310_TRX Rx thread"s);
        }
    }
    pcie->EnableEvents(0, 1 << M4_EVENT::VSPA_DDR_WRITE_DONE);

    {
        mRxDirect.running.store(false, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(mRxDirect.mutex);
        mRxDirect.enabled = false;
        RxDirectRelease();
        RxDirectReset();
    }

    if (mRx.stagingPacket)
    {
        delete mRx.stagingPacket;
        mRx.stagingPacket = nullptr;
    }

    if (mRx.packetsPool)
    {
        while (mRx.packetsPool->pop(&mRx.stagingPacket, false))
            delete mRx.stagingPacket;
        mRx.stagingPacket = nullptr;
    }

    delete mRx.fifo.release();
    delete mRx.packetsPool.release();
}

template<class T>
uint32_t LA9310_TRX::StreamRxTemplate(T* const* dest, uint32_t count, StreamRxMeta* meta, chrono::microseconds timeout)
{
    bool timestampSet = false;
    uint64_t expectedTicks = 0;
    uint32_t samplesProduced = 0;
    const bool useChannelB = mConfig.channels.at(TRXDir::Rx).size() > 1;

    bool firstIteration = true;

    assert(dest);
    assert(dest[0]);
    if (useChannelB)
        assert(dest[1]);

    auto start = chrono::high_resolution_clock::now();
    while (samplesProduced < count)
    {
        if (!mRx.stagingPacket && !mRx.fifo->pop(&mRx.stagingPacket, firstIteration, timeout))
        {
            lime::error("No samples or timeout"s);
            return samplesProduced;
        }

        if (mRxGapFill)
        {
            // Keep the returned stream contiguous: callers such as the OAI UE read fixed blocks, treat the sample
            // count as time and assert on a short read. A gap reported by the firmware timestamps (Rx overrun,
            // late reader) is filled with zeros, samples that overlap already returned ones are dropped.
            if (mRxNextTs < 0)
                mRxNextTs = mRx.stagingPacket->meta.timestamp.GetTicks();
            if (!timestampSet && meta)
            {
                meta->timestamp = Timespec(0, mRxNextTs, mConfig.hintSampleRate);
                meta->hasTimestamp = true;
                timestampSet = true;
            }
            const int64_t pktTs = mRx.stagingPacket->meta.timestamp.GetTicks();
            if (pktTs > mRxNextTs)
            {
                const uint32_t fill = std::min<int64_t>(pktTs - mRxNextTs, count - samplesProduced);
                std::fill_n(&dest[0][samplesProduced], fill, T(0, 0));
                if (useChannelB)
                    std::fill_n(&dest[1][samplesProduced], fill, T(0, 0));
                samplesProduced += fill;
                mRxNextTs += fill;
                mRxGapFilled += fill;
                continue;
            }
            if (pktTs < mRxNextTs)
            {
                const uint32_t skip = std::min<int64_t>(mRxNextTs - pktTs, mRx.stagingPacket->samples.size());
                mRx.stagingPacket->samples.pop(skip);
                mRx.stagingPacket->meta.timestamp.AddTicks(skip);
                if (mRx.stagingPacket->samples.empty())
                {
                    mRx.packetsPool->push(mRx.stagingPacket);
                    mRx.stagingPacket = nullptr;
                }
                continue;
            }
        }
        else
        {
            // Output only contiguous samples, if there is a gap, the following samples will be returned by next call
            // with their own timestamp.
            if (samplesProduced > 0 && mRx.stagingPacket->meta.timestamp.GetTicks() != expectedTicks)
                return samplesProduced;

            if (!timestampSet && meta)
            {
                meta->timestamp = mRx.stagingPacket->meta.timestamp;
                meta->hasTimestamp = true;
                timestampSet = true;
            }
        }

        uint32_t expectedCount = count - samplesProduced;
        const uint32_t samplesToCopy = std::min(expectedCount, mRx.stagingPacket->samples.size());

        T* const* src = reinterpret_cast<T* const*>(mRx.stagingPacket->samples.front());

        std::memcpy(&dest[0][samplesProduced], src[0], samplesToCopy * sizeof(T));

        if (useChannelB)
        {
            assert(dest[1]);
            std::memcpy(&dest[1][samplesProduced], src[1], samplesToCopy * sizeof(T));
        }

        mRx.stagingPacket->samples.pop(samplesToCopy);
        mRx.stagingPacket->meta.timestamp.AddTicks(samplesToCopy);
        expectedTicks = mRx.stagingPacket->meta.timestamp.GetTicks();

        samplesProduced += samplesToCopy;
        if (mRxNextTs >= 0)
            mRxNextTs += samplesToCopy;

        if (mRx.stagingPacket->samples.empty())
        {
            mRx.packetsPool->push(mRx.stagingPacket);
            mRx.stagingPacket = nullptr;
        }

        auto duration = chrono::duration_cast<chrono::microseconds>(chrono::high_resolution_clock::now() - start);
        if (duration > timeout)
            break;
    }

    if (meta)
        TxTrace::Get().add('R', meta->timestamp.GetTicks(), mRx.stats.timestamp, samplesProduced);
    return samplesProduced;
}

/// @brief Forgets the Rx read position and the loaded transfer. Called with mRxDirect.mutex held, while the stream is
/// stopped.
void LA9310_TRX::RxDirectReset()
{
    RxDirect& d = mRxDirect;
    d.started = false;
    d.completed = 0;
    d.read = 0;
    d.lastHwIndex = 0;
    d.loaded = false;
    d.blockSamples = 0;
    d.blockOffset = 0;
    d.blockTimestamp = 0;
    d.expectedTimestamp = -1;
    d.bytesInPeriod = 0;
    d.overrunAtPeriodStart = mRx.stats.overrun;
    d.lossAtPeriodStart = mRx.stats.loss;
    d.periodStart = std::chrono::steady_clock::now();
}

/// @brief Collects the Rx transfers the VSPA has completed, logs the periodic statistics.
/// Called with mRxDirect.mutex held.
void LA9310_TRX::RxDirectPoll()
{
    RxDirect& d = mRxDirect;
    StreamStats& stats = mRx.stats;
    const size_t chCount = mConfig.channels.at(TRXDir::Rx).size();
    if (chCount == 0 || rx_buffers[0].empty())
        return;

    // the last lane completes its transfers last, once it has one the previous lanes have it too
    const uint32_t done = iqstreamer->rx_dma[chCount - 1]->GetCounters().transfersCompleted;
    const uint32_t diff = done - d.lastHwIndex; // 32 bit counter
    d.lastHwIndex = done;
    d.completed += diff;
    const int64_t bytes = int64_t(diff) * mRxArgs.packetSize * mRxArgs.packetsToBatch * chCount;
    stats.bytesTransferred += bytes;
    d.bytesInPeriod += bytes;

    if (!d.running.load(std::memory_order_relaxed))
        return;

    const auto now = std::chrono::steady_clock::now();
    const auto timePeriod = std::chrono::duration_cast<std::chrono::milliseconds>(now - d.periodStart).count();
    if (timePeriod < statsPeriod_ms)
        return;

    stats.dataRate_Bps = 1000.0 * d.bytesInPeriod / timePeriod;
    if (showStats || mCallback_logMessage)
    {
        const int32_t overrunDelta = stats.overrun - d.overrunAtPeriodStart;
        const int32_t lossDelta = stats.loss - d.lossAtPeriodStart;
        char msg[512];
        std::snprintf(msg,
            sizeof(msg) - 1,
            "la9310 Rx: %3.3f MB/s | TS:%" PRIu64 " pkt:%" PRIi64 " o:%" PRIu32 "(%+i) l:%" PRIu32 "(%+i) dma:%" PRIu64 "/%" PRIu64
            "(+%" PRIu64 ") gapfill:%" PRIu64 " hdgap:%" PRIu64,
            stats.dataRate_Bps / 1e6,
            stats.timestamp,
            stats.packets,
            stats.overrun,
            overrunDelta,
            stats.loss,
            lossDelta,
            d.read,
            d.completed,
            d.completed - d.read,
            mRxGapFilled,
            mRxHalfDuplexGaps);
        if (showStats)
            lime::info("%s", msg);
        if (mCallback_logMessage)
        {
            const bool showAsWarning = overrunDelta || lossDelta;
            mCallback_logMessage(showAsWarning ? LogLevel::Warning : LogLevel::Debug, msg);
        }
    }
    d.periodStart = now;
    d.bytesInPeriod = 0;
    d.overrunAtPeriodStart = stats.overrun;
    d.lossAtPeriodStart = stats.loss;
}

/// @brief Loads the next completed transfer with samples, waiting for one at most until the deadline.
/// Called with mRxDirect.mutex held, when no transfer is loaded.
/// @return false if no transfer completed until the deadline, or the stream stopped.
bool LA9310_TRX::RxDirectLoad(std::chrono::steady_clock::time_point deadline)
{
    RxDirect& d = mRxDirect;
    StreamStats& stats = mRx.stats;
    assert(!d.loaded);
    const size_t chCount = mConfig.channels.at(TRXDir::Rx).size();
    const uint64_t bufferCount = rx_buffers[0].size();
    // The VSPA writes into the Rx buffers in turn and doesn't wait for this reader. When the reader is bufferCount
    // transfers behind, the oldest unread buffer is being overwritten. Unread buffers this far behind are dropped,
    // leaving one transfer's time to copy the next. The output block descriptors last MFIFO_SIZE transfers.
    const uint64_t maxBacklog = bufferCount - 1;
    assert(bufferCount <= MFIFO_SIZE);
    const uint32_t xferSize = mRxArgs.packetSize * mRxArgs.packetsToBatch;
    const std::shared_ptr<IQStreamer_DMA>& pacing_dma = iqstreamer->rx_dma[chCount - 1];

    bool useOutputBlocks = true;
    for (size_t c = 0; c < chCount; ++c)
        useOutputBlocks &= iqstreamer->rx_dma[c]->HasOutputBlocks();

    RxDirectPoll();
    for (;;)
    {
        while (d.completed == d.read)
        {
            if (!d.running.load(std::memory_order_relaxed))
                return false;
            const auto now = chrono::steady_clock::now();
            if (now >= deadline)
                return false;
            if (mConfig.extraConfig.usePoll)
            {
                // short steps, so that Stop() does not wait long for the lock
                const auto step =
                    std::min<chrono::milliseconds>(chrono::milliseconds(10), chrono::ceil<chrono::milliseconds>(deadline - now));
                pacing_dma->Wait(step);
            }
            else
                std::this_thread::yield();
            RxDirectPoll();
        }

        const uint64_t backlog = d.completed - d.read;
        if (backlog >= maxBacklog)
        {
            // Drop the oldest transfers, the newest half of the ring is kept: it is still valid, and the other half is
            // the headroom to catch up in. The timestamp check below counts the gap as a loss.
            const uint64_t keep = bufferCount / 2;
            if (d.started)
            {
                lime::debug("Rx: reader overrun, dropped %" PRIu64 " buffers", backlog - keep);
                ++stats.overrun;
            }
            else
                lime::debug("Rx: first read %" PRIu64 " transfers after the stream start, dropped the oldest %" PRIu64,
                    backlog,
                    backlog - keep);
            d.read = d.completed - keep;
        }
        d.started = true;

        uint32_t size = xferSize;
        int64_t timestamp = d.expectedTimestamp < 0 ? 0 : d.expectedTimestamp;
        if (useOutputBlocks)
        {
            // the slots of completed transfers are stable for MFIFO_SIZE transfers, the backlog is less than that
            const dma_tcd_t block = iqstreamer->rx_dma[0]->GetOutputBlock(d.read);
            size = std::min(block.size, xferSize);
            // all lanes are sampled together, but use only samples that are available in all of them
            for (size_t c = 1; c < chCount; ++c)
                size = std::min(size, iqstreamer->rx_dma[c]->GetOutputBlock(d.read).size);
            timestamp = int64_t(uint64_t(block.timestamp_msb) << 32 | block.timestamp_lsb);
            if (d.expectedTimestamp >= 0 && (block.flags & IQSTREAM_HALF_DUPLEX_GAP) && timestamp > d.expectedTimestamp)
                ++mRxHalfDuplexGaps;
            else if (d.expectedTimestamp >= 0 && timestamp != d.expectedTimestamp)
            {
                lime::debug("Rx: samples discontinuity, expected TS:%" PRIi64 ", got:%" PRIi64 " (%+" PRIi64 ")",
                    d.expectedTimestamp,
                    timestamp,
                    timestamp - d.expectedTimestamp);
                ++stats.loss;
            }
        }

        const uint32_t samples = mRxPacked12 ? size / RxPacked12BlockBytes * RxPacked12BlockSamples : size / sizeof(complex16_t);
        d.expectedTimestamp = timestamp + samples;
        if (samples == 0)
        {
            // transfer completed without any samples
            ++d.read;
            if (d.completed == d.read)
                RxDirectPoll();
            continue;
        }

        const uint64_t index = d.read % bufferCount;
        for (size_t c = 0; c < chCount; ++c)
            pcie->DMA_SyncForCPU(rx_buffers[c][index]);
        d.loaded = true;
        d.blockSamples = samples;
        d.blockOffset = 0;
        d.blockTimestamp = timestamp;

        ++stats.packets;
        stats.timestamp = d.expectedTimestamp;
        mRx.lastTimestamp.store(d.expectedTimestamp, std::memory_order_relaxed);
        TxTrace::Get().add('D', stats.timestamp, backlog);
        return true;
    }
}

/// @brief Hands the loaded transfer's buffers back to the device and moves on to the next transfer.
/// Called with mRxDirect.mutex held.
void LA9310_TRX::RxDirectRelease()
{
    RxDirect& d = mRxDirect;
    if (!d.loaded)
        return;
    const uint64_t index = d.read % rx_buffers[0].size();
    for (size_t c = 0; c < mConfig.channels.at(TRXDir::Rx).size(); ++c)
        pcie->DMA_SyncForDevice(rx_buffers[c][index]);
    d.loaded = false;
    ++d.read;
}

/// @brief Unpacks 12-bit packed Rx samples (fw_config_t::rx_packed12) to 16-bit full scale, the 4 LSBs are 0.
/// A block holds RxPacked12BlockSamples samples as 18 lines of 64 16-bit words (comp16_12b): words 0..1151 are the
/// first 576 samples' I and Q, top 12 bits, the low 4 bits of lines 3t, 3t + 1 and 3t + 2 are bits 4-7, 8-11 and 12-15
/// of word j of the block's line 18 + t (t 0..5), which are the I and Q of the last 192 samples.
/// @param blocks the DMA buffer, starting at a block
/// @param first sample index from the start of blocks
static void UnpackRx12(complex16_t* dest, const uint16_t* blocks, uint32_t first, uint32_t count)
{
    constexpr uint32_t lineWords = 64;
    constexpr uint32_t headSamples = 18 * lineWords / 2;
    while (count > 0)
    {
        const uint16_t* block = &blocks[first / RxPacked12BlockSamples * (RxPacked12BlockBytes / 2)];
        uint32_t k = first % RxPacked12BlockSamples;
        const uint32_t end = std::min(RxPacked12BlockSamples, k + count);
        const uint32_t n = end - k;
        for (; k < std::min(end, headSamples); ++k, ++dest)
        {
            dest->real(static_cast<int16_t>(block[2 * k] & 0xFFF0));
            dest->imag(static_cast<int16_t>(block[2 * k + 1] & 0xFFF0));
        }
        for (; k < end; ++k, ++dest)
        {
            // I and Q are words j and j + 1 of tail line t, both in lines 3t..3t + 2
            const uint32_t word = 2 * k - 2 * headSamples;
            const uint16_t* p = &block[3 * (word / lineWords) * lineWords + word % lineWords];
            const auto nibbles = [](const uint16_t* w) {
                return static_cast<int16_t>((w[0] & 0xF) << 4 | (w[lineWords] & 0xF) << 8 | (w[2 * lineWords] & 0xF) << 12);
            };
            dest->real(nibbles(p));
            dest->imag(nibbles(p + 1));
        }
        first += n;
        count -= n;
    }
}

template<class T> static void ConvertRxSamples(T* dest, const complex16_t* src, uint32_t count, bool linkI12)
{
    if constexpr (std::is_same_v<T, complex32f_t>)
    {
        // the VSPA has already scaled 12 bit samples down
        if (linkI12)
        {
            const complex12_t* src12 = static_cast<const complex12_t*>(src);
            for (uint32_t i = 0; i < count; ++i)
                Rescale(dest[i], src12[i]);
        }
        else
        {
            for (uint32_t i = 0; i < count; ++i)
                Rescale(dest[i], src[i]);
        }
    }
    else
    {
        static_assert(sizeof(T) == sizeof(complex16_t));
        std::memcpy(static_cast<void*>(dest), src, count * sizeof(complex16_t));
    }
}

/// @brief Receive() without the Rx thread: converts the samples on the caller's thread straight from the DMA buffers.
/// Blocks until count samples are returned, at most for timeout. Gaps are filled or end the read like in
/// StreamRxTemplate().
template<class T>
uint32_t LA9310_TRX::RxDirectTemplate(T* const* dest, uint32_t count, StreamRxMeta* meta, chrono::microseconds timeout)
{
    RxDirect& d = mRxDirect;
    const auto deadline = chrono::steady_clock::now() + timeout;
    if (!dest || !dest[0])
        return 0;

    // Wait for the stream start without the lock, Start() takes it
    while (!d.running.load(std::memory_order_acquire))
    {
        if (!d.enabled || chrono::steady_clock::now() >= deadline)
            return 0;
        std::this_thread::sleep_for(chrono::milliseconds(1));
    }

    std::lock_guard<std::mutex> lock(d.mutex);
    const size_t chCount = mConfig.channels.at(TRXDir::Rx).size();
    if (!d.enabled || chCount == 0 || rx_buffers[0].empty())
        return 0;
    for (size_t c = 1; c < chCount; ++c)
        assert(dest[c]);

    const uint64_t bufferCount = rx_buffers[0].size();
    const bool linkI12 = mConfig.format == DataFormat::I12;
    bool timestampSet = false;
    int64_t expectedTicks = 0;
    uint32_t produced = 0;

    while (produced < count)
    {
        if (!d.loaded && !RxDirectLoad(deadline))
            break;

        const int64_t pos = d.blockTimestamp + d.blockOffset;
        const uint32_t available = d.blockSamples - d.blockOffset;
        if (mRxGapFill)
        {
            // Keep the returned stream contiguous (see StreamRxTemplate()): a gap is filled with zeros, samples that
            // overlap already returned ones are dropped.
            if (mRxNextTs < 0)
                mRxNextTs = pos;
            if (!timestampSet && meta)
            {
                meta->timestamp = Timespec(0, mRxNextTs, mConfig.hintSampleRate);
                meta->hasTimestamp = true;
                timestampSet = true;
            }
            if (pos > mRxNextTs)
            {
                const uint32_t fill = std::min<int64_t>(pos - mRxNextTs, count - produced);
                for (size_t c = 0; c < chCount; ++c)
                    std::fill_n(&dest[c][produced], fill, T(0, 0));
                produced += fill;
                mRxNextTs += fill;
                mRxGapFilled += fill;
                continue;
            }
            if (pos < mRxNextTs)
            {
                d.blockOffset += std::min<int64_t>(mRxNextTs - pos, available);
                if (d.blockOffset == d.blockSamples)
                    RxDirectRelease();
                continue;
            }
        }
        else
        {
            // Output only contiguous samples, the samples after a gap are returned by the next call with their own
            // timestamp.
            if (produced > 0 && pos != expectedTicks)
                break;
            if (!timestampSet && meta)
            {
                meta->timestamp = Timespec(0, pos, mConfig.hintSampleRate);
                meta->hasTimestamp = true;
                timestampSet = true;
            }
        }

        const uint32_t toCopy = std::min(count - produced, available);
        const uint64_t index = d.read % bufferCount;
        for (size_t c = 0; c < chCount; ++c)
        {
            if (mRxPacked12)
            {
                // unpacked in steps through a stack buffer, then converted to the user format like 16-bit samples
                complex16_t unpacked[RxPacked12BlockSamples];
                for (uint32_t done = 0; done < toCopy;)
                {
                    const uint32_t n = std::min<uint32_t>(toCopy - done, RxPacked12BlockSamples);
                    UnpackRx12(unpacked, rx_buffers[c][index].va<uint16_t>(), d.blockOffset + done, n);
                    if (linkI12)
                        for (uint32_t i = 0; i < n; ++i)
                            unpacked[i] = complex16_t(
                                static_cast<int16_t>(unpacked[i].real() >> 4), static_cast<int16_t>(unpacked[i].imag() >> 4));
                    ConvertRxSamples(&dest[c][produced + done], unpacked, n, linkI12);
                    done += n;
                }
            }
            else
                ConvertRxSamples(&dest[c][produced], &rx_buffers[c][index].va<complex16_t>()[d.blockOffset], toCopy, linkI12);
        }

        // The VSPA does not wait for the reader: if it has started to overwrite the buffer, what was copied is
        // invalid. It starts once it has completed bufferCount transfers since this one.
        std::atomic_thread_fence(std::memory_order_acquire);
        RxDirectPoll();
        if (d.completed - d.read >= bufferCount)
        {
            // the next RxDirectLoad() finds the reader too far behind, and counts the overrun
            lime::debug("Rx: reader overrun, buffer overwritten while reading it");
            RxDirectRelease();
            continue;
        }

        produced += toCopy;
        d.blockOffset += toCopy;
        expectedTicks = pos + toCopy;
        if (mRxNextTs >= 0)
            mRxNextTs += toCopy;
        if (d.blockOffset == d.blockSamples)
            RxDirectRelease();
    }

    if (meta)
        TxTrace::Get().add('R', meta->timestamp.GetTicks(), mRx.stats.timestamp, produced);
    return produced;
}

/// @brief Primes the VSPA Tx pipeline, resetting its TCD FIFO and DMA counters.
/// Called on Setup(), and by StageStart() after Stop(), because Stop() aborts the pipeline.
OpStatus LA9310_TRX::TxArm()
{
    mTx.lastTimestamp.store(0, std::memory_order_relaxed);
    if (mConfig.channels.at(TRXDir::Tx).empty())
        return OpStatus::Success;
    const OpStatus status = iqstreamer->PipelineEnable(0x0, 0x1, true);
    if (mTxDirect.enabled)
    {
        // Priming resets the VSPA's done counter. Nothing is in flight (the stream is stopped), batches written since
        // Stop() stay pending until Start().
        std::lock_guard<std::mutex> lock(mTxDirect.mutex);
        mTxDirect.lastHwIndex = 0;
        mTxDirect.completed = mTxDirect.submitted;
    }
    return status;
}

OpStatus LA9310_TRX::TxSetup()
{
    OpStatus status;
    status = iqstreamer->PipelineEnable(0x0, 0x1, false);
    // IQStreamer_DMA::Wait() of the Tx lane
    pcie->EnableEvents(1 << M4_EVENT::VSPA_DDR_READ_DONE, 1 << M4_EVENT::VSPA_DDR_READ_DONE);
    auto txdma = iqstreamer->tx_dma;
    assert(txdma);
    txdma->Enable(false);

    status = iqstreamer->SetPipelineSampleFormat(TRXDir::Tx, 0, mConfig.format);
    if (status != OpStatus::Success)
    {
        if (status == OpStatus::NotSupported)
        {
            // hardware does not natively provide requested format, CPU will do the conversion.
        }
        else
            return status;
    }

    // single Tx pipe, streams the first configured channel
    const auto& txChannels = mConfig.channels.at(TRXDir::Tx);
    if (!txChannels.empty())
    {
        status = iqstreamer->SetPipelineChannel(TRXDir::Tx, 0, ApiToVSPATxChannel(txChannels.front()));
        if (status != OpStatus::Success)
            return status;
    }

    const int chipId = 0;
    mTx.fifo = std::make_unique<PacketsFIFO<StreamPacket*>>(512);
    mTx.terminate.store(false, std::memory_order_relaxed);

    mTx.lastTimestamp.store(0, std::memory_order_relaxed);
    const int chCount = 1;

    uint32_t packetSize = 2048;
    mTx.samplesInPkt = packetSize / 4;

    // A TCD covers at most one DMA buffer. By default a buffer holds 8 packets; if the user asks for
    // more packets per batch (extraConfig.tx.packetsInBatch), size the buffers to fit them, keeping
    // at least 8 buffers in the Tx region (staging: up to 32 buffers).
    size_t packetsPerBuffer = 8;
    if (mConfig.extraConfig.tx.packetsInBatch > packetsPerBuffer)
    {
        const size_t maxPacketsPerBuffer = txiqflood_mem.size() / (8 * packetSize);
        packetsPerBuffer = std::max<size_t>(8, std::min<size_t>(mConfig.extraConfig.tx.packetsInBatch, maxPacketsPerBuffer));
    }
    // one more packet than the batches use, for TxAppendBurstEnd()
    mTxArgs.buffers = SubdivideBuffer(txiqflood_mem, (packetsPerBuffer + 1) * packetSize, 32);
    assert(mTxArgs.buffers.size());
    const auto dmaBufferSize = packetsPerBuffer * packetSize;

    mTxBurstEndZeros = 0;
    if (!iqstreamer->IsTxIdleZero())
    {
        const auto oversampler = iqstreamer->GetOversampler(TRXDir::Tx, 0);
        const uint32_t oversample = std::max<uint32_t>(1, oversampler ? oversampler->GetOversample() : 1);
        constexpr uint32_t dacFifoSamples = 128;
        mTxBurstEndZeros = (dacFifoSamples + oversample - 1) / oversample;
    }

    {
        const char* useThread = std::getenv("LIME_TX_THREAD");
        std::lock_guard<std::mutex> lock(mTxDirect.mutex);
        mTxDirect.enabled = !(useThread && useThread[0] == '1');
        mTxDirect.running.store(false, std::memory_order_relaxed);
        mTxDirect.batches.assign(mTxArgs.buffers.size(), TxDirect::Batch{});
        TxDirectReset();
    }

    // if (mConfig.extraConfig.tx.samplesInPacket != 0)
    // {
    //     mTx.samplesInPkt = mConfig.extraConfig.tx.samplesInPacket;
    //     lime::debug("Tx samples override %i", mTx.samplesInPkt);
    // }

    status = TxArm();
    if (status != OpStatus::Success)
        return status;

    mTx.packetsToBatch = dmaBufferSize / packetSize; // Tx packets can be flushed early without filling whole batch
    // aim batch size to desired data output period, ~100us should be good enough
    if (mConfig.hintSampleRate > 0)
        mTx.packetsToBatch = std::floor((0.0001 * mConfig.hintSampleRate) / mTx.samplesInPkt);

    if (mConfig.extraConfig.tx.packetsInBatch != 0)
        mTx.packetsToBatch = mConfig.extraConfig.tx.packetsInBatch;

    mTx.packetsToBatch = std::clamp<uint8_t>(mTx.packetsToBatch, 1, dmaBufferSize / packetSize);

    mTxArgs.bufferSize = dmaBufferSize;
    mTxArgs.packetSize = packetSize;
    mTxArgs.packetsToBatch = mTx.packetsToBatch;
    mTxArgs.samplesInPacket = mTx.samplesInPkt;

    {
        float bufferTimeDuration;
        if (mConfig.hintSampleRate)
            bufferTimeDuration = mTx.samplesInPkt * mTx.packetsToBatch / mConfig.hintSampleRate;
        else
            bufferTimeDuration = 0;
        char msg[256];
        std::snprintf(msg,
            sizeof(msg),
            "Tx%i Setup: samplesInTxPkt:%i maxTxPktInBatch:%i, batchSizeInTime:%gus, %s",
            chipId,
            mTx.samplesInPkt,
            mTx.packetsToBatch,
            bufferTimeDuration * 1e6,
            mTxDirect.enabled ? "direct" : "Tx thread");
        if (showStats)
            printf("%s\n", msg);
        if (mCallback_logMessage)
            mCallback_logMessage(LogLevel::Verbose, msg);
    }

    if (mTxDirect.enabled)
        return OpStatus::Success; // Transmit() writes the DMA buffers itself, no Tx thread or packets FIFO

    mTx.packetsPool = std::make_unique<PacketsFIFO<StreamPacket*>>(1024);
    const uint32_t userSampleSize = mConfig.format == DataFormat::F32 ? sizeof(lime::complex32f_t) : sizeof(lime::complex16_t);
    for (uint32_t i = 0; i < mTx.packetsPool->max_size(); ++i)
        mTx.packetsPool->push(new StreamPacket(mTx.packetsToBatch * mTx.samplesInPkt, chCount, userSampleSize));

    mTx.terminate.store(false, std::memory_order_relaxed);
    mTx.terminateWorker.store(false, std::memory_order_relaxed);
    auto TxLoopFunction = std::bind(&LA9310_TRX::TxWorkLoop, this);

    // const auto schedulingPolicy = ThreadPolicy::REALTIME;
    mTx.thread = std::thread(TxLoopFunction);
    // SetOSThreadPriority(ThreadPriority::HIGHEST, schedulingPolicy, &mTx.thread);
#ifdef __linux__
    char threadName[16]; // limited to 16 chars, including null byte.
    snprintf(threadName, sizeof(threadName), "lime:Tx%i", chipId);
    pthread_setname_np(mTx.thread.native_handle(), threadName);
#endif

    // Initialize DMA
    // mTxArgs.dma->Enable(true);
    // wait for Tx thread to be ready
    {
        std::unique_lock lck{ mTx.mutex };
        while (mTx.stage.load(std::memory_order_relaxed) < Stream::ReadyStage::WorkerReady)
            mTx.cv.wait(lck);
    }
    return OpStatus::Success;
}

void LA9310_TRX::TxWorkLoop()
{
    // signal that thread is ready for work
    {
        std::unique_lock lck{ mTx.mutex };
        mTx.stage.store(Stream::ReadyStage::WorkerReady, std::memory_order_relaxed);
        mTx.cv.notify_all();
    }

    while (!mTx.terminateWorker.load(std::memory_order_relaxed))
    {
        // thread ready for work, just wait for stream enable
        {
            std::unique_lock lk{ streamMutex };
            while (!mStreamEnabled && !mTx.terminateWorker.load(std::memory_order_relaxed))
                streamActive.wait_for(lk, std::chrono::milliseconds(100));
        }
        if (!mStreamEnabled)
            continue;

        mTx.stage.store(Stream::ReadyStage::Active, std::memory_order_relaxed);
        TransmitPacketsLoop();
        {
            std::unique_lock lk{ mTx.mutex };
            mTx.stage.store(Stream::ReadyStage::WorkerReady, std::memory_order_relaxed);
            mTx.cv.notify_all();
        }
    }
    mTx.stage.store(Stream::ReadyStage::Disabled, std::memory_order_relaxed);
}

void LA9310_TRX::TransmitPacketsLoop()
{
    StreamStats& stats = mTx.stats;

    auto& fifo = mTx.fifo;
    int64_t totalBytesSent = 0; //for data rate calculation

    StreamPacket* srcPkt = nullptr;

    auto t1{ std::chrono::steady_clock::now() };
    auto t2 = t1;

    DeltaVariable<int32_t> underrun(0);
    DeltaVariable<int32_t> loss(0);

    bool outputReady = false;
    uint32_t dmaFilled = 0;
    uint32_t samplesFilled = 0;
    int64_t batchTimestamp = 0;
    uint32_t packetsCounter = 0;

    struct PendingWrite {
        uint32_t id;
        uint8_t* data;
        uint32_t size;
    };
    std::queue<PendingWrite> pendingWrites;

    std::shared_ptr<IQStreamer_DMA> tx_dma = iqstreamer->tx_dma;

    auto dmaBuffers = mTxArgs.buffers;

    uint32_t stagingBufferIndex = 0;
    pcie->DMA_SyncForCPU(dmaBuffers.at(stagingBufferIndex));

    uint64_t lastHwIndex = 0;
    DMATransactionCounter counters;
    int64_t txtimestamp = -1;
    bool endOfBurst = false;
    bool startOfBurst = true;
    bool hasTimestamp = false;

    const uint32_t samplesInBatch = mTxArgs.samplesInPacket * mTxArgs.packetsToBatch;

    proxy_data_t last_proxy;
    memset(&last_proxy, 0, sizeof(proxy_data_t));

    TxTrace& trace = TxTrace::Get();
    std::thread monitor;
    std::atomic<bool> monitorStop{ false };
    if (trace.on())
    {
        trace.add('I', tx_dma->GetCounters().transfersCompleted, mRx.stats.timestamp);
        // poll the firmware counters every LIME_TX_TRACE_POLL_US (default 50 us): times TCD completions and DAC underruns
        // (staging: underruns/drops come from the VSPA proxy data block in host memory, no extra AXI traffic)
        const char* pollEnv = std::getenv("LIME_TX_TRACE_POLL_US");
        const int pollUs = pollEnv ? std::max(10, std::atoi(pollEnv)) : 50;
        monitor = std::thread([this, tx_dma, &trace, &monitorStop, pollUs] {
            uint32_t done = 0, udr = 0, drop = 0;
            bool first = true;
            while (!monitorStop.load(std::memory_order_relaxed))
            {
                const uint32_t d = tx_dma->GetCounters().transfersCompleted;
                volatile proxy_data_t* proxy = proxy_mem.va<volatile proxy_data_t>();
                const uint32_t u = proxy->tx_udr;
                const uint32_t l = proxy->tx_drop;
                if (first || d != done || u != udr || l != drop)
                {
                    trace.add('M', d, mRx.stats.timestamp, u, l & 0xFFF);
                    done = d;
                    udr = u;
                    drop = l;
                    first = false;
                }
                std::this_thread::sleep_for(std::chrono::microseconds(pollUs));
            }
        });
#ifdef __linux__
        pthread_setname_np(monitor.native_handle(), "lime:Mon");
#endif
    }

    while (mTx.terminate.load(std::memory_order_relaxed) == false)
    {
        auto dma{ tx_dma->GetCounters() };
        int64_t counterDiff = ReadySlots(dma.transfersCompleted, lastHwIndex, 65536);
        lastHwIndex = dma.transfersCompleted;
        counters.completed += counterDiff;

        // process pending transactions
        while (!pendingWrites.empty() && counterDiff > 0)
        {
            PendingWrite& dataBlock = pendingWrites.front();
            totalBytesSent += dataBlock.size;
            stats.bytesTransferred += dataBlock.size;
            pendingWrites.pop();
            --counterDiff;
        }

        {
            volatile proxy_data_t* proxy = proxy_mem.va<volatile proxy_data_t>();
            // 16 bit counters, the deltas wrap around with them
            uint16_t diff;
            if ((diff = uint16_t(proxy->tx_udr - last_proxy.tx_udr)))
            {
                underrun.add(diff);
                stats.underrun += diff; // also report it through StreamStatus()
                last_proxy.tx_udr += diff;
                trace.add('U', diff, mRx.stats.timestamp, counterDiff, 0);
            }
            if ((diff = uint16_t(proxy->tx_drop - last_proxy.tx_drop)))
            {
                // counted in stats.loss: the periodic loss.set(stats.loss) below would otherwise overwrite the value
                // accumulated here, and StreamStatus() would never show what the firmware dropped
                stats.loss += diff;
                last_proxy.tx_drop += diff;
            }
        }

        t2 = std::chrono::steady_clock::now();
        const auto timePeriod{ std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count() };
        if (timePeriod >= statsPeriod_ms || mTx.terminate.load(std::memory_order_relaxed))
        {
            t1 = t2;
            double dataRate = 1000.0 * totalBytesSent / timePeriod;
            mTx.stats.dataRate_Bps = dataRate;
            loss.set(stats.loss);
            if (showStats || mCallback_logMessage)
            {
                char msg[512];
                std::snprintf(msg,
                    sizeof(msg) - 1,
                    "la9310 Tx: %3.3f MB/s | TS:%li pkt:%" PRIi64 " u:%i(%+i) l:%i(%+i) dma:%" PRIu64 "/%" PRIu64 "(+%" PRIu64
                    ") f:%" PRIuPTR,
                    dataRate / 1000000.0,
                    batchTimestamp,
                    stats.packets,
                    underrun.value(),
                    underrun.delta(),
                    loss.value(),
                    loss.delta(),
                    lastHwIndex,
                    counters.completed,
                    lastHwIndex - counters.completed,
                    fifo->size());
                if (showStats)
                    lime::info("%s", msg);
                if (mCallback_logMessage)
                {
                    bool showAsWarning = underrun.delta() || loss.delta();
                    LogLevel level = showAsWarning ? LogLevel::Warning : LogLevel::Debug;
                    mCallback_logMessage(level, msg);
                }
            }
            loss.checkpoint();
            underrun.checkpoint();
            totalBytesSent = 0;
        }

        if (pendingWrites.size() >= dmaBuffers.size() - 2)
        {
            // std::this_thread::yield();
            tx_dma->Wait();
            continue;
        }

        bool reportProblems = false;
        // collect and transform samples data to output buffer
        while (!outputReady && !mTx.terminate.load(std::memory_order_relaxed))
        {
            if (!srcPkt)
            {
                if (!fifo->pop(&srcPkt, chrono::microseconds(100000), mTx.terminate))
                {
                    std::this_thread::yield();
                    break;
                }
            }

            if (srcPkt->meta.useTimestamp)
            {
                // The TCD timestamp is the time of the FIRST sample in the batch. A packet that continues the batch
                // contiguously must not replace it: OAI writes the S-slot tail (e.g. 2192 samples) and then the UL
                // slot; taking the second write's timestamp scheduled the whole burst that many samples late, so the
                // VSPA's burst end and window-end GO lay in the past when programmed and Tx stalled.
                const int64_t pktTs = srcPkt->meta.timestamp.GetTicks();
                if (samplesFilled == 0)
                {
                    txtimestamp = pktTs;
                    hasTimestamp = true;
                }
                else if (!hasTimestamp)
                {
                    txtimestamp = pktTs - samplesFilled;
                    hasTimestamp = true;
                }
                else if (pktTs != txtimestamp + samplesFilled)
                {
                    // timestamp discontinuity inside a batch: submit the batch as the end of its burst,
                    // this packet then starts a new burst with its own timestamp
                    endOfBurst = true;
                    outputReady = true;
                    samplesFilled = 0;
                    ++packetsCounter;
                    break;
                }
            }

            uint32_t bytesForFrame = 4;
            uint32_t samplesToConsume = std::min(uint32_t(samplesInBatch - samplesFilled), srcPkt->samples.size());

            DataConversion conversion;
            conversion.srcFormat = mConfig.format;
            conversion.destFormat = DataFormat::I16;
            conversion.channelCount = 1;

            int samplesDataSize = samplesToConsume * 4;
            auto dest = &dmaBuffers.at(stagingBufferIndex).va<complex16_t>()[dmaFilled / 4];
            if (conversion.srcFormat == DataFormat::F32)
            {
                auto src = reinterpret_cast<lime::complex32f_t* const*>(srcPkt->samples.front());
                for (uint32_t i = 0; i < samplesToConsume; ++i)
                    Rescale(dest[i], src[0][i]);
            }
            else if (conversion.srcFormat == DataFormat::I12)
            {
                auto src = reinterpret_cast<lime::complex12_t* const*>(srcPkt->samples.front());
                // upscale is done by VSPA, so can do straight memcpy
                std::memcpy(static_cast<void*>(dest), src[0], samplesDataSize);
            }
            else
            {
                auto src = reinterpret_cast<lime::complex16_t* const*>(srcPkt->samples.front());
                memcpy(dest, src[0], samplesDataSize);
            }

            srcPkt->samples.pop(samplesToConsume);
            srcPkt->meta.timestamp.AddTicks(samplesToConsume);

            dmaFilled += samplesDataSize;
            samplesFilled += samplesDataSize / bytesForFrame;

            const bool batchIsFull = samplesFilled == samplesInBatch;
            endOfBurst = srcPkt->meta.flush && srcPkt->samples.size() == 0;
            if (batchIsFull || endOfBurst)
            {
                outputReady = true;
                samplesFilled = 0;
                ++packetsCounter;
            }

            if (srcPkt->samples.empty())
            {
                mTx.packetsPool->push(srcPkt, true);
                srcPkt = nullptr;
            }
            if (outputReady)
                break;
        }

        // one callback for the entire batch
        if (reportProblems && mConfig.statusCallback)
            mConfig.statusCallback(true, &stats, mConfig.userData);

        if (!outputReady)
        {
            continue;
        }

        // submit
        if (startOfBurst)
            TxClearBurstStart(dmaBuffers.at(stagingBufferIndex));
        const uint32_t batchSize = endOfBurst ? TxAppendBurstEnd(dmaBuffers.at(stagingBufferIndex), dmaFilled) : dmaFilled;
        pcie->DMA_SyncForDevice(dmaBuffers.at(stagingBufferIndex));
        PendingWrite wrInfo{ stagingBufferIndex, dmaBuffers.at(stagingBufferIndex).va<uint8_t>(), batchSize };

        uint32_t flags = 0;
        if (startOfBurst)
            flags |= IQSTREAM_TRX_START;
        if (endOfBurst)
            flags |= IQSTREAM_TRX_END;
        if (hasTimestamp)
            flags |= IQSTREAM_HAS_TIMESTAMP;
        // if (stagingBufferIndex % irq_period == 0)
        flags |= IQSTREAM_IRQ;
        // printf("dma_submit ts:%X %x %i f:%x\n", txtimestamp, dmaBuffers.at(stagingBufferIndex).endpoint_pa(), wrInfo.size, flags);
        trace.add('S',
            txtimestamp,
            mRx.stats.timestamp,
            (wrInfo.size & 0xFFFF) | uint32_t((counters.requests & 0xFFFF) << 16),
            (flags & 0xFF) | ((pendingWrites.size() & 0xFF) << 8) | ((fifo->size() & 0xFF) << 16));
        // too far ahead for the firmware's 32 bit PHY timer: hold the batch until it is within the horizon
        const auto terminated = [this]() { return mTx.terminate.load(std::memory_order_relaxed); };
        if (hasTimestamp && !TxWaitForSchedule(txtimestamp, chrono::steady_clock::time_point::max(), terminated))
            break;
        const OpStatus status = tx_dma->SubmitTransfer(dmaBuffers.at(stagingBufferIndex), wrInfo.size, txtimestamp, flags);
        if (status != OpStatus::Success)
        {
            if (status == OpStatus::Busy)
                continue;

            lime::error("Failed to submit dma write %i", static_cast<int32_t>(status));
            ++stats.overrun;
            tx_dma->Wait();
            this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        txtimestamp = -1;
        startOfBurst = endOfBurst;
        hasTimestamp = false;

        endOfBurst = false;

        pendingWrites.push(wrInfo);
        stagingBufferIndex = (stagingBufferIndex + 1) % dmaBuffers.size();
        pcie->DMA_SyncForCPU(dmaBuffers.at(stagingBufferIndex));
        ++counters.requests;

        stats.packets += packetsCounter;
        outputReady = false;
        dmaFilled = 0;
        packetsCounter = 0;
    }
    if (monitor.joinable())
    {
        monitorStop.store(true);
        monitor.join();
    }
}

void LA9310_TRX::TxTeardown()
{
    if (mTx.stage.load(std::memory_order_relaxed) != Stream::ReadyStage::Disabled)
    {
        mTx.terminateWorker.store(true, std::memory_order_relaxed);
        {
            std::unique_lock lck{ streamMutex };
            mTx.terminateWorker.store(true, std::memory_order_relaxed);
            streamActive.notify_all();
        }

        mTx.terminate.store(true, std::memory_order_relaxed);
        if (mTx.fifo)
            mTx.fifo->wakeReader();
        try
        {
            if (mTx.thread.joinable())
                mTx.thread.join();
        } catch (...)
        {
            lime::error("Failed to join LA9310_TRX Tx thread"s);
        }
    }
    pcie->EnableEvents(0, 1 << M4_EVENT::VSPA_DDR_READ_DONE);

    {
        mTxDirect.running.store(false, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(mTxDirect.mutex);
        mTxDirect.enabled = false;
        TxDirectReset();
    }

    if (mTx.stagingPacket)
    {
        delete mTx.stagingPacket;
        mTx.stagingPacket = nullptr;
    }
    if (mTx.packetsPool)
    {
        while (mTx.packetsPool->pop(&mTx.stagingPacket, false))
            delete mTx.stagingPacket;
        mTx.stagingPacket = nullptr;
    }

    delete mTx.fifo.release();
    delete mTx.packetsPool.release();
}

int64_t LA9310_TRX::TxScheduleExcess(int64_t timestamp)
{
    const int64_t now = iqstreamer->IsStreamClockRunning() ? static_cast<int64_t>(iqstreamer->GetHardwareTimestamp()) : 0;
    return timestamp - now - iqstreamer->GetTxScheduleHorizon();
}

bool LA9310_TRX::TxWaitForSchedule(
    int64_t timestamp, std::chrono::steady_clock::time_point deadline, const std::function<bool()>& stop)
{
    for (int64_t excess = TxScheduleExcess(timestamp); excess >= 0; excess = TxScheduleExcess(timestamp))
    {
        if (stop())
            return false;
        const auto now = chrono::steady_clock::now();
        if (now >= deadline)
            return false;
        // until the timestamp gets within the horizon, in short steps so that stopping the stream does not wait long
        auto step = chrono::duration_cast<chrono::steady_clock::duration>(
            chrono::duration<double>((excess + 1) / std::max(mConfig.hintSampleRate, 1.0)));
        step = std::min<chrono::steady_clock::duration>(step, chrono::milliseconds(50));
        step = std::min(step, deadline - now);
        std::this_thread::sleep_for(step);
    }
    return true;
}

/// @brief Forgets all Tx batches, also the one being filled. Called with mTxDirect.mutex held.
void LA9310_TRX::TxDirectReset()
{
    TxDirect& d = mTxDirect;
    d.finalized = 0;
    d.submitted = 0;
    d.completed = 0;
    d.lastHwIndex = 0;
    d.fillBytes = 0;
    d.timestamp = -1;
    d.hasTimestamp = false;
    d.startOfBurst = true;
    d.lastUnderrun = 0;
    d.lastDrop = 0;
    d.bytesInPeriod = 0;
    d.underrunInPeriod = 0;
    d.lossAtPeriodStart = mTx.stats.loss;
    d.periodStart = std::chrono::steady_clock::now();
}

/// @brief Collects the Tx transfers the VSPA has completed and its underrun/drop counters, logs the periodic statistics.
/// Called with mTxDirect.mutex held.
void LA9310_TRX::TxDirectPoll()
{
    TxDirect& d = mTxDirect;
    StreamStats& stats = mTx.stats;
    if (d.batches.empty())
        return;

    const uint32_t done = iqstreamer->tx_dma->GetCounters().transfersCompleted;
    uint64_t diff = ReadySlots(done, d.lastHwIndex, 65536);
    d.lastHwIndex = done;
    diff = std::min(diff, d.submitted - d.completed);
    for (; diff > 0; --diff, ++d.completed)
    {
        const uint32_t size = d.batches[d.completed % d.batches.size()].size;
        stats.bytesTransferred += size;
        d.bytesInPeriod += size;
    }

    // the firmware's counters count from the stream start, like the Tx thread only read them while the stream runs
    if (!d.running.load(std::memory_order_relaxed))
        return;

    // 16 bit counters, the deltas wrap around with them
    volatile proxy_data_t* proxy = proxy_mem.va<volatile proxy_data_t>();
    uint16_t delta;
    if ((delta = uint16_t(proxy->tx_udr - d.lastUnderrun)))
    {
        stats.underrun += delta;
        d.underrunInPeriod += delta;
        d.lastUnderrun += delta;
        TxTrace::Get().add('U', delta, mRx.stats.timestamp, 0, 0);
    }
    if ((delta = uint16_t(proxy->tx_drop - d.lastDrop)))
    {
        stats.loss += delta;
        d.lastDrop += delta;
    }

    const auto now = std::chrono::steady_clock::now();
    const auto timePeriod = std::chrono::duration_cast<std::chrono::milliseconds>(now - d.periodStart).count();
    if (timePeriod < statsPeriod_ms)
        return;

    stats.dataRate_Bps = 1000.0 * d.bytesInPeriod / timePeriod;
    if (showStats || mCallback_logMessage)
    {
        const int64_t lossDelta = stats.loss - d.lossAtPeriodStart;
        char msg[512];
        std::snprintf(msg,
            sizeof(msg) - 1,
            "la9310 Tx: %3.3f MB/s | TS:%" PRIu64 " pkt:%" PRIi64 " u:%" PRIu32 "(%+i) l:%" PRIu32 "(%+" PRIi64 ") dma:%" PRIu64
            "/%" PRIu64 " pending:%" PRIu64,
            stats.dataRate_Bps / 1e6,
            stats.timestamp,
            stats.packets,
            stats.underrun,
            d.underrunInPeriod,
            stats.loss,
            lossDelta,
            d.submitted,
            d.completed,
            d.finalized - d.submitted);
        if (showStats)
            lime::info("%s", msg);
        if (mCallback_logMessage)
        {
            const bool showAsWarning = d.underrunInPeriod || lossDelta;
            mCallback_logMessage(showAsWarning ? LogLevel::Warning : LogLevel::Debug, msg);
        }
    }
    d.periodStart = now;
    d.bytesInPeriod = 0;
    d.underrunInPeriod = 0;
    d.lossAtPeriodStart = stats.loss;
}

/// @brief Submits the finalized batches to the VSPA TCD FIFO. Called with mTxDirect.mutex held, while the stream runs.
/// A batch that fails stays pending and is retried by the next call.
OpStatus LA9310_TRX::TxDirectSubmitPending()
{
    TxDirect& d = mTxDirect;
    TxTrace& trace = TxTrace::Get();
    while (d.submitted < d.finalized)
    {
        const size_t index = d.submitted % d.batches.size();
        const TxDirect::Batch& batch = d.batches[index];
        // Too far ahead for the firmware's 32 bit PHY timer: stays pending, later Transmit() calls submit it in time
        if ((batch.flags & IQSTREAM_HAS_TIMESTAMP) && TxScheduleExcess(batch.timestamp) >= 0)
            break;
        trace.add('S',
            batch.timestamp,
            mRx.stats.timestamp,
            (batch.size & 0xFFFF) | uint32_t((d.submitted & 0xFFFF) << 16),
            (batch.flags & 0xFF) | (((d.submitted - d.completed) & 0xFF) << 8));
        const OpStatus status =
            iqstreamer->tx_dma->SubmitTransfer(mTxArgs.buffers[index], batch.size, batch.timestamp, batch.flags);
        if (status != OpStatus::Success)
        {
            lime::error("Failed to submit dma write %i", static_cast<int32_t>(status));
            ++mTx.stats.overrun;
            return status;
        }
        ++d.submitted;
    }
    return OpStatus::Success;
}

/// @brief Clears the first sample of a burst. The DAC outputs it from the moment the firmware queues the burst, which can be
/// long before the burst starts: any other value is a carrier at the Tx LO, in TDD received as a DC offset.
/// Newer firmware does it by itself.
void LA9310_TRX::TxClearBurstStart(DMA_Buffer& buffer) const
{
    if (!iqstreamer->IsTxIdleZero())
        std::memset(buffer.va<uint8_t>(), 0, sizeof(complex16_t));
}

/// @brief Appends zeros to the last batch of a burst. When the DAC stops, it holds a sample that is still in its FIFO, up
/// to the FIFO's length before the burst's end. That is a carrier at the Tx LO, in TDD received as a DC offset. After
/// zeros for the whole FIFO it holds zero. Newer firmware appends them by itself (mTxBurstEndZeros is 0).
/// The firmware reads whole blocks of samples and transmits up to 63 samples past the end of the data (more go into its
/// interpolation filters), so the rest of the last block is cleared, with any firmware.
/// @param bytes the batch's size
/// @return the batch's size with the appended zeros
uint32_t LA9310_TRX::TxAppendBurstEnd(DMA_Buffer& buffer, uint32_t bytes) const
{
    constexpr uint32_t blockBytes = 512 * sizeof(complex16_t);
    const uint32_t total = bytes + mTxBurstEndZeros * sizeof(complex16_t);
    const uint32_t blocksEnd = (total + blockBytes - 1) / blockBytes * blockBytes;
    assert(blocksEnd <= buffer.size());
    std::memset(buffer.va<uint8_t>() + bytes, 0, blocksEnd - bytes);
    return total;
}

/// @brief Closes the batch being filled, it then waits in its DMA buffer to be submitted. Called with mTxDirect.mutex held.
void LA9310_TRX::TxDirectFinalize(bool endOfBurst)
{
    TxDirect& d = mTxDirect;
    assert(d.fillBytes > 0);
    const size_t index = d.finalized % d.batches.size();
    if (d.startOfBurst)
        TxClearBurstStart(mTxArgs.buffers[index]);
    const uint32_t size = endOfBurst ? TxAppendBurstEnd(mTxArgs.buffers[index], d.fillBytes) : d.fillBytes;
    pcie->DMA_SyncForDevice(mTxArgs.buffers[index]);

    uint32_t flags = IQSTREAM_IRQ; // completions wake the Wait() in TxDirectTemplate()
    if (d.startOfBurst)
        flags |= IQSTREAM_TRX_START;
    if (endOfBurst)
        flags |= IQSTREAM_TRX_END;
    if (d.hasTimestamp)
        flags |= IQSTREAM_HAS_TIMESTAMP;
    d.batches[index] = TxDirect::Batch{ size, d.timestamp, flags };
    ++d.finalized;

    StreamStats& stats = mTx.stats;
    ++stats.packets;
    if (d.hasTimestamp)
        stats.timestamp = d.timestamp + d.fillBytes / sizeof(complex16_t);

    d.startOfBurst = endOfBurst;
    d.fillBytes = 0;
    d.timestamp = -1;
    d.hasTimestamp = false;
}

/// @brief Transmit() without the Tx thread: converts the samples into the DMA buffers on the caller's thread and submits
/// each batch as soon as it is complete. Blocks while all DMA buffers are in flight, at most for timeout.
/// Before Start() the samples are kept in the DMA buffers, Start() submits them; once those are full, it returns short.
template<class T>
uint32_t LA9310_TRX::TxDirectTemplate(
    const T* const* samples, uint32_t count, const StreamTxMeta* meta, chrono::microseconds timeout)
{
    static_assert(sizeof(T) == sizeof(complex16_t) || std::is_same_v<T, complex32f_t>);
    TxDirect& d = mTxDirect;
    const auto deadline = chrono::steady_clock::now() + timeout;
    const bool useTimestamp = meta && meta->hasTimestamp;
    const bool flush = meta && (meta->flags & StreamTxMeta::EndOfBurst);
    int64_t ts = 0;
    if (useTimestamp)
    {
        Timespec t = meta->timestamp;
        t.SetTickRate(mConfig.hintSampleRate);
        ts = t.GetTicks();
    }

    // Samples timestamped further ahead than the firmware's 32 bit PHY timer can tell apart wait here, without the lock,
    // until their last batch can be submitted. Not before Start(): the samples are kept until it, Start() holds back
    // those that are too far ahead.
    if (useTimestamp && d.running.load(std::memory_order_relaxed) &&
        !TxWaitForSchedule(ts + count, deadline, [&d]() { return !d.running.load(std::memory_order_relaxed); }))
        return 0;

    std::lock_guard<std::mutex> lock(d.mutex);
    if (!d.enabled || d.batches.empty() || !samples || !samples[0])
        return 0;

    TxTrace& trace = TxTrace::Get();
    if (trace.on() && useTimestamp)
        trace.add('W', ts, mRx.stats.timestamp, count, (flush ? 1 : 0) | (((d.finalized - d.completed) & 0xFFFF) << 1));

    const std::shared_ptr<IQStreamer_DMA>& tx_dma = iqstreamer->tx_dma;
    const size_t bufferCount = d.batches.size();
    const uint32_t batchSamples = mTxArgs.samplesInPacket * mTxArgs.packetsToBatch;
    // the VSPA scales 12 bit samples up itself, float samples are scaled to the link's range here
    const bool toI12 = mConfig.format == DataFormat::I12;

    auto submit = [&]() {
        if (d.running.load(std::memory_order_relaxed))
            TxDirectSubmitPending();
    };

    // Waits until the next DMA buffer is free to fill. Keeps one buffer spare, like the Tx thread.
    auto waitForBuffer = [&]() -> bool {
        TxDirectPoll();
        while (d.finalized - d.completed >= bufferCount - 1)
        {
            // only completions free buffers: none come before Start(), or after Stop()
            if (!d.running.load(std::memory_order_relaxed))
                return false;
            const auto now = chrono::steady_clock::now();
            if (now >= deadline)
                return false;
            // short steps, so that Stop() does not wait long for the lock
            const auto step =
                std::min<chrono::milliseconds>(chrono::milliseconds(10), chrono::ceil<chrono::milliseconds>(deadline - now));
            tx_dma->Wait(step);
            TxDirectPoll();
            submit(); // batches held back by the schedule horizon
        }
        return true;
    };

    TxDirectPoll();
    submit(); // retries a submission that failed earlier

    const T* src = samples[0]; // single Tx pipe, streams the first configured channel
    uint32_t consumed = 0;
    while (consumed < count)
    {
        if (d.fillBytes == 0)
        {
            if (!waitForBuffer())
                break;
            pcie->DMA_SyncForCPU(mTxArgs.buffers[d.finalized % bufferCount]);
        }

        const uint32_t filledSamples = d.fillBytes / sizeof(complex16_t);
        if (useTimestamp)
        {
            // The TCD timestamp is the time of the batch's FIRST sample. Samples that continue the batch contiguously
            // must not replace it (see TransmitPacketsLoop()).
            const int64_t pos = ts + consumed;
            if (filledSamples == 0)
            {
                d.timestamp = pos;
                d.hasTimestamp = true;
            }
            else if (!d.hasTimestamp)
            {
                d.timestamp = pos - filledSamples;
                d.hasTimestamp = true;
            }
            else if (pos != d.timestamp + filledSamples)
            {
                // timestamp discontinuity inside a batch: it ends its burst, these samples start a new one
                TxDirectFinalize(true);
                submit();
                continue;
            }
        }

        const uint32_t toCopy = std::min(count - consumed, batchSamples - filledSamples);
        complex16_t* dest = &mTxArgs.buffers[d.finalized % bufferCount].va<complex16_t>()[filledSamples];
        if constexpr (std::is_same_v<T, complex32f_t>)
        {
            if (toI12)
            {
                complex12_t* dest12 = static_cast<complex12_t*>(dest);
                for (uint32_t i = 0; i < toCopy; ++i)
                    Rescale(dest12[i], src[consumed + i]);
            }
            else
            {
                for (uint32_t i = 0; i < toCopy; ++i)
                    Rescale(dest[i], src[consumed + i]);
            }
        }
        else
            std::memcpy(static_cast<void*>(dest), &src[consumed], toCopy * sizeof(complex16_t));

        d.fillBytes += toCopy * sizeof(complex16_t);
        consumed += toCopy;

        const bool endOfBurst = flush && consumed == count;
        if (d.fillBytes == batchSamples * sizeof(complex16_t) || endOfBurst)
        {
            TxDirectFinalize(endOfBurst);
            submit();
        }
    }

    // a flush without samples ends the burst with what is already in the batch
    if (count == 0 && flush && d.fillBytes > 0)
    {
        TxDirectFinalize(true);
        submit();
    }

    trace.add('w', ts, mRx.stats.timestamp, consumed);
    return consumed;
}

template<class T>
uint32_t LA9310_TRX::StreamMetaToStreamTxMeta(
    const T* const* samples, uint32_t count, const StreamMeta* meta, std::chrono::microseconds timeout)
{
    StreamTxMeta txmeta;
    txmeta.hasTimestamp = meta ? meta->waitForTimestamp : false;
    txmeta.flags = meta ? (meta->flushPartialPacket ? StreamTxMeta::EndOfBurst : 0) : 0;
    if (txmeta.hasTimestamp)
    {
        if (mConfig.timestampType == TimestampType::SAMPLE_TICKS)
            txmeta.timestamp = Timespec(int64_t(meta->timestamp / mConfig.hintSampleRate));
        else
            txmeta.timestamp = Timespec(meta->timestamp >> 32, (meta->timestamp & 0xFFFFFFFF) / 1e9);
    }
    return StreamTxTemplate(samples, count, &txmeta, timeout);
}

template<class T>
uint32_t LA9310_TRX::StreamTxTemplate(
    const T* const* samples, uint32_t count, const StreamTxMeta* meta, chrono::microseconds timeout)
{
    // printf("TxTemplate TS:%li, sz:%i\n", meta->timestamp.GetTicks(), count);
    const int chCount = mConfig.channels.at(lime::TRXDir::Tx).size();
    const bool useTimestamp = meta ? (meta->hasTimestamp) : false;
    const bool flush = meta ? (meta->flags & StreamTxMeta::EndOfBurst) : false;

    Timespec ts = meta->timestamp;
    const int ticksPerSample = 1;
    ts.SetTickRate(ticksPerSample * mConfig.hintSampleRate);
    TxTrace& trace = TxTrace::Get();
    const int64_t traceTs = ts.GetTicks();
    if (trace.on() && useTimestamp)
        trace.add('W', traceTs, mRx.stats.timestamp, count, (flush ? 1 : 0) | ((mTx.fifo ? mTx.fifo->size() & 0xFFFF : 0) << 1));

    uint32_t samplesRemaining = count;

    bool timeGap = true; // expectedTS != lime::Timespec(meta->timestamp);

    if (mTx.stagingPacket && timeGap)
    {
        if (!mTx.fifo->push(mTx.stagingPacket, true, timeout))
            return 0;

        mTx.stagingPacket = nullptr;
    }

    assert(samples);
    assert(samples[0]);

    const T* src[8] = { nullptr };
    for (int c = 0; c < chCount; ++c)
        src[c] = samples[c];

    while (samplesRemaining > 0)
    {
        if (!mTx.stagingPacket)
        {
            mTx.packetsPool->pop(&mTx.stagingPacket);
            if (!mTx.stagingPacket)
                break;

            mTx.stagingPacket->Reset();
            mTx.stagingPacket->meta.timestamp = ts;
            mTx.stagingPacket->meta.useTimestamp = useTimestamp;
        }

        int consumed = mTx.stagingPacket->samples.push(src, samplesRemaining);
        for (int c = 0; c < chCount; ++c)
            src[c] += consumed;

        samplesRemaining -= consumed;
        ts.AddTicks(consumed * ticksPerSample);

        bool pushPacket = mTx.stagingPacket->samples.isFull();

        if (samplesRemaining == 0 && flush)
        {
            mTx.stagingPacket->meta.flush = flush;
            pushPacket = true;
        }

        if (pushPacket)
        {
            if (!mTx.fifo->push(mTx.stagingPacket, true, chrono::microseconds(1000000)))
                break;

            mTx.stagingPacket = nullptr;
        }
    }

    trace.add('w', traceTs, mRx.stats.timestamp, count - samplesRemaining);
    return count - samplesRemaining;
}

/// @brief Gets Rx/Tx data transfer statistics.
/// @param rxStats Pointer to rx statistics structure, (Optional, can be NULL)
/// @param txStats Pointer to rx statistics structure, (Optional, can be NULL)
void LA9310_TRX::StreamStatus(StreamStats* rxStats, StreamStats* txStats)
{
    if (txStats && mTxDirect.enabled)
    {
        // Transmit() polls the counters itself while it holds the lock
        std::unique_lock<std::mutex> lock(mTxDirect.mutex, std::try_to_lock);
        if (lock.owns_lock())
            TxDirectPoll();
        *txStats = mTx.stats;
        txStats->FIFO = { mTxDirect.batches.size(), static_cast<std::size_t>(mTxDirect.finalized - mTxDirect.completed) };
    }
    else if (txStats)
    {
        *txStats = mTx.stats;
        if (mTx.fifo)
            txStats->FIFO = { mTx.fifo->max_size(), mTx.fifo->size() };
        else
            txStats->FIFO = { 1, 0 };
    }
    if (rxStats && mRxDirect.enabled)
    {
        // Receive() polls the counters itself while it holds the lock
        std::unique_lock<std::mutex> lock(mRxDirect.mutex, std::try_to_lock);
        if (lock.owns_lock())
            RxDirectPoll();
        *rxStats = mRx.stats;
        rxStats->FIFO = { rx_buffers[0].size(), static_cast<std::size_t>(mRxDirect.completed - mRxDirect.read) };
    }
    else if (rxStats)
    {
        *rxStats = mRx.stats;
        if (mRx.fifo)
            rxStats->FIFO = { mRx.fifo->max_size(), mRx.fifo->size() };
        else
            rxStats->FIFO = { 1, 0 };
    }
}

uint32_t LA9310_TRX::Receive(lime::complex32f_t* const* samples, uint32_t count, StreamRxMeta* meta)
{
    if (mRxDirect.enabled)
        return RxDirectTemplate(samples, count, meta, RFStream::DEFAULT_TIMEOUT);
    return StreamRxTemplate<complex32f_t>(samples, count, meta, chrono::microseconds(1000000));
}

uint32_t LA9310_TRX::Receive(lime::complex16_t* const* samples, uint32_t count, StreamRxMeta* meta)
{
    if (mRxDirect.enabled)
        return RxDirectTemplate(samples, count, meta, RFStream::DEFAULT_TIMEOUT);
    return StreamRxTemplate<complex16_t>(samples, count, meta, chrono::microseconds(1000000));
}

uint32_t LA9310_TRX::Receive(lime::complex12_t* const* samples, uint32_t count, StreamRxMeta* meta)
{
    if (mRxDirect.enabled)
        return RxDirectTemplate(samples, count, meta, RFStream::DEFAULT_TIMEOUT);
    return StreamRxTemplate<complex12_t>(samples, count, meta, chrono::microseconds(1000000));
}

uint32_t LA9310_TRX::Transmit(const lime::complex32f_t* const* samples, uint32_t count, const StreamTxMeta* meta)
{
    if (mTxDirect.enabled)
        return TxDirectTemplate(samples, count, meta, RFStream::DEFAULT_TIMEOUT);
    return StreamTxTemplate(samples, count, meta, chrono::microseconds(10000));
}

uint32_t LA9310_TRX::Transmit(const lime::complex16_t* const* samples, uint32_t count, const StreamTxMeta* meta)
{
    if (mTxDirect.enabled)
        return TxDirectTemplate(samples, count, meta, RFStream::DEFAULT_TIMEOUT);
    return StreamTxTemplate(samples, count, meta, chrono::microseconds(100000));
}

uint32_t LA9310_TRX::Transmit(const lime::complex12_t* const* samples, uint32_t count, const StreamTxMeta* meta)
{
    if (mTxDirect.enabled)
        return TxDirectTemplate(samples, count, meta, RFStream::DEFAULT_TIMEOUT);
    return StreamTxTemplate(samples, count, meta, chrono::microseconds(100000));
}

} // namespace lime

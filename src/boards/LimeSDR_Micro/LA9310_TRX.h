#ifndef LIME_LA9310_TRX_H
#define LIME_LA9310_TRX_H

#include <functional>
#include <chrono>
#include <vector>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/StreamConfig.h"
#include "limesuiteng/complex.h"
#include "limesuiteng/RFStream.h"
#include "streaming/PacketsFIFO.h"
#include "streaming/StreamPacket.h"

#include "chips/LA9310/firmware/IQStreamer.h"
#include "comms/DMA_Buffer.h"

namespace lime {

/** @brief Class responsible for receiving and transmitting continuous sample data */
class LA9310_TRX : public RFStream
{
  public:
    LA9310_TRX(std::shared_ptr<LA9310_IQStreamer> iqstreamer, std::shared_ptr<LA9310_PCIe> pcie);
    virtual ~LA9310_TRX();

    uint64_t GetHardwareTimestamp() const override;
    OpStatus SetHardwareTimestamp(const uint64_t now);
    OpStatus Setup(const lime::StreamConfig& cfg) override;
    const StreamConfig& GetConfig() const override;
    OpStatus Start() override;
    OpStatus StageStart() override;
    void Stop() override;
    void Teardown() override;

    /// @brief Gets whether the stream is currently running or not.
    /// @return The current status of the stream (true if running).
    constexpr inline bool IsStreamRunning() const { return mStreamEnabled; }

    uint32_t Receive(lime::complex32f_t* const* samples, uint32_t count, StreamRxMeta* meta) override;
    uint32_t Receive(lime::complex16_t* const* samples, uint32_t count, StreamRxMeta* meta) override;
    uint32_t Receive(lime::complex12_t* const* samples, uint32_t count, StreamRxMeta* meta) override;
    // Unless LIME_RX_THREAD=1 is set, Receive() runs without an Rx thread: it converts the samples on the caller's thread
    // straight from the DMA buffers the VSPA has filled. The VSPA does not wait for the reader, so the caller has to keep
    // up: RxSetup() sizes the 32 DMA buffers to hold at least 5 ms of samples.

    uint32_t Transmit(const lime::complex32f_t* const* samples, uint32_t count, const StreamTxMeta* meta) override;
    uint32_t Transmit(const lime::complex16_t* const* samples, uint32_t count, const StreamTxMeta* meta) override;
    uint32_t Transmit(const lime::complex12_t* const* samples, uint32_t count, const StreamTxMeta* meta) override;
    // Unless LIME_TX_THREAD=1 is set, Transmit() runs without a Tx thread: it converts the samples on the caller's
    // thread, writes them directly into the DMA buffers and submits them to the VSPA, blocking while all buffers are in flight.

    /// @brief Sets the callback to use for message logging.
    /// @param callback The new callback to use.
    void SetMessageLogCallback(SDRDevice::LogCallbackType callback) { mCallback_logMessage = callback; }
    /// @brief Sets a function that Start() calls first, before anything is submitted to the VSPA: the board updates the
    /// firmware's timestamp delays there, as they depend on settings that can change between streams.
    void SetPrepareStartCallback(std::function<void()> callback) { mPrepareStart = std::move(callback); }
    void StreamStatus(StreamStats* rx, StreamStats* tx) override;

    /** @brief The transfer arguments. */
    struct TransferArgs {
        std::vector<DMA_Buffer> buffers; ///< The memory buffers to use.
        int32_t bufferSize; ///< The size of a single buffer.
        int16_t packetSize; ///< The size of a single packet.
        uint8_t packetsToBatch; ///< The amount of packets to batch in a single data transfer operation.
        int32_t samplesInPacket; ///< The amount of samples in a single packet.
    };

  private:
    std::shared_ptr<LA9310_IQStreamer> iqstreamer;
    std::shared_ptr<LA9310_PCIe> pcie;

    DMA_Buffer proxy_mem; ///< from the uncached DMA pool
    // Rx gap fill: next sample timestamp the reader expects (-1 = none yet), samples zero-filled so far
    int64_t mRxNextTs{ -1 };
    uint64_t mRxGapFilled{ 0 };
    bool mRxGapFill{ true };
    // Rx half duplex: Rx samples overlapping Tx bursts are dropped by the VSPA, the gaps are expected and not a loss
    bool mRxHalfDuplex{ false };
    // The firmware packs Rx samples to 12 bits (IQStreamer::IsRxPacked12()): 3 bytes per sample in the DMA buffers
    bool mRxPacked12{ false };
    uint64_t mRxHalfDuplexGaps{ 0 }; ///< gaps the VSPA reported so far
    DMA_Buffer txiqflood_mem; ///< from the cached DMA pool, the device reads it
    DMA_Buffer rx_lane_dma_mem[4]; ///< from the cached DMA pool, the device writes them, sized by RxSetup()
    std::vector<DMA_Buffer> rx_buffers[4];

    OpStatus RxSetup();
    OpStatus RxArm();
    void RxWorkLoop();
    void ReceivePacketsLoop();
    void RxTeardown();

    OpStatus TxSetup();
    OpStatus TxArm();
    void TxWorkLoop();
    void TransmitPacketsLoop();
    void TxTeardown();

    uint64_t mTimestampOffset;
    lime::StreamConfig mConfig;

    TransferArgs mRxArgs;
    TransferArgs mTxArgs;
    uint32_t mTxBurstEndZeros{ 0 }; ///< samples, see TxAppendBurstEnd()

    SDRDevice::LogCallbackType mCallback_logMessage;
    std::condition_variable streamActive;
    std::mutex streamMutex;
    bool mStreamEnabled;
    std::function<void()> mPrepareStart;
    bool mNeedsRearm{ false }; ///< Stop() has disabled the VSPA pipelines, StageStart() must arm them again

    struct Stream {
        enum class ReadyStage : uint8_t { Disabled = 0, WorkerReady = 1, Active = 2 };

        std::unique_ptr<PacketsFIFO<StreamPacket*>> packetsPool;
        std::unique_ptr<PacketsFIFO<StreamPacket*>> fifo;
        StreamPacket* stagingPacket;
        StreamStats stats;
        std::thread thread;
        std::atomic<uint64_t> lastTimestamp;
        std::atomic<bool> terminate;
        std::atomic<bool> terminateWorker;
        std::atomic<ReadyStage> stage;
        std::mutex mutex;
        std::condition_variable cv;
        // how many packets to batch in data transaction
        // lower count will give better latency, but can cause problems with really high data rates
        uint16_t samplesInPkt;
        uint8_t packetsToBatch;

        Stream()
            : packetsPool(nullptr)
            , fifo(nullptr)
            , stagingPacket(nullptr)
            , terminateWorker(false)
            , stage(ReadyStage::Disabled)
        {
        }

        ~Stream() { DeleteMemoryPool(); }

        void DeleteMemoryPool()
        {
            do
            {
                if (stagingPacket)
                    delete stagingPacket;
                stagingPacket = nullptr;
                if (packetsPool && !packetsPool->pop(&stagingPacket, false, std::chrono::microseconds(0)))
                    break;
            } while (stagingPacket);
        }
    };

    Stream mRx;
    Stream mTx;

    /// @brief State of the threadless Tx path: Transmit() converts the samples on the caller's thread straight into the
    /// DMA buffers and submits them to the VSPA TCD FIFO.
    /// Batch n (counted from the pipeline prime) uses DMA buffer n % buffers.size(). Batches are finalized when full or at
    /// a burst end, submitted once the stream runs (those finalized before Start() wait for it), and completed when the
    /// VSPA has read them.
    struct TxDirect {
        struct Batch {
            uint32_t size; ///< bytes
            int64_t timestamp;
            uint32_t flags;
        };
        bool enabled{ false }; ///< Tx uses this path instead of the Tx thread
        std::mutex mutex; ///< serializes Transmit() against Start()/Stop()/StreamStatus()
        std::atomic<bool> running{ false }; ///< between Start() and Stop(): batches can be submitted
        std::vector<Batch> batches; ///< one per DMA buffer
        uint64_t finalized{ 0 };
        uint64_t submitted{ 0 };
        uint64_t completed{ 0 };
        uint32_t lastHwIndex{ 0 }; ///< VSPA transfers done counter at the last poll
        // batch being filled, in buffer finalized % buffers.size()
        uint32_t fillBytes{ 0 };
        int64_t timestamp{ -1 }; ///< of the first sample in the batch
        bool hasTimestamp{ false };
        bool startOfBurst{ true };
        // statistics
        uint16_t lastUnderrun{ 0 }; ///< proxy_data_t::tx_udr at the last poll
        uint16_t lastDrop{ 0 }; ///< proxy_data_t::tx_drop at the last poll
        int64_t bytesInPeriod{ 0 };
        int32_t underrunInPeriod{ 0 };
        int64_t lossAtPeriodStart{ 0 };
        std::chrono::steady_clock::time_point periodStart;
    };
    TxDirect mTxDirect;

    /// @brief State of the threadless Rx path: Receive() reads and converts the samples on the caller's thread straight
    /// from the DMA buffers. The VSPA fills the buffers in turn without waiting for the reader: transfer n (counted from
    /// the pipeline prime) is in DMA buffer n % rx_buffers[lane].size() of every lane, and its output block reports its
    /// timestamp and size.
    struct RxDirect {
        bool enabled{ false }; ///< Rx uses this path instead of the Rx thread
        std::mutex mutex; ///< serializes Receive() against Stop()/Teardown()/StreamStatus()
        std::atomic<bool> running{ false }; ///< between Start() and Stop(): transfers complete
        bool started{ false }; ///< a transfer has been read since the stream start
        uint64_t completed{ 0 }; ///< transfers the VSPA has completed on the last lane
        uint64_t read{ 0 }; ///< next transfer to read
        uint32_t lastHwIndex{ 0 }; ///< VSPA transfers done counter at the last poll
        // transfer `read`, once loaded
        bool loaded{ false };
        uint32_t blockSamples{ 0 };
        uint32_t blockOffset{ 0 }; ///< samples of the block already returned or skipped
        int64_t blockTimestamp{ 0 };
        int64_t expectedTimestamp{ -1 }; ///< of the transfer following the last loaded one, -1 = none yet
        // statistics
        int64_t bytesInPeriod{ 0 };
        uint32_t overrunAtPeriodStart{ 0 };
        uint32_t lossAtPeriodStart{ 0 };
        std::chrono::steady_clock::time_point periodStart;
    };
    RxDirect mRxDirect;

    void RxDirectReset();
    void RxDirectPoll();
    bool RxDirectLoad(std::chrono::steady_clock::time_point deadline);
    void RxDirectRelease();
    template<class T>
    uint32_t RxDirectTemplate(T* const* dest, uint32_t count, StreamRxMeta* meta, std::chrono::microseconds timeout);

    /// @return By how many samples a Tx timestamp is beyond the firmware's schedule horizon: it can be submitted when
    /// this is negative. Before the stream clock runs the stream starts at timestamp 0.
    int64_t TxScheduleExcess(int64_t timestamp);
    /// @brief Waits until a Tx timestamp is within the firmware's schedule horizon (IQStreamer::GetTxScheduleHorizon()),
    /// so that the 32 bit PHY timer it is converted into is not ambiguous.
    /// @param stop Polled between short waits, ends the wait early
    /// @return Whether the timestamp can be submitted, false if the deadline passed or stop() returned true first
    bool TxWaitForSchedule(int64_t timestamp, std::chrono::steady_clock::time_point deadline, const std::function<bool()>& stop);

    void TxDirectReset();
    void TxDirectPoll();
    OpStatus TxDirectSubmitPending();
    void TxDirectFinalize(bool endOfBurst);
    void TxClearBurstStart(DMA_Buffer& buffer) const;
    uint32_t TxAppendBurstEnd(DMA_Buffer& buffer, uint32_t bytes) const;
    template<class T>
    uint32_t TxDirectTemplate(const T* const* samples, uint32_t count, const StreamTxMeta* meta, std::chrono::microseconds timeout);

    template<class T>
    uint32_t StreamMetaToStreamTxMeta(
        const T* const* samples, uint32_t count, const StreamMeta* meta, std::chrono::microseconds timeout);
    template<class T>
    uint32_t StreamRxTemplate(T* const* dest, uint32_t count, StreamRxMeta* meta, std::chrono::microseconds timeout);
    template<class T>
    uint32_t StreamTxTemplate(const T* const* samples, uint32_t count, const StreamTxMeta* meta, std::chrono::microseconds timeout);

    uint32_t band_selection_restore;
    uint64_t stream_time_origin;
    double phytimer_samples_ratio;
};

} // namespace lime

#endif /* LIME_LA9310_TRX_H */

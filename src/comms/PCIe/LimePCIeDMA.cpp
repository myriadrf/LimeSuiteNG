#include "comms/PCIe/LimePCIeDMA.h"

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "comms/PCIe/LimePCIe.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/ToString.h"
#ifdef __unix__
    #include <unistd.h>
    #include <fcntl.h>
    #include <sys/ioctl.h>
    #include <sys/mman.h>
    #include "drivers/linux/limepcie/litepcie/litepcie_ioctl.h"
#endif

using namespace std::literals::string_literals;

namespace lime {

namespace {

/// How long Wait() waits for the engine's interrupt.
constexpr uint32_t waitTimeout_ms = 1000;

/// Orders the CPU's earlier memory writes before the following register writes, as the kernel's writel() does.
inline void IOWriteBarrier()
{
#if defined(__aarch64__) || defined(__arm__)
    asm volatile("dmb oshst" ::: "memory");
#elif defined(__riscv)
    asm volatile("fence w,o" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
    // stores aren't reordered with other stores, uncached ones included
    std::atomic_signal_fence(std::memory_order_seq_cst);
#else
    __sync_synchronize();
#endif
}

} // namespace

OpStatus LimePCIeDMA::GetChannelCount(LimePCIe& port, uint32_t& count)
{
    count = 0;
    PCIeResourceInfo csr;
    OpStatus status = port.FindResource("bar0", csr);
    if (status != OpStatus::Success)
        return ReportError(status, "%s: the device has no CSR window", port.GetPathName().c_str());
    // a single read, done by the driver
    const uint32_t value = port.ioread32(csr.index, LITEPCIE_CSR_DMA_CHANNELS_OFFSET);
    // a failed read, or a missing or unconfigured device, reads all ones
    if (value > LITEPCIE_MAX_DMA_CHANNELS)
        return ReportError(OpStatus::InvalidValue, "%s: invalid DMA channel count %u", port.GetPathName().c_str(), value);
    count = value;
    return OpStatus::Success;
}

LimePCIeDMA::LimePCIeDMA(std::shared_ptr<LimePCIe> port, uint32_t channel, DataTransferDirection dir)
    : port(port)
    , channel(channel)
    , dir(dir)
    , isInitialized(false)
    , isClaimed(false)
    , csrMapping(MAP_FAILED)
    , csrMappingSize(0)
    , regs(nullptr)
    , maxRingEntries(0)
    , maxTransferSize(0)
    , running(false)
    , loopEntries(0)
    , event(0)
    , eventEnabled(false)
    , lastIrqCount(0)
{
}

uint32_t LimePCIeDMA::DriverDirection() const
{
    return dir == DataTransferDirection::DeviceToHost ? LIMEPCIE_DMA_FROM_DEVICE : LIMEPCIE_DMA_TO_DEVICE;
}

OpStatus LimePCIeDMA::EnableEvent(bool enable)
{
    const uint32_t bit = 1u << event;
    OpStatus status = port->EnableEvents(enable ? bit : 0, bit);
    if (status == OpStatus::Success)
        eventEnabled = enable;
    return status;
}

uint32_t LimePCIeDMA::ReadReg(uint32_t offset) const
{
    return regs[offset / sizeof(uint32_t)];
}

void LimePCIeDMA::WriteReg(uint32_t offset, uint32_t value)
{
    regs[offset / sizeof(uint32_t)] = value;
}

OpStatus LimePCIeDMA::Claim()
{
    litepcie_dma_claim request{};
    request.channel = channel;
    request.direction = DriverDirection();
    request.claim = 1;
    if (ioctl(port->mFileDescriptor, LITEPCIE_IOCTL_DMA_CLAIM, &request) < 0)
    {
        const int err = errno;
        if (err == EBUSY)
            return ReportError(
                OpStatus::Busy, "%s: the DMA engine is in use by another program (PID %u)", GetName().c_str(), request.owner_pid);
        return ReportError(
            OpStatus::IOFailure, "%s: failed to claim the DMA engine errno(%i) %s", GetName().c_str(), err, strerror(err));
    }
    isClaimed = true;
    event = request.event;

    // The engine raises its interrupt only while the event is enabled
    OpStatus status = EnableEvent(true);
    if (status != OpStatus::Success)
        return status;
    lastIrqCount = 0;

    // Map the page of the CSR window that holds the engine's registers
    PCIeResourceInfo csr;
    status = port->FindResource("bar0", csr);
    if (status != OpStatus::Success)
        return ReportError(status, "%s: the device has no CSR window", GetName().c_str());
    const size_t pageSize = sysconf(_SC_PAGESIZE);
    const size_t pageOffset = request.csr_offset & ~(pageSize - 1);
    csrMapping = mmap(nullptr,
        pageSize,
        PROT_READ | PROT_WRITE,
        MAP_SHARED,
        port->mFileDescriptor,
        static_cast<off_t>(csr.mmapOffset + pageOffset));
    if (csrMapping == MAP_FAILED)
        return ReportError(OpStatus::IOFailure,
            "%s: failed to map the DMA engine's registers errno(%i) %s",
            GetName().c_str(),
            errno,
            strerror(errno));
    csrMappingSize = pageSize;
    regs = reinterpret_cast<volatile uint32_t*>(static_cast<uint8_t*>(csrMapping) + (request.csr_offset - pageOffset));
    return OpStatus::Success;
}

void LimePCIeDMA::Release()
{
    if (csrMapping != MAP_FAILED)
        munmap(csrMapping, csrMappingSize);
    csrMapping = MAP_FAILED;
    csrMappingSize = 0;
    regs = nullptr;

    if (eventEnabled && port->IsOpen())
        EnableEvent(false);
    eventEnabled = false;

    if (isClaimed && port->IsOpen())
    {
        // the driver stops the engine
        litepcie_dma_claim request{};
        request.channel = channel;
        request.direction = DriverDirection();
        request.claim = 0;
        ioctl(port->mFileDescriptor, LITEPCIE_IOCTL_DMA_CLAIM, &request);
    }
    isClaimed = false;
    running = false;
}

OpStatus LimePCIeDMA::AllocateRing(uint32_t entryCount, uint32_t entrySize)
{
    // Allocate as large pieces as the heap allows, each one is split into ring entries. The heap's limit depends on
    // the host, a piece that is too large fails with NoMemory and is retried smaller.
    uint32_t entriesPerAllocation = std::max<size_t>(1, std::min<size_t>(entryCount, LimePCIe::DMAMaxAllocHint / entrySize));
    OpStatus status = OpStatus::Success;
    while (ring.size() < entryCount)
    {
        const uint32_t count = std::min<uint32_t>(entriesPerAllocation, entryCount - ring.size());
        DMA_Buffer allocation;
        status = port->AllocDMABuffer(static_cast<size_t>(count) * entrySize,
            allocation,
            DMAPool::Cached,
            dir == DataTransferDirection::DeviceToHost ? DMADirection::FromDevice : DMADirection::ToDevice);
        if (status == OpStatus::NoMemory && count > 1)
        {
            // too large for the heap, or it's short of memory: try smaller pieces
            entriesPerAllocation = count / 2;
            continue;
        }
        if (status != OpStatus::Success)
            return ReportError(status,
                "%s: failed to allocate DMA buffers (%zu of %u allocated)",
                port->GetPathName().c_str(),
                ring.size(),
                entryCount);

        allocations.push_back(allocation);
        for (uint32_t i = 0; i < count; ++i)
            ring.push_back(allocation.subspan(static_cast<size_t>(i) * entrySize, entrySize));
    }
    return OpStatus::Success;
}

void LimePCIeDMA::ReleaseRing()
{
    // the engine must not use the buffers any more
    assert(!isClaimed);
    if (port->IsOpen())
    {
        for (const DMA_Buffer& allocation : allocations)
            port->FreeDMABuffer(allocation);
    }
    ring.clear();
    allocations.clear();
}

OpStatus LimePCIeDMA::Initialize()
{
    if (isInitialized)
        return OpStatus::Success;

    if (!port->IsOpen())
        return ReportError(OpStatus::NotConnected, "%s: the device is not open", GetName().c_str());

    litepcie_dma_info info{};
    if (ioctl(port->mFileDescriptor, LITEPCIE_IOCTL_DMA_INFO, &info) < 0)
        return ReportError(OpStatus::IOFailure, "%s: DMA info errno(%i) %s", port->GetPathName().c_str(), errno, strerror(errno));
    if (channel >= info.channel_count)
        return ReportError(OpStatus::NotSupported,
            "%s: DMA channel %u is not available, the device has %u",
            port->GetPathName().c_str(),
            channel,
            info.channel_count);
    maxRingEntries = info.max_ring_entries;
    maxTransferSize = info.max_transfer_size;

    OpStatus status = Claim();
    if (status == OpStatus::Success)
    {
        const uint32_t entrySize = std::min(info.entry_size_hint, info.max_transfer_size);
        status = AllocateRing(info.max_ring_entries, entrySize);
    }
    if (status != OpStatus::Success)
    {
        Release();
        ReleaseRing();
        return status;
    }
    isInitialized = true;
    return OpStatus::Success;
}

LimePCIeDMA::~LimePCIeDMA()
{
    if (!isInitialized)
        return;

    Stop();
    Release();
    ReleaseRing();
}

void LimePCIeDMA::PushDescriptor(const DMA_Buffer& entry, uint32_t size, bool irq)
{
    const uint64_t address = entry.endpoint_pa();
    // the buffer's contents, and the earlier descriptors, before the descriptor
    IOWriteBarrier();
    WriteReg(LITEPCIE_DMA_REG_TABLE_VALUE,
        LITEPCIE_DMA_DESC_LAST_DISABLE | (irq ? 0 : LITEPCIE_DMA_DESC_IRQ_DISABLE) | (size & LITEPCIE_DMA_DESC_LENGTH_MASK));
    WriteReg(LITEPCIE_DMA_REG_TABLE_ADDR_LSB, static_cast<uint32_t>(address));
    // adds the descriptor to the table
    WriteReg(LITEPCIE_DMA_REG_TABLE_WE, static_cast<uint32_t>(address >> 32));
}

void LimePCIeDMA::Stop()
{
    if (!regs)
        return;
    const bool wasRunning = (ReadReg(LITEPCIE_DMA_REG_ENABLE) & 1) != 0;
    const uint32_t status = ReadReg(LITEPCIE_DMA_REG_LOOP_STATUS);
    WriteReg(LITEPCIE_DMA_REG_LOOP_PROG_N, 0);
    WriteReg(LITEPCIE_DMA_REG_TABLE_FLUSH, 1);
    if (wasRunning) // let the transfer in progress finish
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    WriteReg(LITEPCIE_DMA_REG_ENABLE, 0);
    WriteReg(LITEPCIE_DMA_REG_TABLE_FLUSH, 1);
    if (wasRunning)
        lime::debug("%s %s stop, loops: %u, index: %u",
            GetName().c_str(),
            dir == DataTransferDirection::DeviceToHost ? "FROM_DEVICE" : "TO_DEVICE",
            status >> 16,
            status & 0xFFFF);
    running = false;
}

OpStatus LimePCIeDMA::Enable(bool enabled)
{
    if (!isInitialized)
        return OpStatus::Error;
    if (!enabled)
    {
        if (running)
            Stop();
        return OpStatus::Success;
    }
    if (running)
        return ReportError(OpStatus::Busy, "%s: DMA is already enabled", GetName().c_str());

    // empty table, every transfer is requested with SubmitRequest()
    WriteReg(LITEPCIE_DMA_REG_ENABLE, 0);
    WriteReg(LITEPCIE_DMA_REG_TABLE_FLUSH, 1);
    WriteReg(LITEPCIE_DMA_REG_LOOP_PROG_N, 0);
    loopEntries = maxRingEntries;
    WriteReg(LITEPCIE_DMA_REG_ENABLE, 1);
    running = true;
    return OpStatus::Success;
}

OpStatus LimePCIeDMA::EnableContinuous(bool enabled, uint32_t maxTransferSize, uint8_t irqPeriod)
{
    if (!isInitialized)
        return OpStatus::Error;
    if (!enabled)
        return Enable(false);
    if (running)
        return ReportError(OpStatus::Busy, "%s: DMA is already enabled", GetName().c_str());

    if (maxTransferSize == 0 || maxTransferSize > this->maxTransferSize)
        return ReportError(OpStatus::InvalidValue, "%s: invalid DMA transfer size %u", GetName().c_str(), maxTransferSize);
    for (size_t i = 0; i < ring.size(); ++i)
    {
        if (maxTransferSize > ring[i].size())
            return ReportError(OpStatus::InvalidValue,
                "%s: DMA transfer size %u is larger than ring entry %zu (%zu)",
                GetName().c_str(),
                maxTransferSize,
                i,
                ring[i].size());
    }
    if (irqPeriod == 0)
        irqPeriod = 1;

    WriteReg(LITEPCIE_DMA_REG_ENABLE, 0);
    WriteReg(LITEPCIE_DMA_REG_TABLE_FLUSH, 1);
    WriteReg(LITEPCIE_DMA_REG_LOOP_PROG_N, 0);
    for (size_t i = 0; i < ring.size(); ++i)
        PushDescriptor(ring[i], maxTransferSize, i % irqPeriod == 0);
    WriteReg(LITEPCIE_DMA_REG_LOOP_PROG_N, 1);
    loopEntries = ring.size();
    WriteReg(LITEPCIE_DMA_REG_ENABLE, 1);
    running = true;
    lime::debug("%s start continuous, %zu buffers of %u bytes, IRQ every: %u buffers",
        GetName().c_str(),
        ring.size(),
        maxTransferSize,
        irqPeriod);
    return OpStatus::Success;
}

IDMA::State LimePCIeDMA::GetCounters()
{
    IDMA::State dma{};
    if (!isInitialized || !running)
        return dma;

    const uint32_t status = ReadReg(LITEPCIE_DMA_REG_LOOP_STATUS);
    const uint32_t loops = status >> 16;
    const uint32_t index = status & 0xFFFF;
    if (dir == DataTransferDirection::DeviceToHost)
        dma.transfersCompleted = (loops * loopEntries + index) & 0xFFFF;
    else
        dma.transfersCompleted = index;
    return dma;
}

OpStatus LimePCIeDMA::SubmitRequest(uint64_t index, uint32_t bytesCount, DataTransferDirection direction, bool generateIRQ)
{
    if (!isInitialized)
        return OpStatus::Error;
    if (direction != dir || index >= ring.size())
        return OpStatus::InvalidValue;
    if (bytesCount == 0 || bytesCount > ring[index].size() || bytesCount > maxTransferSize)
        return ReportError(OpStatus::InvalidValue, "%s: invalid DMA request size %u", GetName().c_str(), bytesCount);

    PushDescriptor(ring[index], bytesCount, generateIRQ);
    return OpStatus::Success;
}

OpStatus LimePCIeDMA::Wait()
{
    if (!isInitialized)
        return OpStatus::Error;
    assert(port->IsOpen());

    // Returns at once if an interrupt came since the previous wait
    const OpStatus status = port->WaitEvent(event, std::chrono::milliseconds(waitTimeout_ms), &lastIrqCount);
    switch (status)
    {
    case OpStatus::Success:
    case OpStatus::Timeout: // EINTR too, the caller checks the counters anyway
        return status;
    default:
        throw std::runtime_error(GetName() + ": DMA wait failed: "s + ToString(status));
    }
}

void LimePCIeDMA::BufferOwnership(uint16_t index, DataTransferDirection bufferDirection)
{
    if (!isInitialized || index >= ring.size())
        return;

    if (bufferDirection == DataTransferDirection::DeviceToHost)
        port->DMA_SyncForCPU(ring[index]);
    else
        port->DMA_SyncForDevice(ring[index]);
}

std::vector<IDMA::Buffer> LimePCIeDMA::GetBuffers() const
{
    std::vector<IDMA::Buffer> buffers;
    buffers.reserve(ring.size());
    for (const DMA_Buffer& entry : ring)
        buffers.push_back({ entry.va<uint8_t>(), entry.size() });
    return buffers;
}

std::string LimePCIeDMA::GetName() const
{
    return port->GetPathName().string() + "/dma" + std::to_string(channel);
}

} // namespace lime

#ifndef LIME_LIMEPCIE_DMA_H
#define LIME_LIMEPCIE_DMA_H

#include "comms/IDMA.h"
#include "comms/DMA_Buffer.h"
#include "limesuiteng/OpStatus.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace lime {

class LimePCIe;

/** @brief One direction of a LitePCIe DMA channel of a limepcie driver's device.
 *
 * The engine is claimed from the driver, which delivers its interrupts as an event (LimePCIe::WaitEvent()) and stops
 * it if the port is closed. It's
 * programmed directly through its registers, mapped from the device's CSR window. The DMA buffers are allocated from
 * the driver's cached DMA pool, through the port's file descriptor, and written into the engine's descriptor table.
 */
class LimePCIeDMA : public IDMA
{
  public:
    /// @brief Constructs the DMA wrapper based on a PCIe interface.
    /// @param port The device. Its DMA buffers are allocated through it, it has to be open.
    /// @param channel The DMA channel to use, below the count that GetChannelCount() reads.
    /// @param dir The direction of communications to build the class for.
    LimePCIeDMA(std::shared_ptr<LimePCIe> port, uint32_t channel, DataTransferDirection dir);
    virtual ~LimePCIeDMA();

    /// @brief Reads the number of DMA channels from the device's gateware, a register in its CSR window (LimePCIe::ioread32()).
    /// @param port The device.
    /// @param count The number of channels, 0 if the device can't stream or the value isn't plausible.
    static OpStatus GetChannelCount(LimePCIe& port, uint32_t& count);

    OpStatus Initialize() override;

    OpStatus Enable(bool enabled) override;
    OpStatus EnableContinuous(bool enabled, uint32_t maxTransferSize, uint8_t irqPeriod) override;

    IDMA::State GetCounters() override;
    OpStatus SubmitRequest(uint64_t index, uint32_t bytesCount, DataTransferDirection dir, bool irq) override;

    OpStatus Wait() override;
    void BufferOwnership(uint16_t index, DataTransferDirection dir) override;

    std::vector<IDMA::Buffer> GetBuffers() const override;
    std::string GetName() const override;

  private:
    OpStatus Claim();
    void Release();
    OpStatus AllocateRing(uint32_t entryCount, uint32_t entrySize);
    void ReleaseRing();
    uint32_t DriverDirection() const;
    OpStatus EnableEvent(bool enable);

    uint32_t ReadReg(uint32_t offset) const;
    void WriteReg(uint32_t offset, uint32_t value);
    void PushDescriptor(const DMA_Buffer& entry, uint32_t size, bool irq);
    void Stop();

    std::shared_ptr<LimePCIe> port;
    uint32_t channel;
    DataTransferDirection dir;
    bool isInitialized;
    bool isClaimed;
    std::vector<DMA_Buffer> allocations; ///< what was allocated from the driver
    std::vector<DMA_Buffer> ring; ///< the buffers of the engine's descriptors, parts of the allocations

    void* csrMapping; ///< the page of the CSR window that holds the engine's registers
    size_t csrMappingSize;
    volatile uint32_t* regs; ///< the engine's register block
    uint32_t maxRingEntries; ///< the engine's descriptor table size
    uint32_t maxTransferSize;

    bool running;
    uint32_t loopEntries; ///< descriptors per engine loop, for the transfer counter
    uint32_t event; ///< the driver's event of the engine's interrupt
    bool eventEnabled;
    uint32_t lastIrqCount; ///< the interrupt count that Wait() has returned
};

} // namespace lime

#endif // LIME_LIMEPCIE_DMA_H

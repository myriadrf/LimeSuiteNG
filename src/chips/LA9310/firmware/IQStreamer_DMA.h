#ifndef LIME_IQStreamer_DMA_H
#define LIME_IQStreamer_DMA_H

#include <chrono>
#include <memory>
#include <mutex>

#include "limesuiteng/OpStatus.h"
#include "limesuiteng/config.h"

#include "comms/IDMA.h"

#include "chips/LA9310/MemoryWindow.h"
#include "chips/LA9310/vspa_ccsr.h"

#include "vspa_dma_hif.h"

namespace lime {

class LA9310_PCIe;
class PCIe_CSR_Access;
class DMA_Buffer;

class IQStreamer_DMA
{
  public:
    enum DMA_Dir { DMA_FROM_DEVICE, DMA_TO_DEVICE };

    struct State {
        uint32_t transfersCompleted;
    };

    IQStreamer_DMA(DMA_Dir dir,
        volatile vspa_dma_hif_t* dma_hif,
        volatile vspa_regs* csr,
        std::shared_ptr<LA9310_PCIe> pcie,
        volatile dma_tcd_fifo_t* output_blocks = nullptr);
    ~IQStreamer_DMA();

    OpStatus Enable(bool enabled, bool loop_table = false);
    State GetCounters();

    /// @brief Waits for the firmware's transfer done event.
    OpStatus Wait(std::chrono::milliseconds timeout = std::chrono::milliseconds(500));
    std::string GetName() const;

    OpStatus SubmitTransfer(DMA_Buffer buffer, size_t size, uint64_t timestamp, uint32_t flags);

    /// @brief Whether the firmware reports completed transfers output blocks.
    bool HasOutputBlocks() const { return output_blocks != nullptr; }
    /// @brief Reads the output block of a completed transfer.
    /// @param index Sequence number of the completed transfer, counted from the stream start.
    dma_tcd_t GetOutputBlock(uint32_t index) const;

  private:
    OpStatus htv_signal(uint32_t mask);
    volatile vspa_dma_hif_t* dma_hif;
    volatile dma_tcd_fifo_t* output_blocks;
    volatile vspa_regs* csr;
    std::shared_ptr<LA9310_PCIe> pcie;
    DMA_Dir dir;
    uint32_t htv_tcd_pending_flag_mask;
};

} // namespace lime

#endif
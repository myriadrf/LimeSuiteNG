#pragma once

#include <algorithm>
#include <cstddef>
#include <stdint.h>

namespace lime {

class DMA_Buffer
{
  public:
    DMA_Buffer()
        : host_va(nullptr)
        , host_bus(0)
        , ep_pa(0)
        , mem_size(0)
        , is_coherent(false)
        , sync_direction(0)
    {
    }

    /// @param host_bus Bus address of the memory, 64-bit also in 32-bit user space (the host may address more than 4 GiB).
    /// @param coherent The memory is uncached, the CPU and the device see the same contents without cache maintenance.
    /// @param direction The direction that the data moves in, for the cache maintenance (the driver's enum
    /// limepcie_dma_direction, 0: both).
    DMA_Buffer(void* host_va, uint64_t host_bus, size_t ep_pa, size_t size, bool coherent = false, uint32_t direction = 0)
        : host_va(host_va)
        , host_bus(host_bus)
        , ep_pa(ep_pa)
        , mem_size(size)
        , is_coherent(coherent)
        , sync_direction(direction)
    {
    }

    DMA_Buffer subspan(size_t offset, size_t size) const
    {
        if (offset > mem_size)
            return DMA_Buffer();
        size = std::min(size, mem_size - offset);

        return DMA_Buffer(va<uint8_t>() + offset, host_bus + offset, ep_pa + offset, size, is_coherent, sync_direction);
    }

    template<typename T> T* va() const { return reinterpret_cast<T*>(host_va); }

    uint64_t bus() const { return host_bus; }

    size_t endpoint_pa() const { return ep_pa; }

    size_t size() const { return mem_size; }

    bool coherent() const { return is_coherent; }

    uint32_t direction() const { return sync_direction; }

  private:
    void* host_va;
    uint64_t host_bus;
    size_t ep_pa;
    size_t mem_size;
    bool is_coherent;
    uint32_t sync_direction;
};

} // namespace lime
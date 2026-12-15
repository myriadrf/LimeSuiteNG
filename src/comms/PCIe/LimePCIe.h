#ifndef LIME_LIMEPCIE_H
#define LIME_LIMEPCIE_H

#include "limesuiteng/config.h"
#include "limesuiteng/OpStatus.h"
#include "comms/DMA_Buffer.h"

#include <chrono>
#include <cstdint>
#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <vector>
#include <string>

namespace lime {

class LimePCIeDMA;

/// @brief The limepcie module's dma-buf heaps that host DMA memory is allocated from (LIMEPCIE_DMA_HEAP_*).
enum class DMAPool : uint8_t {
    Cached, ///< Bulk data that the CPU processes, such as samples. Sync it with DMA_SyncForCPU() and DMA_SyncForDevice().
    Uncached, ///< Data that the device posts and the CPU polls, firmware staging. Needs no syncing.
};

/// @brief The direction that a DMA buffer's data moves in, a hint for the driver's cache maintenance.
enum class DMADirection : uint8_t {
    Bidirectional, ///< Both the CPU and the device write the buffer.
    ToDevice, ///< The CPU writes, the device reads.
    FromDevice, ///< The device writes, the CPU reads.
};

/// @brief A memory resource that the driver lets user space map (LIMEPCIE_IOCTL_RESOURCE_INFO).
struct PCIeResourceInfo {
    uint32_t index{ 0 };
    std::string name; ///< Short name, such as "bar0".
    uint64_t size{ 0 };
    uint64_t mmapOffset{ 0 };
    uint32_t flags{ 0 }; ///< LIMEPCIE_RESOURCE_FLAG_*
};

/// @brief A mapping of a memory resource.
struct mmaped_resource {
    void* vaddr{ nullptr };
    size_t size{ 0 };
};

class LimePCIe;

/// @brief The device interfaces that liblimesuiteng claims (LIMEPCIE_IOCTL_CLAIM). The numbers mean nothing to the
/// driver, every program that shares a device has to give them the same meaning. At most 16 (LIMEPCIE_CLAIM_MAX_INTERFACES).
enum class PCIeInterface : uint8_t {
    Control = 0, ///< Control transactions: LitePCIe control packets (LMS64C), LA9310 M4 host commands.
};

/// @brief 32 bit register accesses, done by the driver (LIMEPCIE_IOCTL_RESOURCE_RW), at a base offset in one of the
/// device's memory resources.
class LIME_API PCIe_CSR_Access
{
  public:
    /// @param port The device. It has to outlive this object.
    /// @param resource The driver's index of the memory resource (PCIeResourceInfo::index).
    /// @param base_offset The byte offset in the resource that the accesses' offsets are relative to.
    PCIe_CSR_Access(LimePCIe* port, uint32_t resource, size_t base_offset);
    OpStatus iowrite32(uint32_t value, size_t offset);
    uint32_t ioread32(size_t offset);

  private:
    LimePCIe* port;
    uint32_t resource;
    size_t base_offset;
};

/// @brief Class for communicating with a device node of the limepcie driver.
class LIME_API LimePCIe
{
  public:
    friend LimePCIeDMA;

    /// @brief How long a claim waits for an interface by default.
    static constexpr std::chrono::milliseconds DefaultClaimTimeout{ 3000 };
    /// @brief The number of interfaces that can be claimed (LIMEPCIE_CLAIM_MAX_INTERFACES).
    static constexpr size_t MaxInterfaces = 16;

    /// @brief Holds the claim of one of the device's interfaces (see Claim()) for its lifetime.
    class LIME_API InterfaceClaim
    {
      public:
        InterfaceClaim(LimePCIe& port, PCIeInterface interface, std::chrono::milliseconds timeout = DefaultClaimTimeout);
        ~InterfaceClaim();
        InterfaceClaim(const InterfaceClaim&) = delete;
        InterfaceClaim& operator=(const InterfaceClaim&) = delete;

        /// @brief The result of the claim, Success if it's held.
        OpStatus Status() const { return status; }
        explicit operator bool() const { return status == OpStatus::Success; }

      private:
        LimePCIe& port;
        PCIeInterface interface;
        OpStatus status;
    };

    /// @brief The limepcie driver backends (enum limepcie_backend_type).
    enum class Backend : uint32_t {
        Unknown = 0,
        LitePCIe = 1, ///< FPGA based boards with the LitePCIe core.
        LA9310 = 2, ///< LA9310 based boards.
    };

    /// @brief A device node of the limepcie driver and what sysfs tells about it, without opening it.
    struct DeviceNode {
        std::string path; ///< The device node, /dev/limepcie<N>.
        Backend backend{ Backend::Unknown }; ///< The backend that serves it (sysfs attribute "backend").
        uint16_t vendorId{ 0 }; ///< The PCI vendor ID of the device.
        uint16_t deviceId{ 0 }; ///< The PCI device ID of the device.
        uint8_t linkGeneration{ 0 }; ///< The PCIe generation of the link's current speed, 0 if unknown.
        uint8_t linkWidth{ 0 }; ///< The link's current number of lanes, 0 if unknown.
    };

    /// @brief Gets the device nodes (/dev/limepcie<N>) of the limepcie driver's devices served by the given backend.
    static std::vector<std::string> GetPCIeDeviceList(Backend backend);
    /// @brief Gets every device node of the limepcie driver, sorted by path, read from sysfs only.
    static std::vector<DeviceNode> GetDeviceNodes();
    /// @brief Looks up a single device node from sysfs only.
    /// @param path The node, either its path (/dev/limepcie<N>) or its bare name (limepcie<N>).
    /// @param node Receives the node's description, with path set to the full path.
    /// @return True if the limepcie driver has such a node.
    static bool GetDeviceNode(const std::string& path, DeviceNode& node);

    LimePCIe();
    virtual ~LimePCIe();

    /// @brief Opens the specified PCIe device for communications.
    /// @param deviceFilename The filename of the device to open.
    /// @param flags The flags to pass to `open()`.
    /// @return The status of the operation.
    virtual OpStatus Open(const std::filesystem::path& deviceFilename, uint32_t flags);

    /// @brief Closes this PCIe device.
    virtual void Close();

    /// @brief Checks if the communication to the device is open.
    /// @return True of can communicate to the device.
    bool IsOpen() const;

    /// @brief The backend that serves the open device.
    Backend GetBackend() const { return mBackend; }

    /// @brief The device's UARTs (/dev/limeuart<L>) in the order the device numbers them, found through sysfs.
    /// The driver exposes them only while the device node's sysfs attribute uart_enable is 1 (off by default).
    std::vector<std::string> GetUARTDevices() const;

    /// @brief The number of the device's memory resources that can be mapped.
    uint32_t GetResourceCount() const { return mResourceCount; }
    /// @brief Describes the memory resource of the given index.
    OpStatus GetResourceInfo(uint32_t index, PCIeResourceInfo& info) const;
    /// @brief Looks up a memory resource by its name, such as "bar0".
    /// @return NotSupported if the device has no such resource.
    OpStatus FindResource(const std::string& name, PCIeResourceInfo& info) const;
    /// @brief Maps the whole memory resource, readable and writable. Unmap it with UnmapResource().
    OpStatus MapResource(const PCIeResourceInfo& resource, mmaped_resource& mapping);
    static void UnmapResource(mmaped_resource& mapping);

    /// @brief A 32 bit write, done by the driver (LIMEPCIE_IOCTL_RESOURCE_RW), to a memory resource.
    /// @param resource The driver's index of the resource (PCIeResourceInfo::index).
    /// @param value The value to write.
    /// @param offset The byte offset in the resource, a multiple of 4.
    OpStatus iowrite32(uint32_t resource, uint32_t value, uint64_t offset);
    /// @brief A 32 bit read, done by the driver (LIMEPCIE_IOCTL_RESOURCE_RW), from a memory resource.
    /// @return The value read, 0xFFFFFFFF if the read failed (as a failed PCIe read).
    uint32_t ioread32(uint32_t resource, uint64_t offset);
    /// @brief Register accesses relative to base_offset in a memory resource, see PCIe_CSR_Access.
    std::shared_ptr<PCIe_CSR_Access> GetCSRAccess(uint32_t resource, size_t base_offset = 0)
    {
        return std::make_shared<PCIe_CSR_Access>(this, resource, base_offset);
    }

    /// @brief Claims one of the device's interfaces (LIMEPCIE_IOCTL_CLAIM), which serializes its use between every
    /// program, and every thread, that uses the device. the control command pipes hold PCIeInterface::Control while they run a command,
    /// hold it longer to make several transactions atomic. Claims nest, each successful one needs a Release().
    /// @param interface The interface to claim.
    /// @param timeout How long to wait while someone else holds the claim.
    /// @return Timeout if someone else held it for the whole time.
    OpStatus Claim(PCIeInterface interface, std::chrono::milliseconds timeout = DefaultClaimTimeout);
    /// @brief Releases a claim taken by Claim().
    void Release(PCIeInterface interface);

    /// @brief The number of events that the device can signal, 0 if none.
    uint32_t GetEventCount() const { return mEventCount; }
    /// @brief Enables (bit set in enableBits) or disables (bit clear) the events selected by mask, bit i is event i.
    /// The device signals an event only while it's enabled, WaitEvent() needs it enabled.
    OpStatus EnableEvents(uint32_t enableBits, uint32_t mask);
    /// @brief Waits for an enabled event. An event that happened since the previous wait for it returns at once.
    /// @param count If not null, receives the number of times the event has happened (it wraps around), on success
    /// and on timeout. The difference between two waits' counts is the number of events in between.
    OpStatus WaitEvent(uint32_t event, std::chrono::milliseconds timeout, uint32_t* count = nullptr);
    /// @brief Discards the pending events (bit i is event i), the next wait blocks until they happen again.
    OpStatus ClearEvents(uint32_t bits);
    /// @brief Makes the driver look up the device's event source, needed after its firmware is (re)loaded.
    OpStatus ReinitEvents();

    /// @brief Gets the name of the file used to communicate with the device.
    /// @return The name of the file used to communicate with the device.
    const std::filesystem::path& GetPathName() const { return mFilePath; };

    /// @brief Sets the path of the file to use to communicate with a device.
    /// @param filePath The new file to use for communications with a device.
    void SetPathName(const std::filesystem::path& filePath) { mFilePath = filePath; };

    virtual OpStatus UploadFirmware(const uint8_t* buffer, size_t size);

    /// @brief The largest buffer that AllocDMABuffer() is expected to provide. The heaps' limit depends on the host
    /// (its page size), AllocDMABuffer() returns NoMemory for a buffer that is too large.
    static constexpr size_t DMAMaxAllocHint = 4 * 1024 * 1024;

    /// @brief Allocates a physically contiguous buffer from one of the limepcie dma-buf heaps, maps it and makes the device reach it.
    /// LitePCIe devices: each buffer is a dma-buf of its own, attached to the device (LIMEPCIE_IOCTL_DMABUF_ATTACH).
    /// LA9310 devices: the device reaches host memory through a few outbound regions, so this port maps one larger
    /// dma-buf per heap into a free region (LA9310_IOCTL_OUTBOUND_MAP) and divides it into buffers, it takes another
    /// region when a buffer doesn't fit. The regions are released when the port is closed.
    /// @param size The requested size, rounded up to whole pages.
    /// @param buffer The allocated buffer.
    /// @param pool The heap to allocate from.
    /// @param direction The direction that the buffer's data moves in. Syncs of buffers that only one side writes are
    /// cheaper; the CPU's writes to a FromDevice buffer, and the device's writes to a ToDevice one, may be lost.
    /// @return NoMemory if the heap doesn't have the memory, or the device has no free outbound region (LA9310).
    OpStatus AllocDMABuffer(
        size_t size, DMA_Buffer& buffer, DMAPool pool = DMAPool::Cached, DMADirection direction = DMADirection::Bidirectional);
    /// @brief Frees a buffer returned by AllocDMABuffer(). The device must not use it any more.
    OpStatus FreeDMABuffer(const DMA_Buffer& buffer);

    /// @brief Makes the device's writes to the buffer visible to the CPU. Nothing to do for coherent buffers.
    /// The buffer can be a part (DMA_Buffer::subspan()) of an allocated one.
    OpStatus DMA_SyncForCPU(const DMA_Buffer& buffer);
    /// @brief Makes the CPU's writes to the buffer visible to the device. Nothing to do for coherent buffers.
    /// The buffer can be a part (DMA_Buffer::subspan()) of an allocated one.
    OpStatus DMA_SyncForDevice(const DMA_Buffer& buffer);

  protected:
    std::filesystem::path mFilePath;
    int mFileDescriptor;
    Backend mBackend;
    uint32_t mResourceCount;
    uint32_t mEventCount;

  private:
    /// @brief A dma-buf allocated from one of the heaps and mapped into this process.
    struct DMAHeapBuffer {
        int fd{ -1 };
        void* va{ nullptr };
        size_t size{ 0 };
        uint64_t bus{ 0 }; ///< Host bus address, LIMEPCIE_IOCTL_DMA_SYNC_*.
        uint64_t deviceAddress{ 0 }; ///< Where the device reaches it.
        bool coherent{ false };
    };
    /// @brief LA9310: a dma-buf mapped into an outbound region, divided into buffers.
    struct DMAArena {
        DMAHeapBuffer memory;
        DMAPool pool{ DMAPool::Cached };
        uint32_t region{ 0 };
        std::map<size_t, size_t> used; ///< offset -> size of the buffers given out
    };

    OpStatus AllocHeapBuffer(size_t size, DMAPool pool, DMAHeapBuffer& buffer);
    static void FreeHeapBuffer(DMAHeapBuffer& buffer);
    OpStatus CreateArena(size_t size, DMAPool pool, DMAArena& arena);
    OpStatus AllocFromArena(size_t size, DMAPool pool, uint32_t direction, DMA_Buffer& buffer);
    /// @brief Frees everything AllocDMABuffer() has allocated, the device must not use it any more.
    void FreeAllDMABuffers();

    std::mutex mDMAMutex; ///< Protects the members below.
    std::map<uint64_t, DMAHeapBuffer> mDMABuffers; ///< LitePCIe: attached dma-bufs by bus address.
    std::vector<DMAArena> mDMAArenas; ///< LA9310

    /// @brief Serialize the claims between the threads of this program, the driver's claim belongs to the file.
    std::array<std::recursive_timed_mutex, MaxInterfaces> mClaimMutex;
    std::array<int, MaxInterfaces> mClaimDepth; ///< Claim() nesting, protected by mClaimMutex.
};

} // namespace lime

#endif // LIME_LIMEPCIE_H

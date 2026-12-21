#include "comms/PCIe/LimePCIe.h"

#include "limesuiteng/Logger.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string_view>
#include <thread>

#ifdef __unix__
    #include <unistd.h>
    #include <fcntl.h>
    #include <poll.h>
    #include <sys/mman.h>
    #include <sys/ioctl.h>
    #if __has_include(<linux/dma-heap.h>)
        #include <linux/dma-heap.h>
    #else
// dma-heap user space ABI (Linux >= 5.6), for builds without the Linux UAPI headers (e.g. macOS)
struct dma_heap_allocation_data {
    uint64_t len;
    uint32_t fd;
    uint32_t fd_flags;
    uint64_t heap_flags;
};
        #define DMA_HEAP_IOC_MAGIC 'H'
        #define DMA_HEAP_IOCTL_ALLOC _IOWR(DMA_HEAP_IOC_MAGIC, 0x0, struct dma_heap_allocation_data)
    #endif
    #include "drivers/linux/limepcie/limepcie.h"
    #include "drivers/linux/limepcie/litepcie/litepcie_ioctl.h"
    #include "drivers/linux/limepcie/la9310/la9310_ioctl.h"
#endif

using namespace std;
using namespace lime;
using namespace std::literals::string_literals;

static const char* BackendName(LimePCIe::Backend backend)
{
    switch (backend)
    {
    case LimePCIe::Backend::LitePCIe:
        return "litepcie";
    case LimePCIe::Backend::LA9310:
        return "la9310";
    default:
        return "";
    }
}

static constexpr std::string_view sysfsClass = "/sys/class/limepcie";

static LimePCIe::Backend BackendFromName(const std::string& name)
{
    for (auto backend : { LimePCIe::Backend::LitePCIe, LimePCIe::Backend::LA9310 })
        if (name == BackendName(backend))
            return backend;
    return LimePCIe::Backend::Unknown;
}

// Reads a PCI ID attribute of the PCI device, such as "0x2058"
static uint16_t ReadPCIId(const std::filesystem::path& attribute)
{
    std::ifstream file(attribute);
    std::string text;
    if (!(file >> text))
        return 0;
    return static_cast<uint16_t>(std::strtoul(text.c_str(), nullptr, 16));
}

// Reads the PCIe generation from the link speed attribute, such as "8.0 GT/s PCIe", 0 if unknown
static uint8_t ReadLinkGeneration(const std::filesystem::path& attribute)
{
    std::ifstream file(attribute);
    double gtps = 0;
    if (!(file >> gtps))
        return 0;
    // The transfer rate per lane of each generation
    static constexpr std::array<double, 6> rates{ 2.5, 5.0, 8.0, 16.0, 32.0, 64.0 };
    for (size_t i = 0; i < rates.size(); ++i)
        if (std::abs(gtps - rates[i]) < 0.1)
            return static_cast<uint8_t>(i + 1);
    return 0;
}

// Reads the link width attribute, the number of lanes, 0 if unknown
static uint8_t ReadLinkWidth(const std::filesystem::path& attribute)
{
    std::ifstream file(attribute);
    unsigned width = 0;
    if (!(file >> width) || width > 32)
        return 0;
    return static_cast<uint8_t>(width);
}

// Reads the description of /sys/class/limepcie/<name>, false if the node does not exist
static bool ReadDeviceNode(const std::string& name, LimePCIe::DeviceNode& node)
{
    const std::filesystem::path sysfsNode = std::filesystem::path(sysfsClass) / name;
    std::ifstream backendAttribute(sysfsNode / "backend");
    std::string backendName;
    if (!(backendAttribute >> backendName))
        return false;
    node.path = "/dev/"s + name;
    node.backend = BackendFromName(backendName);
    // "device" links to the PCI device, the parent of the node
    node.vendorId = ReadPCIId(sysfsNode / "device" / "vendor");
    node.deviceId = ReadPCIId(sysfsNode / "device" / "device");
    node.linkGeneration = ReadLinkGeneration(sysfsNode / "device" / "current_link_speed");
    node.linkWidth = ReadLinkWidth(sysfsNode / "device" / "current_link_width");
    return true;
}

std::vector<LimePCIe::DeviceNode> LimePCIe::GetDeviceNodes()
{
    // Every device has a single node, /dev/limepcie<N>, its sysfs attribute "backend" tells which backend serves it
    std::vector<DeviceNode> nodes;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(sysfsClass, ec))
    {
        DeviceNode node;
        if (ReadDeviceNode(entry.path().filename().string(), node))
            nodes.push_back(node);
    }
    std::sort(nodes.begin(), nodes.end(), [](const DeviceNode& a, const DeviceNode& b) { return a.path < b.path; });
    return nodes;
}

bool LimePCIe::GetDeviceNode(const std::string& path, DeviceNode& node)
{
    const std::filesystem::path nodePath(path);
    const std::string name = nodePath.filename().string();
    // Accept /dev/limepcie<N> and limepcie<N>, nothing else names the node
    if (name.empty() || (nodePath != name && nodePath != "/dev/"s + name))
        return false;
    return ReadDeviceNode(name, node);
}

std::vector<std::string> LimePCIe::GetPCIeDeviceList(Backend backend)
{
    std::vector<std::string> devices;
    for (const DeviceNode& node : GetDeviceNodes())
        if (node.backend == backend)
            devices.push_back(node.path);
    return devices;
}

std::vector<std::string> LimePCIe::GetUARTDevices() const
{
    // /sys/class/tty/limeuart<L>/device is the UART's platform device, a child of the PCI device, the same one that
    // /sys/class/limepcie/limepcie<N>/device is
    std::vector<std::pair<int, std::string>> uarts;
    std::error_code ec;
    const auto pciDevice = std::filesystem::canonical("/sys/class/limepcie"s / mFilePath.filename() / "device", ec);
    if (ec)
        return {};
    for (const auto& entry : std::filesystem::directory_iterator("/sys/class/tty", ec))
    {
        const std::string name = entry.path().filename().string();
        if (name.rfind("limeuart", 0) != 0)
            continue;
        const auto parent = std::filesystem::canonical(entry.path() / "device", ec).parent_path();
        if (ec || parent != pciDevice)
            continue;
        // the lines are allocated in the order the device's UARTs are registered
        uarts.emplace_back(std::atoi(name.c_str() + std::strlen("limeuart")), "/dev/"s + name);
    }
    std::sort(uarts.begin(), uarts.end());
    std::vector<std::string> devices;
    for (const auto& uart : uarts)
        devices.push_back(uart.second);
    return devices;
}

LimePCIe::LimePCIe()
    : mFilePath()
    , mFileDescriptor(-1)
    , mBackend(Backend::Unknown)
    , mResourceCount(0)
    , mEventCount(0)
    , mClaimDepth{}
{
}

LimePCIe::~LimePCIe()
{
    Close();
}

static_assert(LimePCIe::MaxInterfaces == LIMEPCIE_CLAIM_MAX_INTERFACES);

OpStatus LimePCIe::Claim(PCIeInterface interface, std::chrono::milliseconds timeout)
{
    const uint32_t index = static_cast<uint32_t>(interface);
    if (index >= MaxInterfaces)
        return OpStatus::InvalidValue;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    // the other threads of this program first, the driver's claim belongs to the file that they share
    if (!mClaimMutex[index].try_lock_until(deadline))
        return ReportError(OpStatus::Timeout, "LimePCIe: %s: interface %u is in use by another thread", mFilePath.c_str(), index);
    if (mClaimDepth[index] == 0)
    {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        limepcie_claim req{};
        req.interface = index;
        req.claim = 1;
        req.timeout_ms = std::max<int64_t>(left.count(), 0);
        if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_CLAIM, &req) < 0)
        {
            const int err = errno;
            mClaimMutex[index].unlock();
            if (err == EBUSY || err == ETIMEDOUT)
                return ReportError(OpStatus::Timeout,
                    "LimePCIe: %s: interface %u is claimed by process %u",
                    mFilePath.c_str(),
                    index,
                    req.owner_pid);
            return ReportError(err == ENODEV ? OpStatus::NotConnected : OpStatus::IOFailure,
                "LimePCIe: %s: claim of interface %u errno(%i) %s",
                mFilePath.c_str(),
                index,
                err,
                strerror(err));
        }
    }
    ++mClaimDepth[index];
    return OpStatus::Success;
}

void LimePCIe::Release(PCIeInterface interface)
{
    const uint32_t index = static_cast<uint32_t>(interface);
    if (index >= MaxInterfaces)
        return;
    if (--mClaimDepth[index] == 0)
    {
        limepcie_claim req{};
        req.interface = index;
        req.claim = 0;
        if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_CLAIM, &req) < 0)
            lime::error("LimePCIe: %s: release of interface %u errno(%i) %s", mFilePath.c_str(), index, errno, strerror(errno));
    }
    mClaimMutex[index].unlock();
}

LimePCIe::InterfaceClaim::InterfaceClaim(LimePCIe& port, PCIeInterface interface, std::chrono::milliseconds timeout)
    : port(port)
    , interface(interface)
    , status(port.Claim(interface, timeout))
{
}

LimePCIe::InterfaceClaim::~InterfaceClaim()
{
    if (status == OpStatus::Success)
        port.Release(interface);
}

OpStatus LimePCIe::Open(const std::filesystem::path& deviceFilename, uint32_t flags)
{
    mFilePath = deviceFilename;
    // use O_RDWR for now, because MMAP PROT_WRITE implies PROT_READ and will fail if file is opened write only
    flags &= ~O_WRONLY;
    flags |= O_RDWR;
    mFileDescriptor = open(mFilePath.c_str(), flags);
    if (mFileDescriptor < 0)
    {
        lime::error("LimePCIe: Failed to open (%s), errno(%i) %s", mFilePath.c_str(), errno, strerror(errno));
        // TODO: convert errno to OpStatus
        return OpStatus::FileNotFound;
    }

    limepcie_device_info info{};
    const int ret = ioctl(mFileDescriptor, LIMEPCIE_IOCTL_GET_INFO, &info);
    const int err = errno;
    if (ret < 0 || info.api_version != LIMEPCIE_API_VERSION)
    {
        if (ret < 0 && err != ENOTTY)
            lime::error("LimePCIe: %s: device info errno(%i) %s", mFilePath.c_str(), err, strerror(err));
        else // ENOTTY: a driver that predates the interface version
            lime::error("LimePCIe: %s: the kernel driver's interface version (%u) is not the expected %u, update the limepcie "
                        "driver or this software",
                mFilePath.c_str(),
                info.api_version,
                LIMEPCIE_API_VERSION);
        close(mFileDescriptor);
        mFileDescriptor = -1;
        return OpStatus::NotSupported;
    }
    mBackend = static_cast<Backend>(info.backend);
    mResourceCount = info.resource_count;
    mEventCount = info.event_count;
    return OpStatus::Success;
}

bool LimePCIe::IsOpen() const
{
    return mFileDescriptor >= 0;
}

void LimePCIe::Close()
{
    FreeAllDMABuffers();
    if (mFileDescriptor >= 0)
        close(mFileDescriptor);
    mFileDescriptor = -1;
    mBackend = Backend::Unknown;
    mResourceCount = 0;
    mEventCount = 0;
}

OpStatus LimePCIe::GetResourceInfo(uint32_t index, PCIeResourceInfo& info) const
{
    limepcie_resource_info req{};
    req.index = index;
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_RESOURCE_INFO, &req) < 0)
        return ReportError(OpStatus::IOFailure, "LimePCIe: resource %u info errno(%i) %s", index, errno, strerror(errno));
    req.name[sizeof(req.name) - 1] = '\0';
    info.index = req.index;
    info.name = req.name;
    info.size = req.size;
    info.mmapOffset = req.mmap_offset;
    info.flags = req.flags;
    return OpStatus::Success;
}

OpStatus LimePCIe::FindResource(const std::string& name, PCIeResourceInfo& info) const
{
    for (uint32_t i = 0; i < mResourceCount; ++i)
    {
        OpStatus status = GetResourceInfo(i, info);
        if (status != OpStatus::Success)
            return status;
        if (info.name == name)
            return OpStatus::Success;
    }
    return OpStatus::NotSupported;
}

OpStatus LimePCIe::MapResource(const PCIeResourceInfo& resource, mmaped_resource& mapping)
{
    mapping = mmaped_resource();
    void* vaddr = mmap(nullptr, resource.size, PROT_READ | PROT_WRITE, MAP_SHARED, mFileDescriptor, resource.mmapOffset);
    if (vaddr == MAP_FAILED)
        return ReportError(OpStatus::IOFailure,
            "LimePCIe: mapping resource %s failed errno(%i) %s",
            resource.name.c_str(),
            errno,
            strerror(errno));
    mapping.vaddr = vaddr;
    mapping.size = resource.size;
    return OpStatus::Success;
}

void LimePCIe::UnmapResource(mmaped_resource& mapping)
{
    if (mapping.vaddr && mapping.size)
        munmap(mapping.vaddr, mapping.size);
    mapping = mmaped_resource();
}

OpStatus LimePCIe::EnableEvents(uint32_t enableBits, uint32_t mask)
{
    limepcie_event_mask req{};
    req.bits = enableBits;
    req.mask = mask;
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_EVENT_ENABLE, &req) < 0)
        return ReportError(
            OpStatus::Error, "LimePCIe: EnableEvents(0x%08X, 0x%08X) errno(%i) %s", enableBits, mask, errno, strerror(errno));
    return OpStatus::Success;
}

OpStatus LimePCIe::WaitEvent(uint32_t event, std::chrono::milliseconds timeout, uint32_t* count)
{
    limepcie_event_wait req{};
    req.event = event;
    req.timeout_ms = timeout.count();
    const int ret = ioctl(mFileDescriptor, LIMEPCIE_IOCTL_EVENT_WAIT, &req);
    const int err = errno;
    if (count && (ret == 0 || err == ETIMEDOUT))
        *count = req.count;
    if (ret < 0)
    {
        switch (err)
        {
        case ETIMEDOUT:
        case EINTR:
            return OpStatus::Timeout;
        case ECANCELED:
            return OpStatus::Aborted;
        case ENODEV:
            return OpStatus::NotConnected;
        default:
            return OpStatus::Error;
        }
    }
    return OpStatus::Success;
}

OpStatus LimePCIe::ClearEvents(uint32_t bits)
{
    limepcie_event_mask req{};
    req.bits = bits;
    req.mask = bits;
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_EVENT_CLEAR, &req) < 0)
        return ReportError(OpStatus::Error, "LimePCIe: ClearEvents errno(%i) %s", errno, strerror(errno));
    return OpStatus::Success;
}

OpStatus LimePCIe::ReinitEvents()
{
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_EVENT_REINIT) < 0)
        return ReportError(errno == ENODEV ? OpStatus::NotConnected : OpStatus::Error,
            "LimePCIe: ReinitEvents errno(%i) %s",
            errno,
            strerror(errno));
    return OpStatus::Success;
}

OpStatus LimePCIe::iowrite32(uint32_t resource, uint32_t value, uint64_t offset)
{
    limepcie_resource_rw op{};
    op.resource = resource;
    op.offset = offset;
    op.value = value;
    op.flags = LIMEPCIE_RESOURCE_RW_WRITE;
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_RESOURCE_RW, &op) < 0)
        return ReportError(OpStatus::IOFailure,
            "LimePCIe: write of resource %u offset 0x%08llX errno(%i) %s",
            resource,
            static_cast<unsigned long long>(offset),
            errno,
            strerror(errno));
    return OpStatus::Success;
}

uint32_t LimePCIe::ioread32(uint32_t resource, uint64_t offset)
{
    limepcie_resource_rw op{};
    op.resource = resource;
    op.offset = offset;
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_RESOURCE_RW, &op) < 0)
    {
        lime::error("LimePCIe: read of resource %u offset 0x%08llX errno(%i) %s",
            resource,
            static_cast<unsigned long long>(offset),
            errno,
            strerror(errno));
        return 0xFFFFFFFF;
    }
    return op.value;
}

PCIe_CSR_Access::PCIe_CSR_Access(LimePCIe* port, uint32_t resource, size_t base_offset)
    : port(port)
    , resource(resource)
    , base_offset(base_offset)
{
}

OpStatus PCIe_CSR_Access::iowrite32(uint32_t value, size_t offset)
{
    return port->iowrite32(resource, value, base_offset + offset);
}

uint32_t PCIe_CSR_Access::ioread32(size_t offset)
{
    return port->ioread32(resource, base_offset + offset);
}

OpStatus LimePCIe::UploadFirmware(const uint8_t* buffer, size_t size)
{
    return OpStatus::NotImplemented;
}

static uint32_t ToDriverDirection(DMADirection direction)
{
    switch (direction)
    {
    case DMADirection::ToDevice:
        return LIMEPCIE_DMA_TO_DEVICE;
    case DMADirection::FromDevice:
        return LIMEPCIE_DMA_FROM_DEVICE;
    default:
        return LIMEPCIE_DMA_BIDIRECTIONAL;
    }
}

static size_t PageAlign(size_t size)
{
    const size_t page = static_cast<size_t>(sysconf(_SC_PAGESIZE));
    return (size + page - 1) / page * page;
}

OpStatus LimePCIe::AllocHeapBuffer(size_t size, DMAPool pool, DMAHeapBuffer& buffer)
{
    const char* heapName = pool == DMAPool::Uncached ? LIMEPCIE_DMA_HEAP_UNCACHED : LIMEPCIE_DMA_HEAP_CACHED;
    const std::string heapPath = LIMEPCIE_DMA_HEAP_DIR ""s + heapName;
    const int heap = open(heapPath.c_str(), O_RDONLY | O_CLOEXEC);
    if (heap < 0)
        return ReportError(
            OpStatus::NotSupported, "LimePCIe: can't open %s, errno(%i) %s", heapPath.c_str(), errno, strerror(errno));

    dma_heap_allocation_data alloc{};
    alloc.len = PageAlign(size);
    alloc.fd_flags = O_RDWR | O_CLOEXEC;
    const int ret = ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &alloc);
    const int err = errno;
    close(heap);
    if (ret < 0)
    {
        // the heap has no room, or the buffer is larger than it can provide
        if (err == ENOMEM || err == EINVAL)
            return OpStatus::NoMemory;
        return ReportError(
            OpStatus::Error, "LimePCIe: %s: allocation of %zu bytes errno(%i) %s", heapPath.c_str(), size, err, strerror(err));
    }

    buffer = DMAHeapBuffer{};
    buffer.fd = static_cast<int>(alloc.fd);
    buffer.size = alloc.len;
    buffer.coherent = pool == DMAPool::Uncached;
    buffer.va = mmap(nullptr, buffer.size, PROT_READ | PROT_WRITE, MAP_SHARED, buffer.fd, 0);
    if (buffer.va == MAP_FAILED)
    {
        buffer.va = nullptr;
        lime::error("LimePCIe: dma-buf mmap failed errno(%i) %s", errno, strerror(errno));
        FreeHeapBuffer(buffer);
        return OpStatus::Error;
    }
    return OpStatus::Success;
}

void LimePCIe::FreeHeapBuffer(DMAHeapBuffer& buffer)
{
    if (buffer.va)
        munmap(buffer.va, buffer.size);
    if (buffer.fd >= 0)
        close(buffer.fd);
    buffer = DMAHeapBuffer{};
}

OpStatus LimePCIe::CreateArena(size_t size, DMAPool pool, DMAArena& arena)
{
    OpStatus status = AllocHeapBuffer(size, pool, arena.memory);
    if (status != OpStatus::Success)
        return status;
    arena.pool = pool;

    la9310_outbound_info info{};
    if (ioctl(mFileDescriptor, LA9310_IOCTL_OUTBOUND_INFO, &info) < 0 && errno != EINVAL)
    {
        FreeHeapBuffer(arena.memory);
        return ReportError(OpStatus::IOFailure, "LimePCIe: outbound region info errno(%i) %s", errno, strerror(errno));
    }

    // Any free region that is large enough, another process may take it first
    const uint32_t regionCount = info.region_count;
    for (uint32_t region = 0; region < regionCount; ++region)
    {
        info = la9310_outbound_info{};
        info.region = region;
        if (ioctl(mFileDescriptor, LA9310_IOCTL_OUTBOUND_INFO, &info) < 0)
            continue;
        if (!(info.flags & LA9310_OUTBOUND_FLAG_AVAILABLE) || (info.flags & LA9310_OUTBOUND_FLAG_MAPPED) ||
            info.max_size < arena.memory.size)
            continue;

        la9310_outbound_map map{};
        map.region = region;
        map.fd = arena.memory.fd;
        // the arena holds buffers of every direction, each one is synced in its own
        map.direction = LIMEPCIE_DMA_BIDIRECTIONAL;
        if (ioctl(mFileDescriptor, LA9310_IOCTL_OUTBOUND_MAP, &map) < 0)
        {
            if (errno == EBUSY)
                continue;
            const int err = errno;
            FreeHeapBuffer(arena.memory);
            return ReportError(OpStatus::IOFailure,
                "LimePCIe: %s: mapping %zu bytes into outbound region %u errno(%i) %s",
                mFilePath.c_str(),
                size,
                region,
                err,
                strerror(err));
        }
        arena.region = region;
        arena.memory.bus = map.host_bus;
        arena.memory.deviceAddress = map.device_addr;
        lime::debug("LimePCIe: %s: %zu bytes %s DMA memory in outbound region %u at 0x%08" PRIx64,
            mFilePath.c_str(),
            arena.memory.size,
            pool == DMAPool::Uncached ? "uncached" : "cached",
            region,
            map.device_addr);
        return OpStatus::Success;
    }

    FreeHeapBuffer(arena.memory);
    lime::error("LimePCIe: %s: no free outbound region for %zu bytes of DMA memory", mFilePath.c_str(), size);
    return OpStatus::NoMemory;
}

OpStatus LimePCIe::AllocFromArena(size_t size, DMAPool pool, uint32_t direction, DMA_Buffer& buffer)
{
    // the buffers of the old pools, a region holds one arena
    static constexpr size_t cachedArenaSize = 4 * 1024 * 1024;
    static constexpr size_t uncachedArenaSize = 2 * 1024 * 1024;

    size = PageAlign(size);
    auto fit = [size](const DMAArena& arena, size_t& offset) {
        // first fit between the buffers given out, they are kept sorted by offset
        offset = 0;
        for (const auto& [start, length] : arena.used)
        {
            if (start - offset >= size)
                return true;
            offset = start + length;
        }
        return arena.memory.size - offset >= size;
    };

    DMAArena* arena = nullptr;
    size_t offset = 0;
    for (DMAArena& candidate : mDMAArenas)
    {
        if (candidate.pool == pool && fit(candidate, offset))
        {
            arena = &candidate;
            break;
        }
    }
    if (!arena)
    {
        DMAArena created;
        const size_t arenaSize = std::max(size, pool == DMAPool::Uncached ? uncachedArenaSize : cachedArenaSize);
        OpStatus status = CreateArena(arenaSize, pool, created);
        // the heap may not provide the default size, a region can still take the buffer alone
        if (status == OpStatus::NoMemory && arenaSize > size)
            status = CreateArena(size, pool, created);
        if (status != OpStatus::Success)
            return status;
        mDMAArenas.push_back(std::move(created));
        arena = &mDMAArenas.back();
        offset = 0;
    }

    arena->used.emplace(offset, size);
    const DMAHeapBuffer& memory = arena->memory;
    buffer = DMA_Buffer(static_cast<uint8_t*>(memory.va) + offset,
        memory.bus + offset,
        memory.deviceAddress + offset,
        size,
        memory.coherent,
        direction);
    // the memory may have held another buffer, it starts out zeroed like the heap's
    std::memset(buffer.va<void>(), 0, size);
    return OpStatus::Success;
}

OpStatus LimePCIe::AllocDMABuffer(size_t size, DMA_Buffer& buffer, DMAPool pool, DMADirection direction)
{
    if (size == 0)
        return ReportError(OpStatus::InvalidValue, "LimePCIe: DMA buffer of 0 bytes");

    std::lock_guard<std::mutex> lock(mDMAMutex);
    const uint32_t driverDirection = ToDriverDirection(direction);
    if (mBackend == Backend::LA9310)
    {
        OpStatus status = AllocFromArena(size, pool, driverDirection, buffer);
        // The zeroes are written back whatever the buffer's direction, a FromDevice sync could drop them
        if (status == OpStatus::Success && !buffer.coherent())
            status = DMA_SyncForDevice(DMA_Buffer(buffer.va<void>(), buffer.bus(), buffer.endpoint_pa(), buffer.size()));
        return status;
    }

    DMAHeapBuffer memory;
    OpStatus status = AllocHeapBuffer(size, pool, memory);
    if (status != OpStatus::Success)
        return status;

    limepcie_dmabuf_attach attach{};
    attach.fd = memory.fd;
    attach.direction = driverDirection;
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_DMABUF_ATTACH, &attach) < 0)
    {
        const int err = errno;
        FreeHeapBuffer(memory);
        return ReportError(OpStatus::Error, "LimePCIe: dma-buf attach errno(%i) %s", err, strerror(err));
    }
    memory.bus = attach.host_bus;
    memory.deviceAddress = attach.host_bus;
    buffer = DMA_Buffer(memory.va, memory.bus, memory.deviceAddress, memory.size, memory.coherent, driverDirection);
    mDMABuffers.emplace(memory.bus, memory);
    return OpStatus::Success;
}

OpStatus LimePCIe::FreeDMABuffer(const DMA_Buffer& buffer)
{
    if (buffer.size() == 0)
        return OpStatus::Success;

    std::lock_guard<std::mutex> lock(mDMAMutex);
    for (auto it = mDMAArenas.begin(); it != mDMAArenas.end(); ++it)
    {
        DMAArena& arena = *it;
        if (buffer.bus() >= arena.memory.bus && buffer.bus() < arena.memory.bus + arena.memory.size)
        {
            if (arena.used.erase(buffer.bus() - arena.memory.bus) == 0)
                return ReportError(OpStatus::InvalidValue, "LimePCIe: free of an unknown DMA buffer");
            if (!arena.used.empty())
                return OpStatus::Success;

            // The outbound regions are few and every program that uses the device shares them: an empty arena gives
            // its region back, otherwise a program that has stopped streaming (limeGUI) keeps others from streaming.
            OpStatus status = OpStatus::Success;
            la9310_outbound_map unmap{};
            unmap.region = arena.region;
            if (mFileDescriptor >= 0 && ioctl(mFileDescriptor, LA9310_IOCTL_OUTBOUND_UNMAP, &unmap) < 0)
                status = ReportError(
                    OpStatus::Error, "LimePCIe: unmapping outbound region %u errno(%i) %s", arena.region, errno, strerror(errno));
            FreeHeapBuffer(arena.memory);
            mDMAArenas.erase(it);
            return status;
        }
    }

    auto it = mDMABuffers.find(buffer.bus());
    if (it == mDMABuffers.end())
        return ReportError(OpStatus::InvalidValue, "LimePCIe: free of an unknown DMA buffer");
    DMAHeapBuffer& memory = it->second;
    OpStatus status = OpStatus::Success;
    limepcie_dmabuf_attach detach{};
    detach.fd = memory.fd;
    if (mFileDescriptor >= 0 && ioctl(mFileDescriptor, LIMEPCIE_IOCTL_DMABUF_DETACH, &detach) < 0)
        status = ReportError(OpStatus::Error, "LimePCIe: dma-buf detach errno(%i) %s", errno, strerror(errno));
    FreeHeapBuffer(memory);
    mDMABuffers.erase(it);
    return status;
}

void LimePCIe::FreeAllDMABuffers()
{
    std::lock_guard<std::mutex> lock(mDMAMutex);
    for (DMAArena& arena : mDMAArenas)
    {
        la9310_outbound_map unmap{};
        unmap.region = arena.region;
        if (mFileDescriptor >= 0)
            ioctl(mFileDescriptor, LA9310_IOCTL_OUTBOUND_UNMAP, &unmap);
        FreeHeapBuffer(arena.memory);
    }
    mDMAArenas.clear();

    for (auto& [bus, memory] : mDMABuffers)
    {
        limepcie_dmabuf_attach detach{};
        detach.fd = memory.fd;
        if (mFileDescriptor >= 0)
            ioctl(mFileDescriptor, LIMEPCIE_IOCTL_DMABUF_DETACH, &detach);
        FreeHeapBuffer(memory);
    }
    mDMABuffers.clear();
}

OpStatus LimePCIe::DMA_SyncForCPU(const DMA_Buffer& buffer)
{
    if (buffer.coherent())
        return OpStatus::Success;

    limepcie_dma_range range{ buffer.bus(), buffer.size(), buffer.direction(), 0 };
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU, &range) < 0)
        return ReportError(OpStatus::Error, "LimePCIe: DMA sync for CPU errno(%i) %s", errno, strerror(errno));
    return OpStatus::Success;
}

OpStatus LimePCIe::DMA_SyncForDevice(const DMA_Buffer& buffer)
{
    if (buffer.coherent())
        return OpStatus::Success;

    limepcie_dma_range range{ buffer.bus(), buffer.size(), buffer.direction(), 0 };
    if (ioctl(mFileDescriptor, LIMEPCIE_IOCTL_DMA_SYNC_FOR_DEVICE, &range) < 0)
        return ReportError(OpStatus::Error, "LimePCIe: DMA sync for device errno(%i) %s", errno, strerror(errno));
    return OpStatus::Success;
}
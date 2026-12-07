#include <gtest/gtest.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "drivers/linux/limepcie/limepcie.h"
#include "drivers/linux/limepcie/la9310/la9310_ioctl.h"

// Exercises the limepcie dma-buf heaps (/dev/limepcie_dma_heap/) and the limepcie driver's dma-buf import on an LA9310 device: attaching,
// syncing and mapping into the iATU outbound regions. No firmware is needed. Other programs can use the device, but
// the outbound region tests need at least two free regions.

namespace {

enum class Heap { Cached, Uncached };

// The device node of the first LA9310 device of the limepcie driver, empty if there is none
std::string FindLA9310ControlNode()
{
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator("/sys/class/limepcie", ec))
    {
        std::ifstream attribute(entry.path() / "backend");
        std::string backend;
        if ((attribute >> backend) && backend == "la9310")
            return "/dev/" + entry.path().filename().string();
    }
    return {};
}

std::string HeapPath(Heap heap)
{
    return std::string(LIMEPCIE_DMA_HEAP_DIR) + (heap == Heap::Cached ? LIMEPCIE_DMA_HEAP_CACHED : LIMEPCIE_DMA_HEAP_UNCACHED);
}

std::string HeapName(const ::testing::TestParamInfo<Heap>& info)
{
    return info.param == Heap::Cached ? "Cached" : "Uncached";
}

class LA9310_DMAHeap : public ::testing::TestWithParam<Heap>
{
  protected:
    void SetUp() override
    {
        path = FindLA9310ControlNode();
        if (path.empty())
            GTEST_SKIP() << "No LimeSDR-Micro found";
        heap = open(HeapPath(GetParam()).c_str(), O_RDONLY | O_CLOEXEC);
        ASSERT_GE(heap, 0) << HeapPath(GetParam()) << ": " << strerror(errno);
        fd = open(path.c_str(), O_RDWR);
        ASSERT_GE(fd, 0) << strerror(errno);
        pageSize = sysconf(_SC_PAGESIZE);
    }

    void TearDown() override
    {
        for (int buffer : buffers)
            close(buffer);
        if (fd >= 0)
            close(fd);
        if (heap >= 0)
            close(heap);
    }

    // A dma-buf from the heap under test, closed by TearDown()
    int Alloc(size_t size)
    {
        dma_heap_allocation_data alloc{};
        alloc.len = size;
        alloc.fd_flags = O_RDWR | O_CLOEXEC;
        if (ioctl(heap, DMA_HEAP_IOCTL_ALLOC, &alloc) < 0)
            return -1;
        buffers.push_back(alloc.fd);
        return alloc.fd;
    }

    static int Attach(int fd, int buffer, limepcie_dmabuf_attach& attach, uint32_t direction = LIMEPCIE_DMA_BIDIRECTIONAL)
    {
        attach = limepcie_dmabuf_attach{};
        attach.fd = buffer;
        attach.direction = direction;
        return ioctl(fd, LIMEPCIE_IOCTL_DMABUF_ATTACH, &attach);
    }

    static int Detach(int fd, int buffer)
    {
        limepcie_dmabuf_attach detach{};
        detach.fd = buffer;
        return ioctl(fd, LIMEPCIE_IOCTL_DMABUF_DETACH, &detach);
    }

    static int Sync(int fd, uint64_t host_bus, uint64_t size, bool forCPU, uint32_t direction = LIMEPCIE_DMA_BIDIRECTIONAL)
    {
        limepcie_dma_range range{ host_bus, size, direction, 0 };
        return ioctl(fd, forCPU ? LIMEPCIE_IOCTL_DMA_SYNC_FOR_CPU : LIMEPCIE_IOCTL_DMA_SYNC_FOR_DEVICE, &range);
    }

    static int Info(int fd, uint32_t region, la9310_outbound_info& info)
    {
        info = la9310_outbound_info{};
        info.region = region;
        return ioctl(fd, LA9310_IOCTL_OUTBOUND_INFO, &info);
    }

    static int Map(int fd, uint32_t region, int buffer, la9310_outbound_map& map)
    {
        map = la9310_outbound_map{};
        map.region = region;
        map.fd = buffer;
        map.direction = LIMEPCIE_DMA_BIDIRECTIONAL;
        return ioctl(fd, LA9310_IOCTL_OUTBOUND_MAP, &map);
    }

    static int Unmap(int fd, uint32_t region)
    {
        la9310_outbound_map unmap{};
        unmap.region = region;
        return ioctl(fd, LA9310_IOCTL_OUTBOUND_UNMAP, &unmap);
    }

    // The regions that user space can map into and nobody has mapped
    std::vector<uint32_t> FreeRegions(size_t size)
    {
        std::vector<uint32_t> regions;
        la9310_outbound_info info;
        if (Info(fd, 0, info) != 0)
            return regions;
        const uint32_t count = info.region_count;
        for (uint32_t r = 0; r < count; ++r)
        {
            if (Info(fd, r, info) == 0 && (info.flags & LA9310_OUTBOUND_FLAG_AVAILABLE) &&
                !(info.flags & LA9310_OUTBOUND_FLAG_MAPPED) && info.max_size >= size)
                regions.push_back(r);
        }
        return regions;
    }

    std::string path;
    int heap{ -1 };
    int fd{ -1 };
    size_t pageSize{ 0 };
    std::vector<int> buffers;
};

TEST_P(LA9310_DMAHeap, AllocationIsMappableAndZeroed)
{
    const int buffer = Alloc(3 * pageSize + 1);
    ASSERT_GE(buffer, 0) << strerror(errno);
    const size_t size = 4 * pageSize;

    auto* va = static_cast<uint8_t*>(mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, buffer, 0));
    ASSERT_NE(va, MAP_FAILED) << strerror(errno);
    for (size_t i = 0; i < size; ++i)
        ASSERT_EQ(va[i], 0) << "at " << i;
    std::memset(va, 0x5A, size);
    EXPECT_EQ(munmap(va, size), 0);

    // a private mapping would be a copy the device doesn't see
    EXPECT_EQ(mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE, buffer, 0), MAP_FAILED);
    // not past the end
    EXPECT_EQ(mmap(nullptr, size + pageSize, PROT_READ, MAP_SHARED, buffer, 0), MAP_FAILED);
}

TEST_P(LA9310_DMAHeap, OversizedAllocationFails)
{
    EXPECT_LT(Alloc(size_t(1) << 31), 0);
}

TEST_P(LA9310_DMAHeap, AttachIsContiguousAndDetachable)
{
    const int buffer = Alloc(16 * pageSize);
    ASSERT_GE(buffer, 0) << strerror(errno);

    limepcie_dmabuf_attach attach;
    ASSERT_EQ(Attach(fd, buffer, attach), 0) << strerror(errno);
    EXPECT_EQ(attach.size, 16 * pageSize);
    EXPECT_EQ(attach.host_bus % pageSize, 0u);

    // once per file
    limepcie_dmabuf_attach again;
    EXPECT_NE(Attach(fd, buffer, again), 0);
    EXPECT_EQ(errno, EEXIST);

    EXPECT_EQ(Detach(fd, buffer), 0) << strerror(errno);
    EXPECT_NE(Detach(fd, buffer), 0);
    EXPECT_EQ(errno, ENOENT);
}

TEST_P(LA9310_DMAHeap, AttachRejectsInvalidInput)
{
    const int buffer = Alloc(pageSize);
    ASSERT_GE(buffer, 0) << strerror(errno);

    limepcie_dmabuf_attach attach;
    EXPECT_NE(Attach(fd, buffer, attach, 7), 0);
    EXPECT_EQ(errno, EINVAL);

    attach = limepcie_dmabuf_attach{};
    attach.fd = buffer;
    attach.reserved[1] = 1;
    EXPECT_NE(ioctl(fd, LIMEPCIE_IOCTL_DMABUF_ATTACH, &attach), 0);
    EXPECT_EQ(errno, EINVAL);

    // not a dma-buf
    EXPECT_NE(Attach(fd, fd, attach), 0);
    EXPECT_NE(Attach(fd, -1, attach), 0);
    EXPECT_EQ(errno, EBADF);
}

TEST_P(LA9310_DMAHeap, SyncOnlyWithinAttachedBuffers)
{
    const int buffer = Alloc(4 * pageSize);
    ASSERT_GE(buffer, 0) << strerror(errno);
    limepcie_dmabuf_attach attach;
    ASSERT_EQ(Attach(fd, buffer, attach), 0) << strerror(errno);

    EXPECT_EQ(Sync(fd, attach.host_bus, attach.size, true), 0) << strerror(errno);
    EXPECT_EQ(Sync(fd, attach.host_bus + 100, 50, false, LIMEPCIE_DMA_TO_DEVICE), 0) << strerror(errno);
    EXPECT_EQ(Sync(fd, attach.host_bus + pageSize, pageSize, true, LIMEPCIE_DMA_FROM_DEVICE), 0) << strerror(errno);

    EXPECT_NE(Sync(fd, attach.host_bus, attach.size + 1, true), 0);
    EXPECT_NE(Sync(fd, attach.host_bus, 0, true), 0);
    EXPECT_NE(Sync(fd, attach.host_bus, 1, true, 9), 0);

    // another file hasn't attached it
    const int other = open(path.c_str(), O_RDWR);
    ASSERT_GE(other, 0);
    EXPECT_NE(Sync(other, attach.host_bus, pageSize, true), 0);
    close(other);

    ASSERT_EQ(Detach(fd, buffer), 0);
    EXPECT_NE(Sync(fd, attach.host_bus, pageSize, true), 0);
}

TEST_P(LA9310_DMAHeap, OutboundRegionsDescribeTheAddressSpace)
{
    la9310_outbound_info info;
    ASSERT_EQ(Info(fd, 0, info), 0) << strerror(errno);
    const uint32_t count = info.region_count;
    ASSERT_GT(count, 1u);
    ASSERT_LE(count, uint32_t(LA9310_OUTBOUND_REGION_MAX));

    unsigned driverRegions = 0;
    std::vector<std::pair<uint64_t, uint64_t>> ranges;
    for (uint32_t r = 0; r < count; ++r)
    {
        ASSERT_EQ(Info(fd, r, info), 0) << strerror(errno);
        if (info.flags & LA9310_OUTBOUND_FLAG_DRIVER)
        {
            ++driverRegions;
            EXPECT_FALSE(info.flags & LA9310_OUTBOUND_FLAG_AVAILABLE);
            continue;
        }
        if (!(info.flags & LA9310_OUTBOUND_FLAG_AVAILABLE))
            continue;
        EXPECT_GE(info.device_addr, 0xA0000000u);
        EXPECT_LE(info.device_addr + info.max_size, 0xE0000000u);
        EXPECT_GT(info.max_size, 0u);
        for (const auto& [start, end] : ranges)
            EXPECT_TRUE(info.device_addr >= end || info.device_addr + info.max_size <= start) << "region " << r << " overlaps";
        ranges.emplace_back(info.device_addr, info.device_addr + info.max_size);
    }
    EXPECT_EQ(driverRegions, 1u); // MSI
    EXPECT_FALSE(ranges.empty());

    EXPECT_NE(Info(fd, count, info), 0);
    EXPECT_EQ(errno, EINVAL);
    EXPECT_EQ(info.region_count, count);
}

TEST_P(LA9310_DMAHeap, MapIntoOutboundRegion)
{
    const size_t size = 64 * pageSize;
    const std::vector<uint32_t> regions = FreeRegions(size);
    if (regions.size() < 2)
        GTEST_SKIP() << "needs two free outbound regions";
    const uint32_t region = regions[0];

    const int buffer = Alloc(size);
    ASSERT_GE(buffer, 0) << strerror(errno);
    la9310_outbound_map map;
    ASSERT_EQ(Map(fd, region, buffer, map), 0) << strerror(errno);
    EXPECT_EQ(map.size, size);

    la9310_outbound_info info;
    ASSERT_EQ(Info(fd, region, info), 0);
    EXPECT_TRUE(info.flags & LA9310_OUTBOUND_FLAG_MAPPED);
    EXPECT_EQ(info.device_addr, map.device_addr);
    EXPECT_EQ(info.size, size);
    EXPECT_EQ(info.owner_pid, uint32_t(getpid()));

    // the mapped buffer is attached: syncs work, a second attach with another direction doesn't
    EXPECT_EQ(Sync(fd, map.host_bus, size, true), 0) << strerror(errno);
    limepcie_dmabuf_attach attach;
    EXPECT_NE(Attach(fd, buffer, attach, LIMEPCIE_DMA_TO_DEVICE), 0);
    EXPECT_EQ(errno, EEXIST);

    // taken, also for other files
    const int other = open(path.c_str(), O_RDWR);
    ASSERT_GE(other, 0);
    const int buffer2 = Alloc(pageSize);
    ASSERT_GE(buffer2, 0);
    la9310_outbound_map map2;
    EXPECT_NE(Map(other, region, buffer2, map2), 0);
    EXPECT_EQ(errno, EBUSY);
    EXPECT_NE(Unmap(other, region), 0);
    EXPECT_EQ(errno, EPERM);
    close(other);

    // unmapping detaches it
    EXPECT_EQ(Unmap(fd, region), 0) << strerror(errno);
    ASSERT_EQ(Info(fd, region, info), 0);
    EXPECT_FALSE(info.flags & LA9310_OUTBOUND_FLAG_MAPPED);
    EXPECT_NE(Sync(fd, map.host_bus, size, true), 0);
}

TEST_P(LA9310_DMAHeap, MapRejectsUnavailableRegionsAndInvalidInput)
{
    la9310_outbound_info info;
    ASSERT_EQ(Info(fd, 0, info), 0);
    const uint32_t count = info.region_count;

    const int buffer = Alloc(pageSize);
    ASSERT_GE(buffer, 0) << strerror(errno);
    la9310_outbound_map map;
    for (uint32_t r = 0; r < count; ++r)
    {
        ASSERT_EQ(Info(fd, r, info), 0);
        if (info.flags & LA9310_OUTBOUND_FLAG_DRIVER)
        {
            EXPECT_NE(Map(fd, r, buffer, map), 0);
            EXPECT_EQ(errno, EPERM);
        }
    }
    EXPECT_NE(Map(fd, count, buffer, map), 0);
    EXPECT_EQ(errno, EINVAL);
    EXPECT_NE(Unmap(fd, count), 0);
    EXPECT_EQ(errno, EINVAL);

    const std::vector<uint32_t> regions = FreeRegions(pageSize);
    if (regions.empty())
        GTEST_SKIP() << "no free outbound region";
    map = la9310_outbound_map{};
    map.region = regions[0];
    map.fd = buffer;
    map.flags = 1;
    EXPECT_NE(ioctl(fd, LA9310_IOCTL_OUTBOUND_MAP, &map), 0);
    EXPECT_EQ(errno, EINVAL);
    EXPECT_NE(Unmap(fd, regions[0]), 0);
    EXPECT_EQ(errno, EPERM);
}

TEST_P(LA9310_DMAHeap, ClosingTheFileReleasesItsRegions)
{
    const std::vector<uint32_t> regions = FreeRegions(pageSize);
    if (regions.empty())
        GTEST_SKIP() << "no free outbound region";

    const int other = open(path.c_str(), O_RDWR);
    ASSERT_GE(other, 0);
    const int buffer = Alloc(pageSize);
    ASSERT_GE(buffer, 0);
    la9310_outbound_map map;
    ASSERT_EQ(Map(other, regions[0], buffer, map), 0) << strerror(errno);
    close(other);

    la9310_outbound_info info;
    ASSERT_EQ(Info(fd, regions[0], info), 0);
    EXPECT_FALSE(info.flags & LA9310_OUTBOUND_FLAG_MAPPED);
    EXPECT_EQ(info.owner_pid, 0u);
}

TEST_P(LA9310_DMAHeap, CachedSyncThroughTheDmaBuf)
{
    const int buffer = Alloc(pageSize);
    ASSERT_GE(buffer, 0) << strerror(errno);
    limepcie_dmabuf_attach attach;
    ASSERT_EQ(Attach(fd, buffer, attach), 0) << strerror(errno);

    dma_buf_sync sync{};
    sync.flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_RW;
    EXPECT_EQ(ioctl(buffer, DMA_BUF_IOCTL_SYNC, &sync), 0) << strerror(errno);
    sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_RW;
    EXPECT_EQ(ioctl(buffer, DMA_BUF_IOCTL_SYNC, &sync), 0) << strerror(errno);
}

INSTANTIATE_TEST_SUITE_P(Heaps, LA9310_DMAHeap, ::testing::Values(Heap::Cached, Heap::Uncached), HeapName);

} // namespace

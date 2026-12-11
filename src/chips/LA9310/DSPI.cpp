#include "DSPI.h"

#include <chrono>

#include "comms/PCIe/LA9310_PCIe.h"
#include "limesuiteng/Logger.h"

using namespace lime;

namespace {

// CCSR (BAR0) offset of DSPI1
constexpr uint32_t DSPI_offset = 0x2100000;
constexpr uint32_t DSPI_size = 0x200;

// Registers, as la9310/fsl_dspi.h in the M4 firmware
constexpr uint32_t MCR = 0x00;
constexpr uint32_t CTAR0 = 0x0C;
constexpr uint32_t SR = 0x2C;
constexpr uint32_t RSER = 0x30;
constexpr uint32_t PUSHR = 0x34;
constexpr uint32_t POPR = 0x38;
constexpr uint32_t CTARE0 = 0x11C;

constexpr uint32_t MCR_MSTR = 0x80000000;
constexpr uint32_t MCR_XSPI = 0x00000008;
constexpr uint32_t MCR_CTXF = 0x00000800;
constexpr uint32_t MCR_CRXF = 0x00000400;
constexpr uint32_t MCR_HALT = 0x00000001;
constexpr uint32_t MCR_PCSIS(uint32_t mask)
{
    return (mask & 0xF) << 16;
}

constexpr uint32_t CTAR_TRSZ(uint32_t x)
{
    return (x & 0xF) << 27;
}
constexpr uint32_t CTAR_PBR(uint32_t x)
{
    return (x & 0x3) << 16;
}
constexpr uint32_t CTAR_BR(uint32_t x)
{
    return x & 0xF;
}
constexpr uint32_t CTARE_TRSZ = 1 << 16; // frame size bit 4: with CTAR TRSZ 15, 32 bit frames
constexpr uint32_t CTARE_DTCP(uint32_t x)
{
    return x & 0x7FF;
}

constexpr uint32_t SR_TCF = 0x80000000;
constexpr uint32_t SR_TXRXS = 0x40000000;
constexpr uint32_t SR_EOQF = 0x10000000;
constexpr uint32_t SR_TFUF = 0x08000000;
constexpr uint32_t SR_TFFF = 0x02000000;
constexpr uint32_t SR_CTCF = 0x00800000;
constexpr uint32_t SR_SPEF = 0x00200000;
constexpr uint32_t SR_RFOF = 0x00080000;
constexpr uint32_t SR_TFIWF = 0x00040000;
constexpr uint32_t SR_RFDF = 0x00020000;
constexpr uint32_t SR_FLAGS = SR_TCF | SR_EOQF | SR_TFUF | SR_TFFF | SR_CTCF | SR_SPEF | SR_RFOF | SR_TFIWF | SR_RFDF;
constexpr uint32_t SR_TXCTR(uint32_t sr)
{
    return (sr >> 12) & 0xF;
}
constexpr uint32_t SR_RXCTR(uint32_t sr)
{
    return (sr >> 4) & 0xF;
}

constexpr uint32_t PUSHR_CS0 = 1 << 16;
constexpr uint32_t TX_FIFO_SIZE = 4;

constexpr auto TRANSFER_TIMEOUT = std::chrono::milliseconds(10);

constexpr uint32_t prescalers[] = { 2, 3, 5, 7 };
constexpr uint32_t scalers[] = { 2, 4, 6, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768 };

// The CTAR baud rate fields for the highest SCK that is at most sckHz, as the M4 firmware's lDspiHzToBaud()
uint32_t BaudRateFields(uint32_t inputClockHz, uint32_t sckHz)
{
    const uint64_t scaleNeeded = (static_cast<uint64_t>(inputClockHz) + sckHz - 1) / sckHz;
    uint64_t bestScale = UINT64_MAX;
    uint32_t best = CTAR_PBR(3) | CTAR_BR(15); // the slowest
    for (uint32_t br = 0; br < std::size(scalers); ++br)
        for (uint32_t pbr = 0; pbr < std::size(prescalers); ++pbr)
        {
            const uint64_t scale = static_cast<uint64_t>(scalers[br]) * prescalers[pbr];
            if (scale >= scaleNeeded && scale < bestScale)
            {
                bestScale = scale;
                best = CTAR_PBR(pbr) | CTAR_BR(br);
            }
        }
    return best;
}

} // namespace

LA9310_DSPI::LA9310_DSPI(std::shared_ptr<LA9310_PCIe> port, uint32_t inputClockHz, uint32_t sckHz)
    : port(port)
    , regs(nullptr)
    , status(OpStatus::NotConnected)
    , savedMCR(0)
    , savedCTAR0(0)
    , savedCTARE0(0)
    , savedRSER(0)
{
    const mmaped_resource bar0 = port->GetBar(LA9310_BAR0);
    if (!bar0.vaddr || bar0.size < DSPI_offset + DSPI_size || sckHz == 0)
        return;
    regs = static_cast<volatile uint8_t*>(bar0.vaddr) + DSPI_offset;

    savedMCR = Read(MCR);
    savedCTAR0 = Read(CTAR0);
    savedCTARE0 = Read(CTARE0);
    savedRSER = Read(RSER);

    // Master, chip select 0 inactive high, extended SPI (32 bit frames), FIFOs enabled and flushed, halted while set up
    const uint32_t mcr = MCR_MSTR | MCR_PCSIS(1 << 0) | MCR_XSPI;
    Write(MCR, mcr | MCR_HALT | MCR_CTXF | MCR_CRXF);
    Write(CTAR0, CTAR_TRSZ(0xF) | BaudRateFields(inputClockHz, sckHz)); // SPI mode 0, MSB first
    Write(CTARE0, CTARE_TRSZ | CTARE_DTCP(1));
    Write(SR, SR_FLAGS);
    Write(RSER, 0);
    Write(MCR, mcr);

    for (int retry = 0; retry < 10; ++retry)
    {
        if (Read(SR) & SR_TXRXS)
        {
            status = OpStatus::Success;
            return;
        }
    }
    lime::debug("LA9310 DSPI not ready, SR %08X", Read(SR));
    status = OpStatus::IOFailure;
}

LA9310_DSPI::~LA9310_DSPI()
{
    if (!regs)
        return;
    Write(MCR, (savedMCR | MCR_HALT | MCR_CTXF | MCR_CRXF));
    Write(CTAR0, savedCTAR0);
    Write(CTARE0, savedCTARE0);
    Write(RSER, savedRSER);
    Write(SR, SR_FLAGS);
    Write(MCR, savedMCR & ~(MCR_CTXF | MCR_CRXF));
}

uint32_t LA9310_DSPI::Read(uint32_t offset) const
{
    return *reinterpret_cast<const volatile uint32_t*>(regs + offset);
}

void LA9310_DSPI::Write(uint32_t offset, uint32_t value)
{
    *reinterpret_cast<volatile uint32_t*>(regs + offset) = value;
}

void LA9310_DSPI::FlushFIFOs()
{
    const uint32_t mcr = Read(MCR);
    Write(MCR, mcr | MCR_HALT);
    Write(MCR, mcr | MCR_HALT | MCR_CTXF | MCR_CRXF);
    Write(MCR, mcr & ~MCR_HALT);
}

OpStatus LA9310_DSPI::Transact(const uint32_t* MOSI, uint32_t* MISO, uint32_t count)
{
    if (status != OpStatus::Success)
        return status;

    uint32_t sr = Read(SR);
    if (SR_TXCTR(sr) != 0 || SR_RXCTR(sr) != 0)
        FlushFIFOs();

    // As the M4 firmware's lms7002m_spi_frames(): a 32 bit frame takes two TX FIFO entries, bits 15:0 first,
    // and gives one RX entry; at most two frames in flight
    uint32_t sent = 0;
    uint32_t received = 0;
    auto deadline = std::chrono::steady_clock::now() + TRANSFER_TIMEOUT;
    while (received < count)
    {
        sr = Read(SR);
        if (SR_RXCTR(sr) != 0)
        {
            const uint32_t rx = Read(POPR);
            if (MISO)
                MISO[received] = rx & 0xFFFF;
            ++received;
            deadline = std::chrono::steady_clock::now() + TRANSFER_TIMEOUT;
        }
        else if (sent < count && sent - received < 2 && SR_TXCTR(sr) <= TX_FIFO_SIZE - 2)
        {
            const uint32_t frame = MOSI[sent];
            Write(PUSHR, PUSHR_CS0 | (frame & 0xFFFF));
            Write(PUSHR, PUSHR_CS0 | (frame >> 16));
            ++sent;
            deadline = std::chrono::steady_clock::now() + TRANSFER_TIMEOUT;
        }
        else if (std::chrono::steady_clock::now() > deadline)
        {
            lime::debug("LA9310 DSPI timeout, %u/%u frames, SR %08X", received, count, sr);
            FlushFIFOs();
            return OpStatus::Timeout;
        }
    }
    Write(SR, SR_TCF | SR_EOQF | SR_RFDF);
    return OpStatus::Success;
}

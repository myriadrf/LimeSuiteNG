#ifndef LIME_LA9310_DSPI_H
#define LIME_LA9310_DSPI_H

#include <cstdint>
#include <memory>

#include "comms/SPI/ISPI.h"

namespace lime {

class LA9310_PCIe;

/// @brief The LA9310's DSPI controller, driven by the host through the mapped CCSR (BAR0), for when no M4 firmware
/// runs. The LMS7002M is on chip select 0, its frames are 32 bits: bit 31 set for a write, address in bits 30:16,
/// data in bits 15:0 (as the M4 firmware's lms7002m_spi_frames()).
///
/// The controller is set up as the M4 firmware's DspiInit() does, the registers it changes are restored when the
/// object is destroyed. The caller has to make sure that no M4 firmware uses the controller meanwhile: RCW is not
/// complete yet (LA9310::IsRCWComplete(), a firmware completes it), and the PCIeInterface::Control claim is held,
/// so that no firmware gets loaded.
class LA9310_DSPI : public ISPI
{
  public:
    /// @param port The device, BAR0 has to be mapped.
    /// @param inputClockHz The DSPI input clock (half of the platform clock). When it isn't known, the largest
    /// one gives an SCK that is at most sckHz.
    /// @param sckHz The highest SCK frequency to use.
    LA9310_DSPI(std::shared_ptr<LA9310_PCIe> port, uint32_t inputClockHz, uint32_t sckHz);
    ~LA9310_DSPI() override;
    LA9310_DSPI(const LA9310_DSPI&) = delete;
    LA9310_DSPI& operator=(const LA9310_DSPI&) = delete;

    /// @brief Whether the controller got ready after the setup.
    OpStatus Status() const { return status; }

    /// @brief Transfers 32 bit frames on chip select 0. MISO receives the low 16 bits of every frame's response.
    /// @return Timeout if the controller stops making progress.
    OpStatus Transact(const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override;

  private:
    uint32_t Read(uint32_t offset) const;
    void Write(uint32_t offset, uint32_t value);
    void FlushFIFOs();

    std::shared_ptr<LA9310_PCIe> port;
    volatile uint8_t* regs;
    OpStatus status;

    // Saved registers, restored by the destructor
    uint32_t savedMCR;
    uint32_t savedCTAR0;
    uint32_t savedCTARE0;
    uint32_t savedRSER;
};

} // namespace lime

#endif // LIME_LA9310_DSPI_H

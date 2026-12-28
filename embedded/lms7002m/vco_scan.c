// VCO characterization helpers: comparator response of every CSW code at a given VCO frequency.
// Used by host side tools (limeVCOcal) to build CSW prediction models, not needed for normal operation.

#include "limesuiteng/embedded/lms7002m/lms7002m.h"

#include "csr_data.h"
#include "lms7002m_context.h"
#include "privates.h"
#include "spi.h"
#include "spi_batch.h"

#ifdef __KERNEL__
    #include <linux/stddef.h>
#else
    #include <stddef.h>
#endif

lime_Result lms7002m_scan_sx_vco_csw_range(lms7002m_context* self,
    bool isTx,
    uint8_t sel_vco,
    uint64_t vco_freq_hz,
    uint8_t csw_first,
    uint8_t csw_last,
    uint8_t* cmphl,
    uint16_t settle_us)
{
    if (sel_vco > 2 || cmphl == NULL || csw_first > csw_last)
        return lime_Result_InvalidValue;

    const uint32_t refClk_Hz = lms7002m_get_reference_clock(self);
    if (refClk_Hz == 0)
        return lime_Result_Error;

    enum lms7002m_channel savedChannel =
        lms7002m_set_active_channel_readback(self, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);

    // dividers, SEL_VCO and the first code in single transaction
    spi_batch_t batch;
    spi_batch_init(&batch);
    spi_batch_modify_csr(&batch, LMS7002M_PD_VCO, 0);
    spi_batch_modify_csr(&batch, LMS7002M_PD_VCO_COMP, 0);
    lms7002m_sx_batch_vco_frequency(&batch, vco_freq_hz << 20, refClk_Hz, 0);
    spi_batch_modify_csr(&batch, LMS7002M_SEL_VCO, sel_vco);
    spi_batch_modify_csr(&batch, LMS7002M_CSW_VCO, csw_first);
    lms7002m_spi_batch_flush(&batch, self);

    // the rest of the register does not change, write it directly instead of read-modify-write
    uint16_t reg = lms7002m_spi_read(self, LMS7002M_CSW_VCO.address);
    const uint16_t mask = 0xFF << LMS7002M_CSW_VCO.lsb;
    for (int csw = csw_first; csw <= csw_last; ++csw)
    {
        if (csw != csw_first)
        {
            reg = (reg & ~mask) | (csw << LMS7002M_CSW_VCO.lsb);
            lms7002m_spi_write(self, LMS7002M_CSW_VCO.address, reg);
        }
        lms7002m_sleep(settle_us);
        cmphl[csw] = lms7002m_spi_read_bits(self, LMS7002M_VCO_CMPHO.address, 13, 12);
    }

    lms7002m_set_active_channel(self, savedChannel);
    return lime_Result_Success;
}

lime_Result lms7002m_scan_sx_vco_csw(
    lms7002m_context* self, bool isTx, uint8_t sel_vco, uint64_t vco_freq_hz, uint8_t* cmphl, uint16_t settle_us)
{
    return lms7002m_scan_sx_vco_csw_range(self, isTx, sel_vco, vco_freq_hz, 0, 255, cmphl, settle_us);
}

lime_Result lms7002m_scan_cgen_vco_csw(lms7002m_context* self, uint64_t vco_freq_hz, uint8_t* cmphl, uint16_t settle_us)
{
    if (cmphl == NULL)
        return lime_Result_InvalidValue;
    const uint32_t refClk = lms7002m_get_reference_clock(self);
    if (refClk == 0)
        return lime_Result_Error;

    lms7002m_spi_modify(self, LMS7002M_PD_VCO_CGEN.address, 2, 1, 0); // VCO and comparator on
    spi_batch_t batch;
    spi_batch_init(&batch);
    lms7002m_cgen_batch_vco_frequency(&batch, vco_freq_hz << 20, refClk);
    lms7002m_spi_batch_flush(&batch, self);

    for (int csw = 0; csw < 256; ++csw)
    {
        lms7002m_spi_modify_csr(self, LMS7002M_CSW_VCO_CGEN, csw);
        lms7002m_sleep(settle_us);
        cmphl[csw] = lms7002m_spi_read_bits(self, LMS7002M_VCO_CMPHO_CGEN.address, 13, 12);
    }
    return lime_Result_Success;
}

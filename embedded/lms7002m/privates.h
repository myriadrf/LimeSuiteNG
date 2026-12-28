#ifndef LMS7002M_PRIVATES_H
#define LMS7002M_PRIVATES_H

#include "limesuiteng/embedded/loglevel.h"
#include "limesuiteng/embedded/result.h"
#include "limesuiteng/embedded/types.h"
#include "limesuiteng/embedded/lms7002m/lms7002m.h"

struct lms7002m_context;
struct lms7002m_csr;

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __unix__
    #define FORMAT_ATTR(type, fmt_str, fmt_param) __attribute__((format(type, fmt_str, fmt_param)))
#else
    #define FORMAT_ATTR(type, fmt_str, fmt_param)
#endif

#define LMS7002M_LOG_ENABLE 1
#if LMS7002M_LOG_ENABLE
void FORMAT_ATTR(printf, 3, 4) lms7002m_log(struct lms7002m_context* context, lime_LogLevel level, const char* format, ...);

    #define LMS7002M_LOG(context, lime_LogLevel, format, ...) \
        do \
        { \
            lms7002m_log(context, lime_LogLevel, format, __VA_ARGS__); \
        } while (0)

#else
// Logging compiled out: the call stays in dead code, so its arguments count as used (and FORMAT_ATTR checks the format),
// but they are never evaluated.
static inline void FORMAT_ATTR(printf, 3, 4)
    lms7002m_log_disabled(struct lms7002m_context* context, lime_LogLevel level, const char* format, ...)
{
    (void)context;
    (void)level;
    (void)format;
}

    #define LMS7002M_LOG(context, lime_LogLevel, format, ...) \
        do \
        { \
            if (0) \
                lms7002m_log_disabled(context, lime_LogLevel, format, __VA_ARGS__); \
        } while (0)
#endif // LMS7002M_LOG_ENABLE

void lms7002m_sleep(long timeInMicroseconds);

uint8_t lms7002m_minimum_tune_score_index(int tuneScore[], int count);

// calibration
void lms7002m_save_chip_state(struct lms7002m_context* self, bool wr);
void lms7002m_trigger_rising_edge(struct lms7002m_context* self, const struct lms7002m_csr* reg);

// PLL programming helpers shared with VCO characterization (vco_scan.c)
struct spi_batch_t;
/// selects MAC channel, returns previously active one
enum lms7002m_channel lms7002m_set_active_channel_readback(struct lms7002m_context* self, const enum lms7002m_channel channel);
/// *_q20 frequencies are in units of 2^-20 Hz, PLL dividers are rounded to the nearest step
/// programs SX PLL dividers for VCO frequency, in single SPI transaction
lime_Result lms7002m_write_sx_registers(
    struct lms7002m_context* self, const uint64_t vco_freq_q20, uint32_t reference_clock_hz, uint8_t div_loch);
/// adds SX PLL divider values (INT_SDM, FRAC_SDM, DIV_LOCH, EN_DIV2_DIVPROG) for given VCO frequency to the batch
void lms7002m_sx_batch_vco_frequency(
    struct spi_batch_t* batch, uint64_t vco_freq_q20, uint32_t reference_clock_hz, uint8_t div_loch);
/// adds CGEN PLL feedback divider (INT_SDM, FRAC_SDM) values for given VCO frequency to the batch
void lms7002m_cgen_batch_vco_frequency(struct spi_batch_t* batch, uint64_t vco_freq_q20, uint32_t refClk);

void lms7002m_load_default_vco_csw_models(struct lms7002m_context* self);

// SX VCO tuning using CSW prediction, MAC must be already selected
/// @return predicted CSW_VCO; -1 if model is disabled or frequency is outside of the VCO range
int16_t lms7002m_predict_sx_csw(struct lms7002m_context* self, bool isTx, uint8_t sel_vco, uint64_t vco_freq_hz, uint8_t ict_vco);
/// Verifies lock of CSW_VCO written together with the PLL dividers and SEL_VCO, searches if it does not lock,
/// falls back to exhaustive search.
/// @param written_csw value already present in CSW_VCO, -1 if no prediction was written
lime_Result lms7002m_tune_sx_vco_with_model(
    struct lms7002m_context* self, bool isTx, uint8_t sel_vco, int16_t written_csw, uint8_t* final_csw);

// CGEN VCO tuning using CSW prediction
/// @return predicted CSW_VCO_CGEN, clamped to [0:255]; -1 if model is disabled
int16_t lms7002m_predict_cgen_csw(struct lms7002m_context* self, uint64_t vco_freq_hz, uint8_t ict_vco_cgen);
/// Verifies lock of CSW_VCO_CGEN written together with the PLL dividers, searches if it does not lock.
/// @param written_csw value already present in CSW_VCO_CGEN, -1 if no prediction was written
lime_Result lms7002m_tune_cgen_vco_with_model(struct lms7002m_context* self, int16_t written_csw);

// clamps
int32_t clamp_int(int32_t value, int32_t min, int32_t max);
uint32_t clamp_uint(uint32_t value, uint32_t min, uint32_t max);

#ifdef __cplusplus
} // extern C
#endif

#endif // LMS7002M_PRIVATES_H

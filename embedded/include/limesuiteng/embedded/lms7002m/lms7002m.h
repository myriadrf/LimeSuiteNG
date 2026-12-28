#ifndef LIME_LMS7002M_H
#define LIME_LMS7002M_H

#include "limesuiteng/embedded/result.h"
#include "limesuiteng/embedded/types.h"

#ifdef __cplusplus
extern "C" {
#endif

struct lms7002m_context;

enum lms7002m_vco_type { LMS7002M_VCO_CGEN, LMS7002M_VCO_SXR, LMS7002M_VCO_SXT };

/// @brief The IDs of the clocks on the chip.
enum lms7002m_clock_id {
    LMS7002M_CLK_REFERENCE = 0, ///< Reference clock
    LMS7002M_CLK_SXR = 1, ///< RX LO clock
    LMS7002M_CLK_SXT = 2, ///< TX LO clock
    LMS7002M_CLK_CGEN = 3, ///< Clock generator clock
    LMS7002M_CLK_RXTSP = 4, ///< RXTSP reference clock (read-only)
    LMS7002M_CLK_TXTSP = 5 ///< TXTSP reference clock (read-only)
};

enum lms7002m_path_rfe {
    LMS7002M_PATH_RFE_NONE,
    LMS7002M_PATH_RFE_LNAH,
    LMS7002M_PATH_RFE_LNAL,
    LMS7002M_PATH_RFE_LNAW,
    LMS7002M_PATH_RFE_LB1,
    LMS7002M_PATH_RFE_LB2
};

enum lms7002m_channel {
    LMS7002M_CHANNEL_A = 1U,
    LMS7002M_CHANNEL_B = 2U,
    LMS7002M_CHANNEL_AB = 3U,
    LMS7002M_CHANNEL_SXR = 1U,
    LMS7002M_CHANNEL_SXT = 2U
};

typedef int (*lms7002m_spi16_transact_hook)(const uint32_t* mosi, uint32_t* miso, uint32_t count, void* userData);
typedef void (*lms7002m_log_hook)(int level, const char* message, void* userData);
typedef lime_Result (*lms7002m_on_cgen_frequency_changed_hook)(void* userData);

typedef struct lms7002m_hooks {
    lms7002m_log_hook log;
    void* log_userData;

    lms7002m_spi16_transact_hook spi16_transact;
    void* spi16_userData;

    lms7002m_on_cgen_frequency_changed_hook on_cgen_frequency_changed;
    void* on_cgen_frequency_changed_userData;
} lms7002m_hooks;

struct lms7002m_decibel {
    int32_t data;
};

/// @brief Converts whole Hz to the fixed point format of the *_q20 functions.
///
/// The driver uses only integers. The *_q20 functions take and return frequencies as fixed point numbers with 20
/// fractional bits (units of 2^-20 Hz, ~1 uHz), the resolution of the PLLs' fractional dividers. SXR/SXT and CGEN can be
/// set in steps of reference clock / 2^20 / output divider, which is below 1 Hz at the higher output dividers, the
/// NCOs in steps of TSP clock / 2^32. The set
/// functions select the nearest step, the get functions return the actual frequency.
/// The functions without the suffix do the same in whole Hz.
#define LMS7002M_HZ_TO_Q20(hz) ((uint64_t)(hz) << 20)

struct lms7002m_context* lms7002m_create(const lms7002m_hooks* hooks);
void lms7002m_destroy(struct lms7002m_context* context);

uint32_t lms7002m_get_reference_clock(struct lms7002m_context* context);
lime_Result lms7002m_set_reference_clock(struct lms7002m_context* context, uint32_t frequency_Hz);

lime_Result lms7002m_enable_channel(
    struct lms7002m_context* self, const bool isTx, const enum lms7002m_channel channel, const bool enable);

enum lms7002m_channel lms7002m_get_active_channel(struct lms7002m_context* self);
lime_Result lms7002m_set_active_channel(struct lms7002m_context* self, const enum lms7002m_channel channel);

lime_Result lms7002m_soft_reset(struct lms7002m_context* self);
lime_Result lms7002m_reset_logic_registers(struct lms7002m_context* self);

lime_Result lms7002m_tune_cgen_vco(struct lms7002m_context* self);

lime_Result lms7002m_set_frequency_cgen(struct lms7002m_context* context, uint32_t frequency_Hz);
uint32_t lms7002m_get_frequency_cgen(struct lms7002m_context* self);
lime_Result lms7002m_set_frequency_cgen_q20(struct lms7002m_context* context, uint64_t frequency_q20);
uint64_t lms7002m_get_frequency_cgen_q20(struct lms7002m_context* self);

lime_Result lms7002m_set_rbbpga_db(
    struct lms7002m_context* self, const struct lms7002m_decibel value, const enum lms7002m_channel channel);
struct lms7002m_decibel lms7002m_get_rbbpga_db(struct lms7002m_context* self, const enum lms7002m_channel channel);

lime_Result lms7002m_set_rfelna_db(
    struct lms7002m_context* self, const struct lms7002m_decibel value, const enum lms7002m_channel channel);
struct lms7002m_decibel lms7002m_get_rfelna_db(struct lms7002m_context* self, const enum lms7002m_channel channel);

lime_Result lms7002m_set_rfe_loopback_lna_db(
    struct lms7002m_context* self, const struct lms7002m_decibel gain, const enum lms7002m_channel channel);
struct lms7002m_decibel lms7002m_get_rfe_loopback_lna_db(struct lms7002m_context* self, const enum lms7002m_channel channel);

/// @brief Sets the TIA gain (G_TIA_RFE 1-3) of the active channel. Retunes the TIA feedback capacitor, which
/// lms7002m_set_rx_lpf() sets for the bandwidth at the current gain, so the TIA bandwidth stays the same. Only writes
/// registers, so it can be used while streaming.
lime_Result lms7002m_set_rfe_tia_gain(struct lms7002m_context* self, uint8_t g_tia_rfe);
lime_Result lms7002m_set_rfetia_db(
    struct lms7002m_context* self, const struct lms7002m_decibel value, const enum lms7002m_channel channel);
struct lms7002m_decibel lms7002m_get_rfetia_db(struct lms7002m_context* self, const enum lms7002m_channel channel);

lime_Result lms7002m_set_trfpad_db(
    struct lms7002m_context* self, const struct lms7002m_decibel value, const enum lms7002m_channel channel);
struct lms7002m_decibel lms7002m_get_trfpad_db(struct lms7002m_context* self, const enum lms7002m_channel channel);

lime_Result lms7002m_set_trf_loopback_pad_db(
    struct lms7002m_context* self, const struct lms7002m_decibel gain, const enum lms7002m_channel channel);
struct lms7002m_decibel lms7002m_get_trf_loopback_pad_db(struct lms7002m_context* self, const enum lms7002m_channel channel);

lime_Result lms7002m_set_path_rfe(struct lms7002m_context* self, const enum lms7002m_path_rfe path);
uint8_t lms7002m_get_path_rfe(struct lms7002m_context* self);

lime_Result lms7002m_set_band_trf(struct lms7002m_context* self, const uint8_t band);
uint8_t lms7002m_get_band_trf(struct lms7002m_context* self);

lime_Result lms7002m_set_path(struct lms7002m_context* self, bool isTx, enum lms7002m_channel channel, uint8_t path);

uint32_t lms7002m_get_reference_clock_tsp(struct lms7002m_context* self, bool isTx);
uint64_t lms7002m_get_reference_clock_tsp_q20(struct lms7002m_context* self, bool isTx);
bool lms7002m_get_cgen_locked(struct lms7002m_context* self);
bool lms7002m_get_sx_locked(struct lms7002m_context* self, bool isTx);

lime_Result lms7002m_tune_vco(struct lms7002m_context* self, enum lms7002m_vco_type module);

lime_Result lms7002m_set_frequency_sx(struct lms7002m_context* self, bool isTx, uint64_t freq_Hz);
uint64_t lms7002m_get_frequency_sx(struct lms7002m_context* self, bool isTx);
lime_Result lms7002m_set_frequency_sx_q20(struct lms7002m_context* self, bool isTx, uint64_t freq_q20);
uint64_t lms7002m_get_frequency_sx_q20(struct lms7002m_context* self, bool isTx);

/// @brief Model predicting SX VCO CSW_VCO value from VCO frequency, used to speed up VCO tuning.
///
/// CSW_VCO capacitor banks are not exactly binary weighted, each code is mapped to effective capacitance index
///   e(csw) = sum of weight[bit] for each set bit                                  (Q8)
/// locking effective capacitance is approximated as smooth function of VCO frequency
///   t = ((vco_freq_hz - center_mhz * 10^6) * t_scale) >> 32                       normalized frequency, Q15
///   g = coef[0] + coef[1]*t + coef[2]*t^2 + coef[3]*t^3                          (Q8, Horner, products >> 15)
/// VCO bias current shifts the locking range, with d = ict - ict_ref (ICT_VCO or ICT_VCO_CGEN):
///   g += (ict_coef[0]*d + ict_coef[1]*d^2 + ict_coef[2]*d*t) >> 8               (ict_coef Q16, d*t product >> 15)
/// predicted CSW is the median code of the locking window, codes with e(csw) within g +-(lock_width-1)/2, which keeps
/// more margin from the locking interval edges than the closest code. Integer only evaluation.
/// The prediction is written in the same SPI transaction as the PLL dividers (shadowed registers), so that the PLL
/// switches directly to the new frequency, and is only verified. The locking interval is searched if it misses.
/// Coefficients are produced by host side characterization (see limeVCOcal utility).
struct lms7002m_vco_csw_model {
    uint16_t center_mhz; ///< frequency normalization center, MHz
    uint32_t t_scale; ///< 2^47 / half_span_hz; zero disables the model (exhaustive search is used)
    int32_t coef[4]; ///< polynomial coefficients of g(f), Q8
    uint16_t weight[8]; ///< effective capacitance of each CSW bit, Q8; all zero - ideal binary weights (256 << bit)
    uint8_t lock_width; ///< typical width of locking CSW interval, used for search steps and margin check
    uint8_t ict_ref; ///< VCO bias current the polynomial was fitted at
    int32_t ict_coef[3]; ///< locking range shift with VCO bias current (d, d^2, d*t terms), Q16; all zero - none
};

/// @brief Sets CSW prediction model for SX VCO.
/// Predicted CSW_VCO and SEL_VCO are written in the same SPI transaction as the SX PLL dividers.
/// @param isTx Select SXT (true) or SXR (false)
/// @param sel_vco VCO index 0:VCOL, 1:VCOM, 2:VCOH
/// @param model model to use, NULL disables prediction for this VCO
lime_Result lms7002m_set_vco_csw_model(
    struct lms7002m_context* self, bool isTx, uint8_t sel_vco, const struct lms7002m_vco_csw_model* model);
lime_Result lms7002m_get_vco_csw_model(
    struct lms7002m_context* self, bool isTx, uint8_t sel_vco, struct lms7002m_vco_csw_model* model);

/// @brief Sets CSW_VCO_CGEN prediction model for CGEN VCO.
/// Predicted value is written in the same SPI transaction as the CGEN PLL dividers, so that the PLL switches
/// directly to the new frequency. CSW_VCO_CGEN is searched only if the prediction does not lock.
/// @param model model to use, NULL disables prediction (CSW_VCO_CGEN is searched after dividers change)
lime_Result lms7002m_set_cgen_vco_csw_model(struct lms7002m_context* self, const struct lms7002m_vco_csw_model* model);
lime_Result lms7002m_get_cgen_vco_csw_model(struct lms7002m_context* self, struct lms7002m_vco_csw_model* model);

/// @brief Evaluates SX CSW prediction model.
/// @param ict_vco VCO bias current, ICT_VCO register value
/// @return predicted CSW_VCO, can be outside of [0:255] if frequency is outside of VCO range.
int16_t lms7002m_predict_vco_csw(const struct lms7002m_vco_csw_model* model, uint64_t vco_freq_hz, uint8_t ict_vco);

/// @brief Evaluates CGEN CSW prediction model.
/// @param ict_vco_cgen VCO bias current, ICT_VCO_CGEN register value
/// @return predicted CSW_VCO_CGEN, clamped to [0:255]
int16_t lms7002m_predict_cgen_vco_csw(const struct lms7002m_vco_csw_model* model, uint64_t vco_freq_hz, uint8_t ict_vco_cgen);

/// @brief Identifies the CSW prediction models of the chip, e.g. in their serialized form.
enum lms7002m_vco_csw_model_id {
    LMS7002M_VCO_CSW_MODEL_SXR_VCOL,
    LMS7002M_VCO_CSW_MODEL_SXR_VCOM,
    LMS7002M_VCO_CSW_MODEL_SXR_VCOH,
    LMS7002M_VCO_CSW_MODEL_SXT_VCOL,
    LMS7002M_VCO_CSW_MODEL_SXT_VCOM,
    LMS7002M_VCO_CSW_MODEL_SXT_VCOH,
    LMS7002M_VCO_CSW_MODEL_CGEN,
    LMS7002M_VCO_CSW_MODEL_COUNT
};

/// @brief Model id of SX VCO.
/// @param isTx Select SXT (true) or SXR (false)
/// @param sel_vco VCO index 0:VCOL, 1:VCOM, 2:VCOH
static inline uint8_t lms7002m_vco_csw_model_id_sx(bool isTx, uint8_t sel_vco)
{
    return (isTx ? LMS7002M_VCO_CSW_MODEL_SXT_VCOL : LMS7002M_VCO_CSW_MODEL_SXR_VCOL) + sel_vco;
}

/// @brief Serialized set of all CSW prediction models, e.g. for non-volatile storage on a board.
///
/// Fixed size, little endian:
///   [0]        format version, LMS7002M_VCO_CSW_MODELS_VERSION
///   [1]        stored models, bit per enum lms7002m_vco_csw_model_id. Models with a clear bit are not stored (zero
///              filled), their built-in defaults are used.
///   [2:365]    LMS7002M_VCO_CSW_MODEL_COUNT models in enum lms7002m_vco_csw_model_id order, 52 bytes each:
///                [0:1] center_mhz  [2:5] t_scale  [6:21] coef[4]  [22:37] weight[8]
///                [38] lock_width  [39] ict_ref  [40:51] ict_coef[3]
///   [366:369]  CRC-32 (IEEE 802.3) of bytes [0:365]
/// Erased (all 0xFF) or zeroed storage does not pass the version check. A stored model with t_scale 0 is valid and
/// disables prediction for its VCO.
#define LMS7002M_VCO_CSW_MODELS_SIZE 370
#define LMS7002M_VCO_CSW_MODELS_VERSION 1

/// @brief Serializes models.
/// @param models LMS7002M_VCO_CSW_MODEL_COUNT models in enum lms7002m_vco_csw_model_id order
/// @param stored bit per enum lms7002m_vco_csw_model_id, models to store, the others are not used
/// @param data output, LMS7002M_VCO_CSW_MODELS_SIZE bytes
lime_Result lms7002m_vco_csw_models_pack(const struct lms7002m_vco_csw_model* models, uint8_t stored, uint8_t* data);

/// @brief Deserializes models, checks the format version and CRC.
/// @param data LMS7002M_VCO_CSW_MODELS_SIZE bytes
/// @param models output, LMS7002M_VCO_CSW_MODEL_COUNT models, those that are not stored are zeroed
/// @param stored output, bit per enum lms7002m_vco_csw_model_id, models that are stored
/// @return lime_Result_InvalidValue if the data is not valid, outputs are not modified then.
lime_Result lms7002m_vco_csw_models_unpack(const uint8_t* data, struct lms7002m_vco_csw_model* models, uint8_t* stored);

/// @brief Sets all CSW prediction models of the chip from serialized models. Models that are not stored, or all of them
/// if the data is not valid, get their built-in defaults.
/// @param data LMS7002M_VCO_CSW_MODELS_SIZE bytes, NULL to set the built-in defaults
/// @param stored output, can be NULL: bit per enum lms7002m_vco_csw_model_id, models set from data
/// @return lime_Result_InvalidValue if data is not valid (built-in defaults are set), lime_Result_Success otherwise
lime_Result lms7002m_load_vco_csw_models(struct lms7002m_context* self, const uint8_t* data, uint8_t* stored);

/// @brief Effective capacitance index of CSW code, Q8.
int32_t lms7002m_vco_csw_effective(const struct lms7002m_vco_csw_model* model, uint8_t csw);

/// @brief Characterization helper: programs SX PLL for given VCO frequency and records comparator
/// values for every CSW_VCO code. Used to build CSW prediction models.
/// @param isTx Select SXT (true) or SXR (false)
/// @param sel_vco VCO index 0:VCOL, 1:VCOM, 2:VCOH
/// @param vco_freq_hz VCO frequency
/// @param cmphl output array of 256 elements, VCO_CMPHO:VCO_CMPLO values for each CSW_VCO
/// @param settle_us settling time before each comparator read
lime_Result lms7002m_scan_sx_vco_csw(
    struct lms7002m_context* self, bool isTx, uint8_t sel_vco, uint64_t vco_freq_hz, uint8_t* cmphl, uint16_t settle_us);

/// @brief Characterization helper: as lms7002m_scan_sx_vco_csw, but measures only CSW_VCO codes
/// [csw_first:csw_last], cmphl elements outside of the range are not modified.
lime_Result lms7002m_scan_sx_vco_csw_range(struct lms7002m_context* self,
    bool isTx,
    uint8_t sel_vco,
    uint64_t vco_freq_hz,
    uint8_t csw_first,
    uint8_t csw_last,
    uint8_t* cmphl,
    uint16_t settle_us);

/// @brief Characterization helper: programs CGEN PLL for given VCO frequency and records comparator
/// values for every CSW_VCO_CGEN code. Used to build CGEN CSW prediction model.
/// @param vco_freq_hz VCO frequency
/// @param cmphl output array of 256 elements, VCO_CMPHO_CGEN:VCO_CMPLO_CGEN values for each CSW_VCO_CGEN
/// @param settle_us settling time before each comparator read
lime_Result lms7002m_scan_cgen_vco_csw(struct lms7002m_context* self, uint64_t vco_freq_hz, uint8_t* cmphl, uint16_t settle_us);

lime_Result lms7002m_set_nco_frequency(struct lms7002m_context* self, bool isTx, const uint8_t index, uint32_t freq_Hz);
uint32_t lms7002m_get_nco_frequency(struct lms7002m_context* self, bool isTx, const uint8_t index);
lime_Result lms7002m_set_nco_frequency_q20(struct lms7002m_context* self, bool isTx, const uint8_t index, uint64_t freq_q20);
uint64_t lms7002m_get_nco_frequency_q20(struct lms7002m_context* self, bool isTx, const uint8_t index);

lime_Result lms7002m_set_nco_phase_offset(struct lms7002m_context* self, bool isTx, uint8_t index, int16_t pho_calculated);

lime_Result lms7002m_set_nco_phase_offset_for_mode_0(struct lms7002m_context* self, bool isTx, int16_t pho_calculated);
lime_Result lms7002m_set_nco_phases(
    struct lms7002m_context* self, bool isTx, const int16_t* const angles_deg, uint8_t count, uint32_t frequencyOffset);
lime_Result lms7002m_get_nco_phases(
    struct lms7002m_context* self, bool isTx, int16_t* angles_deg, uint8_t count, uint32_t* frequencyOffset);
lime_Result lms7002m_set_nco_phases_q20(
    struct lms7002m_context* self, bool isTx, const int16_t* const angles_deg, uint8_t count, uint64_t frequencyOffset_q20);
lime_Result lms7002m_get_nco_phases_q20(
    struct lms7002m_context* self, bool isTx, int16_t* angles_deg, uint8_t count, uint64_t* frequencyOffset_q20);

lime_Result lms7002m_set_nco_frequencies(
    struct lms7002m_context* self, bool isTx, const uint32_t* const freq_Hz, uint8_t count, int16_t phaseOffset);
lime_Result lms7002m_get_nco_frequencies(
    struct lms7002m_context* self, bool isTx, uint32_t* const freq_Hz, uint8_t count, int16_t* phaseOffset);
lime_Result lms7002m_set_nco_frequencies_q20(
    struct lms7002m_context* self, bool isTx, const uint64_t* const freq_q20, uint8_t count, int16_t phaseOffset);
lime_Result lms7002m_get_nco_frequencies_q20(
    struct lms7002m_context* self, bool isTx, uint64_t* const freq_q20, uint8_t count, int16_t* phaseOffset);

lime_Result lms7002m_set_gfir_coefficients(
    struct lms7002m_context* self, bool isTx, uint8_t gfirIndex, const int16_t* const coef, uint8_t coefCount);
lime_Result lms7002m_get_gfir_coefficients(
    struct lms7002m_context* self, bool isTx, uint8_t gfirIndex, int16_t* const coef, uint8_t coefCount);

lime_Result lms7002m_set_interface_frequency(
    struct lms7002m_context* self, uint32_t cgen_freq_Hz, const uint8_t hbi, const uint8_t hbd);
lime_Result lms7002m_set_interface_frequency_q20(
    struct lms7002m_context* self, uint64_t cgen_freq_q20, const uint8_t hbi, const uint8_t hbd);

lime_Result lms7002m_enable_sxtdd(struct lms7002m_context* self, bool tdd);

lime_Result lms7002m_set_dc_offset(struct lms7002m_context* self, bool isTx, const uint8_t I, const uint8_t Q);
lime_Result lms7002m_get_dc_offset(struct lms7002m_context* self, bool isTx, uint8_t* const I, uint8_t* const Q);

lime_Result lms7002m_set_i_q_balance(
    struct lms7002m_context* self, bool isTx, const int16_t iqcorr, const uint16_t gcorri, const uint16_t gcorrq);
lime_Result lms7002m_get_i_q_balance(
    struct lms7002m_context* self, bool isTx, int16_t* const iqcorr, uint16_t* const gcorri, uint16_t* const gcorrq);

/// @param temperature_mC Chip temperature in millidegree Celsius
lime_Result lms7002m_get_temperature(struct lms7002m_context* self, int32_t* temperature_mC);

lime_Result lms7002m_set_clock_frequency(struct lms7002m_context* self, enum lms7002m_clock_id clk_id, uint32_t freq);
uint32_t lms7002m_get_clock_frequency(struct lms7002m_context* self, enum lms7002m_clock_id clk_id);

uint32_t lms7002m_get_sample_rate(struct lms7002m_context* self, bool isTx, enum lms7002m_channel ch);
uint64_t lms7002m_get_sample_rate_q20(struct lms7002m_context* self, bool isTx, enum lms7002m_channel ch);

lime_Result lms7002m_set_rx_lpf(struct lms7002m_context* self, uint32_t rfBandwidth_Hz);
lime_Result lms7002m_set_tx_lpf(struct lms7002m_context* self, uint32_t rfBandwidth_Hz);

int16_t lms7002m_read_analog_dc(struct lms7002m_context* self, const uint16_t addr);
void lms7002m_write_analog_dc(struct lms7002m_context* self, const uint16_t addr, int16_t value);

uint32_t lms7002m_get_rssi(struct lms7002m_context* self);

lime_Result lms7002m_load_dc_reg_iq(struct lms7002m_context* self, bool isTx, int16_t I, int16_t Q);

// Calibrations

lime_Result lms7002m_calibrate_rx(struct lms7002m_context* self, uint32_t bandwidthRF, bool extLoopback, bool dcOnly);
lime_Result lms7002m_calibrate_tx(struct lms7002m_context* self, uint32_t bandwidthRF, bool extLoopback);
lime_Result lms7002m_calibrate_internal_adc(struct lms7002m_context* self, int clkDiv);
lime_Result lms7002m_calibrate_rp_bias(struct lms7002m_context* self);
lime_Result lms7002m_calibrate_analog_rssi_dc_offset(struct lms7002m_context* self);

#ifdef __cplusplus
}
#endif

#endif // LIME_LMS7002M_H

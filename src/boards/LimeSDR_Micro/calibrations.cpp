#include "LimeSDR_Micro.h"

#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "limesuiteng/embedded/loglevel.h"

#include "chips/LMS7002M/DCCorrector.h"

#include "embedded/lms7002m/spi.h"
#include "embedded/lms7002m/spi_batch.h"
#include "embedded/lms7002m/csr_data.h"
#include "embedded/lms7002m/privates.h"

#include "limesuiteng/IDCCorrector.h"
#include "limesuiteng/IQuadratureErrorCorrector.h"
#include "limesuiteng/IToneGenerator.h"
#include "limesuiteng/IOversampler.h"

#include <chrono>
#include <cmath>
#include <thread>

#include "gnuPlotPipe.h"
#include "DSP/FFT/FFT.h"
#include "streaming/samplesConversion.h"

#include "chips/LA9310/LA9310.h"

#include <algorithm>
#include <functional>
#include <iostream>
#include <limits>
#include <vector>

#define PLOT_GRAPHS 0
#if 1 // print debug messages
    #define printf_dbg_log(...) \
        do \
        { \
            printf(__VA_ARGS__); \
        } while (0)
#else
    #define printf_dbg_log(format, ...)
#endif

namespace lime {

static const uint8_t calibUserBwDivider = 5;
static const uint32_t offsetNCO = 100000;
static const uint32_t calibrationSXOffset_Hz = 1000000;
static constexpr float txToneAmplitude = 0.8;

// basic math functions
#define math_abs(x) (x >= 0 ? x : -x)
#define math_pow2(power) (1 << power)

static const bool showPlots = true;

#if PLOT_GRAPHS
GNUPlotPipe plot;
GNUPlotPipe plotSamples;
#endif

struct CalibrationContext {
    LA9310_IQStreamer* vspa;
    e_rx_channel vspa_rx; ///< VSPA channel receiving the calibrated LMS channel: measurements and Rx QEC
    e_tx_channel vspa_tx; ///< VSPA channel transmitting to the calibrated LMS channel: Tx QEC
    lms7002m_context* rfsoc;
    float adc_rate;
    float dac_rate;
    double tx_lo; ///< as tuned, not as requested: DFTs at offsets between the LOs need them exact to the Hz
    double rx_lo;
};

#if PLOT_GRAPHS
static void PlotSamples(const complex16_t* samples, size_t count)
{
    if (!showPlots)
        return;

    plotSamples.writef("set yrange[%f:%f]\n", -32768.0, 32767.0);
    plotSamples.write("plot '-' with lines, '-' with lines\n");
    uint32_t i = 0;
    for (; i < count; ++i)
        plotSamples.writef("%i %i\n", i, samples[i].real());
    plotSamples.write("e\n");
    i = 0;
    for (; i < count; ++i)
        plotSamples.writef("%i %i\n", i, samples[i].imag());
    plotSamples.write("e\n");
    plotSamples.flush();
}
#endif

[[maybe_unused]] static void PlotBins(std::vector<float> bins, float sampleRate)
{
#if PLOT_GRAPHS
    if (!showPlots)
        return;

    // plot.writef("set xrange[%f:%f]\n set yrange[%i:%i]\n", -sampleRate / 2, sampleRate / 2, -120, 0);
    plot.write("plot '-' with lines\n");
    const int fftSize = bins.size();
    // for (int j = fftSize / 2; j < fftSize; ++j)
    //     plot.writef("%f %f\n", sampleRate * (j - fftSize) / fftSize, bins[j]);
    // for (int j = 0; j < fftSize / 2; ++j)
    //     plot.writef("%f %f\n", sampleRate * j / fftSize, bins[j]);
    for (int j = 0; j < fftSize; ++j)
        plot.writef("%i %f\n", j, bins[j]);
    plot.write("e\n");
    plot.flush();
#endif
}

// static void HalfFixedToSingle(void* dest, const void* input, size_t size)
// {
//     const uint16_t* src = reinterpret_cast<const uint16_t*>(input);
//     float* out = reinterpret_cast<float*>(dest);

//     for (uint32_t i = 0; i < size / sizeof(uint16_t); ++i)
//     {
//         out[i] = (src[i] & 0x7FFF) / 32767.0;
//         if (src[i] & 0x8000)
//             out[i] = -out[i];
//     }
// }

/// @brief The VSPA DFT NCO frequency control word that moves freq_offset to the measured bin.
static uint32_t la9310_dft_fcw(CalibrationContext* ctx, double freq_offset)
{
    const double normalizedFreq = freq_offset / ctx->adc_rate;
    // Scale while signed: negative frequencies wrap to the upper half of the 32bit range
    return static_cast<int32_t>(static_cast<int64_t>(normalizedFreq * 4294967296.0));
}

static float to_dbfs(float amplitude)
{
    return amplitude > 0 ? 20 * log10(amplitude) : -150;
}

/// @brief One VSPA DFT bin, normalized to full scale = 1: 512 point Hann windowed DFT of the Rx channel's samples.
/// A capture now and then fails or comes back empty (seen at ~-118 dBFS, ~0.3% of the DFTs with the -hr firmware at
/// 50 MS/s, ~4% at 30.72 MS/s): a search would take it for a perfect null, so it is measured again. A real bin never
/// gets that low: the 12-bit ADC's quantization noise alone keeps it above ~-100 dBFS.
/// @return false if no capture succeeded
static bool la9310_dft(CalibrationContext* ctx, uint32_t fcw, complex32f_t& value)
{
    constexpr float dftSize = 512;
    constexpr float emptyPower = 1e-11f; // -110 dBFS
    constexpr int maxAttempts = 4;
    for (int attempt = 0; attempt < maxAttempts; ++attempt)
    {
        const complex32f_t* bin = ctx->vspa->CalcFFT(ctx->vspa_rx, fcw);
        if (!bin)
        {
            LMS7002M_LOG(ctx->rfsoc, lime_LogLevel_Debug, "%s", "VSPA DFT failed, measuring again");
            continue;
        }
        value = *bin / dftSize;
        if (std::norm(value) >= emptyPower)
            return true;
        LMS7002M_LOG(ctx->rfsoc, lime_LogLevel_Debug, "VSPA DFT empty (%.2f dBFS), measuring again", to_dbfs(std::abs(value)));
    }
    LMS7002M_LOG(ctx->rfsoc, lime_LogLevel_Error, "%s", "VSPA DFT measurement failed");
    return false;
}

static float la9310_get_rssi_dbfs(CalibrationContext* ctx, double freq_offset)
{
    complex32f_t value;
    if (!la9310_dft(ctx, la9310_dft_fcw(ctx, freq_offset), value))
        return 0; // Full scale: searches for a minimum avoid the point, raising the gain stops at it
    return to_dbfs(std::abs(value));
}

template<typename Ctrl, typename M, typename controlT>
static controlT bisection_find_min_rssi2(lime::Range<controlT> range, Ctrl&& setControl, M&& measure)
{
    controlT left = range.min;
    controlT right = range.max;

    setControl(left);
    auto rssiLeft = measure();
    // std::cout << "Set:" << left << " | m:" << rssiLeft << std::endl;
    setControl(right);
    auto rssiRight = measure();
    // std::cout << "Set:" << right << " | m:" << rssiRight << std::endl;
    while (right - left > range.step)
    {
        const controlT delta = (right - left) / 2;
        if (delta <= range.step)
            break;
        if (rssiLeft < rssiRight)
            right -= delta;
        else
            left += delta;

        if (rssiLeft < rssiRight)
        {
            setControl(right);
            rssiRight = measure();
            // std::cout << "Set:" << right << " | m:" << rssiRight << std::endl;
        }
        else
        {
            setControl(left);
            rssiLeft = measure();
            // std::cout << "Set:" << left << " | m:" << rssiLeft << std::endl;
        }
    }
    controlT result = rssiLeft < rssiRight ? left : right;
    setControl(result);
    return result;
}

static const char* const get_lna_name(uint16_t value)
{
    switch (value)
    {
    case 0:
    default:
        return "none";
    case 1:
        return "LNAH";
    case 2:
        return "LNAL";
    case 3:
        return "LNAW";
    }
}

inline static int16_t to_signed(int16_t val, uint8_t msb)
{
    val <<= 15 - msb;
    val >>= 15 - msb;
    return val;
}

static const char* rssi_to_string(float rssi)
{
    static char rssi_string[64];
    snprintf(rssi_string, sizeof(rssi_string), "(RSSI: %3.3f dBFS)", rssi);
    return rssi_string;
}

static OpStatus ResultToStatus(lime_Result result)
{
    return static_cast<lime::OpStatus>(result);
}

typedef struct {
    const uint16_t* addr;
    const uint16_t* val;
    const uint16_t* mask;
    const uint8_t cnt;
    const uint16_t* wrOnlyAddr;
    const uint16_t* wrOnlyData;
    const uint8_t wrOnlyAddrCnt;
    const uint8_t wrOnlyDataCnt;
} RegisterBatch;
/*
static void lms7002m_write_masked_registers(lms7002m_context* rfsoc, const RegisterBatch* regs)
{
    for (uint8_t i = regs->cnt; i; --i)
    {
        const uint8_t index = i - 1;
        lms7002m_spi_write(
            rfsoc, regs->addr[index], (lms7002m_spi_read(rfsoc, regs->addr[index]) & ~regs->mask[index]) | regs->val[index]);
    }
    for (uint8_t i = regs->wrOnlyAddrCnt; i; --i)
    {
        const uint8_t index = i - 1;
        lms7002m_spi_write(rfsoc, regs->wrOnlyAddr[index], i > regs->wrOnlyDataCnt ? 0 : regs->wrOnlyData[index]);
    }
}
*/
static void lms7002m_enable_mimo_buffers_if_necessary(lms7002m_context* rfsoc)
{
    //modifications when calibrating channel B
    const uint16_t x0020val = lms7002m_spi_read(rfsoc, 0x0020);
    if ((x0020val & 0x3) == 2)
    {
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 1);
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_EN_NEXTRX_RFE, 1);
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_EN_NEXTTX_TRF, 1);
        lms7002m_spi_write(rfsoc, 0x0020, x0020val);
    }
}

static bool lms7002m_is_pll_tuned(lms7002m_context* rfsoc, const bool isTx)
{
    if (lms7002m_spi_read_bits(rfsoc, 0x0123, 13, 12) == 2)
        return true;
    lime_Result result = lms7002m_tune_vco(rfsoc, isTx ? LMS7002M_VCO_SXT : LMS7002M_VCO_SXR);
    return result == lime_Result_Success;
}
/*
static void lms7002m_set_defaults_sx(lms7002m_context* rfsoc)
{
    const uint16_t SXAddr[] = { 0x011C, 0x011D, 0x011E, 0x011F, 0x0121, 0x0122, 0x0123 };
    const uint16_t SXdefVals[] = { 0xAD43, 0x0400, 0x0780, 0x3640, 0x3404, 0x033F, 0x067B };

    for (uint8_t i = 0; i < sizeof(SXAddr) / sizeof(uint16_t); ++i)
        lms7002m_spi_write(rfsoc, SXAddr[i], SXdefVals[i]);

    //keep 0x0120[7:0]ICT_VCO bias value intact
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_VDIV_VCO, 0xB9FF);
}
*/

static void lms7002m_enable_channel_power_controls(lms7002m_context* rfsoc)
{
    uint16_t afe = lms7002m_spi_read(rfsoc, 0x0082);
    uint16_t value = lms7002m_spi_read(rfsoc, 0x0020);
    if ((value & 3) == 1)
    {
        value = value | 0x0014;
        afe &= ~0x14;
    }
    else
    {
        value = value | 0x0028;
        afe &= ~0x0A;
    }
    lms7002m_spi_write(rfsoc, 0x0020, value);
    lms7002m_spi_write(rfsoc, 0x0082, afe);
}

/// @brief An averaged complex DFT measurement.
struct DCLevel {
    complex32f_t mean; ///< full scale = 1, its power matches la9310_get_rssi_dbfs()
    float sigma; ///< standard error of the mean, same units
    float spread; ///< standard deviation of one DFT, same units
};

static float median_of(std::vector<float> values)
{
    auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

/// @brief Measures the complex value of one frequency, averaging several DFTs. Needs a signal that keeps its phase
/// from one DFT to the next: the DC, or a tone coherent with the sample clock (CalcFFT() references every DFT to the
/// PHY timer's origin). The complex average then lowers the noise power by the count of DFTs, unlike averaging powers.
/// DFTs far from the median are left out: a capture that started off its time (seen with the -hr firmware, ~1% at
/// 50 MS/s) has the right power but the wrong phase.
static DCLevel la9310_measure_complex(CalibrationContext* ctx, double freq_offset, int averages)
{
    const uint32_t fcw = la9310_dft_fcw(ctx, freq_offset);
    std::vector<complex32f_t> values;
    values.reserve(averages);
    for (int n = 0; n < averages; ++n)
    {
        complex32f_t value;
        if (la9310_dft(ctx, fcw, value))
            values.push_back(value);
    }
    if (values.empty())
        return { complex32f_t(0, 0), std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity() };

    if (values.size() >= 3)
    {
        std::vector<float> re, im;
        for (const complex32f_t& v : values)
        {
            re.push_back(v.real());
            im.push_back(v.imag());
        }
        const complex32f_t center(median_of(re), median_of(im));
        std::vector<float> distances;
        for (const complex32f_t& v : values)
            distances.push_back(std::abs(v - center));
        // Noise alone puts a DFT further than 4 times the median distance once in ~70000
        const float limit = 4 * median_of(distances);
        const size_t count = values.size();
        if (limit > 0)
            values.erase(
                std::remove_if(
                    values.begin(), values.end(), [&center, limit](const complex32f_t& v) { return std::abs(v - center) > limit; }),
                values.end());
        if (values.size() != count)
            LMS7002M_LOG(ctx->rfsoc,
                lime_LogLevel_Debug,
                "%zu of %zu DFTs left out, further than %.2f dBFS from the median",
                count - values.size(),
                count,
                to_dbfs(limit));
    }

    complex32f_t sum(0, 0);
    float sumNorm = 0;
    for (const complex32f_t& v : values)
    {
        sum += v;
        sumNorm += std::norm(v);
    }
    const float count = static_cast<float>(values.size());
    const complex32f_t mean = sum / count;
    const float variance = count > 1 ? std::max(0.0f, sumNorm / count - std::norm(mean)) * count / (count - 1) : 0;
    return { mean, std::sqrt(variance / count), std::sqrt(variance) };
}

/// @brief Linear model of a two-control corrector: dc(i, q) = dc(0, 0) + gi * i + gq * q, for a DC corrector's I and
/// Q or the gain and phase of an IQ imbalance corrector against the image.
/// gi and gq are complex, as the controls are not exactly orthogonal nor equal.
struct DCLinearModel {
    complex32f_t gi; ///< change per unit of the I control
    complex32f_t gq; ///< change per unit of the Q control

    /// @brief The control change (di, dq) that would move the DC from dc to zero.
    /// @return false if the controls are too close to parallel to separate I and Q
    bool Solve(complex32f_t dc, float& di, float& dq) const
    {
        const float det = gi.real() * gq.imag() - gq.real() * gi.imag();
        if (!(std::abs(det) > 0.1f * std::abs(gi) * std::abs(gq)))
            return false;
        di = (gq.real() * dc.imag() - gq.imag() * dc.real()) / det;
        dq = (gi.imag() * dc.real() - gi.real() * dc.imag()) / det;
        return true;
    }
    complex32f_t Predict(complex32f_t dc, float di, float dq) const { return dc + gi * di + gq * dq; }
    /// @brief The change of the smaller control's unit
    float StepAmplitude() const { return std::min(std::abs(gi), std::abs(gq)); }
};

struct DCResult {
    float i;
    float q;
    DCLevel dc; ///< measured at (i, q)
};

/// @brief Finds the corrector values (I, Q) that cancel a signal, from its complex value instead of searching for the
/// lowest power. Measures at (0,0), (rangeI.step,0) and (0,rangeQ.step), solves the linear model for the zero, then refines with
/// Newton steps measured with more averaging. With quantized controls each step picks the neighbour of the solution on
/// the quantum's grid that the model predicts lowest. A step is kept only if its measurement is lower. Every
/// measurement is printed to the debug log.
/// @param rangeI, rangeQ the controls' limits, and their steps for the model
/// @param quantum the controls' resolution: 1 for integer codes, 0 for continuous controls
/// @param measure function(int averages) returning DCLevel
/// @return false if the DFTs do not keep the phase, if the model could not be solved, or if the result is worse than one
/// quantum from the zero and the noise does not explain it (continuous controls: if it is not below the start)
template<typename SetIQ, typename Measure>
static bool dc_solve_zero(lms7002m_context* rfsoc,
    const char* name,
    const lime::Range<float>& rangeI,
    const lime::Range<float>& rangeQ,
    float quantum,
    int averages,
    int finalAverages,
    SetIQ&& setIQ,
    Measure&& measure,
    DCResult& result,
    DCLinearModel& model)
{
    auto measureAt = [&](float i, float q, int count) {
        setIQ(i, q);
        const DCLevel dc = measure(count);
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Debug,
            "%s (%g,%g): %+.6f%+.6fj (%.2f dBFS, sigma %.2f dBFS, %i avg)",
            name,
            i,
            q,
            dc.mean.real(),
            dc.mean.imag(),
            to_dbfs(std::abs(dc.mean)),
            to_dbfs(dc.sigma),
            count);
        return dc;
    };
    auto onGrid = [quantum](float value, const lime::Range<float>& range) {
        return std::clamp(quantum > 0 ? std::round(value / quantum) * quantum : value, range.min, range.max);
    };

    const DCLevel d0 = measureAt(0, 0, averages);
    const DCLevel di = measureAt(rangeI.step, 0, averages);
    const DCLevel dq = measureAt(0, rangeQ.step, averages);
    model.gi = (di.mean - d0.mean) / rangeI.step;
    model.gq = (dq.mean - d0.mean) / rangeQ.step;
    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Debug,
        "%s model: per I unit %+.3e%+.3ej, per Q unit %+.3e%+.3ej (%.2f/%.2f dBFS, %.1f deg apart)",
        name,
        model.gi.real(),
        model.gi.imag(),
        model.gq.real(),
        model.gq.imag(),
        to_dbfs(std::abs(model.gi)),
        to_dbfs(std::abs(model.gq)),
        std::abs(std::remainder(std::arg(model.gq) - std::arg(model.gi), 2 * M_PI)) * 180 / M_PI);

    float si, sq;
    if (!model.Solve(d0.mean, si, sq))
    {
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s model can not be solved", name);
        setIQ(0, 0);
        result = { 0, 0, d0 };
        return false;
    }
    // At the model's points the signal is well above the noise of one DFT. If the DFTs spread as far as their mean, they
    // do not keep the signal's phase (older firmware) and the model is noise.
    for (const DCLevel* d : { &d0, &di, &dq })
        if (!(d->spread < 0.3f * std::abs(d->mean)))
        {
            LMS7002M_LOG(rfsoc,
                lime_LogLevel_Debug,
                "%s: one DFT spreads %.2f dBFS around %.2f dBFS, the phase is not stable",
                name,
                to_dbfs(d->spread),
                to_dbfs(std::abs(d->mean)));
            setIQ(0, 0);
            result = { 0, 0, d0 };
            return false;
        }

    float ci = onGrid(si, rangeI);
    float cq = onGrid(sq, rangeQ);
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s solution (%.4g,%.4g) -> (%g,%g)", name, si, sq, ci, cq);
    result = { ci, cq, measureAt(ci, cq, finalAverages) };

    // With quantized controls the steps have to tell neighbours apart: average until the noise is a third of a quantum,
    // up to 8 times finalAverages (the noise of one DFT grows with the sample rate: at 122.88 MS/s 32 DFTs leave
    // ~-79 dBFS, more than one Tx DC code)
    if (quantum > 0)
    {
        const float target = model.StepAmplitude() * quantum / 3;
        if (result.dc.sigma > target)
        {
            const float needed = std::ceil(finalAverages * std::pow(result.dc.sigma / target, 2.0f));
            finalAverages = static_cast<int>(std::min(needed, 8.0f * finalAverages));
            result.dc = measureAt(ci, cq, finalAverages);
        }
    }

    // Newton steps from the measured point: the model's slopes are kept, its offset is replaced by the measurement
    constexpr int maxNewtonSteps = 3;
    for (int n = 0; n < maxNewtonSteps; ++n)
    {
        float ddi, ddq;
        if (!model.Solve(result.dc.mean, ddi, ddq))
            break;
        const float ti = result.i + ddi;
        const float tq = result.q + ddq;
        float bestI = result.i;
        float bestQ = result.q;
        float bestPredicted = std::abs(result.dc.mean);
        auto consider = [&](float i, float q) {
            const float predicted = std::abs(model.Predict(result.dc.mean, i - result.i, q - result.q));
            if (predicted < bestPredicted)
            {
                bestPredicted = predicted;
                bestI = i;
                bestQ = q;
            }
        };
        if (quantum > 0)
        {
            for (float i : { std::floor(ti / quantum) * quantum, std::ceil(ti / quantum) * quantum })
                for (float q : { std::floor(tq / quantum) * quantum, std::ceil(tq / quantum) * quantum })
                    if (i >= rangeI.min && i <= rangeI.max && q >= rangeQ.min && q <= rangeQ.max)
                        consider(i, q);
        }
        else
            consider(onGrid(ti, rangeI), onGrid(tq, rangeQ));
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Debug,
            "%s Newton #%i: target (%.4g,%.4g), best (%g,%g) predicted %.2f dBFS",
            name,
            n,
            ti,
            tq,
            bestI,
            bestQ,
            to_dbfs(bestPredicted));
        if (bestI == result.i && bestQ == result.q)
            break;
        const DCLevel d = measureAt(bestI, bestQ, finalAverages);
        if (std::abs(d.mean) >= std::abs(result.dc.mean))
            break; // the measurement does not confirm the model's prediction, keep the measured best
        result = { bestI, bestQ, d };
    }
    setIQ(result.i, result.q);

    // Rounding to the grid leaves at most ~0.7 of a quantum; worse means the model does not hold. Continuous controls
    // have no such floor: the signal itself can wander between measurements (the Tx and Rx images at 122.88 MS/s, by
    // ~-75 dBFS), so any result below the start is kept, the phase check above has already excluded a model of noise.
    if (quantum > 0)
        return std::abs(result.dc.mean) <= std::max(model.StepAmplitude() * quantum, 3 * result.dc.sigma);
    return std::abs(result.dc.mean) < std::abs(d0.mean);
}

// Trims the DC that the analog corrector's step leaves with the VSPA's digital DC correction.
static constexpr bool rxDigitalDCTrim = false;

/// @brief Solves the Rx analog DC corrector with the chip as it is configured: the LOs, the gains and the transmitter.
static void limesdrmicro_solve_rx_dc(CalibrationContext* ctx, uint8_t channel)
{
    lms7002m_context* rfsoc = ctx->rfsoc;
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, ">%s", __func__);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_DCMODE, 1); // Rx DC correctors selection

    // The automatic correction would follow the DC while it is being measured
    const uint32_t trackingWindow = ctx->vspa->GetRxDCTracking(ctx->vspa_rx);
    ctx->vspa->SetRxDCTracking(ctx->vspa_rx, 0);

    // The digital correction is applied before the DFT measures: a previous calibration's trim would bias the analog one
    std::shared_ptr<IDCCorrector> digitalDC = ctx->vspa->GetRxDCCorrector(ctx->vspa_rx);
    digitalDC->SetDCOffset(complex16_t(0, 0));

    std::unique_ptr<IDCCorrector> analogDC = std::make_unique<LMS7002M_DC>(rfsoc, TRXDir::Rx, channel);
    analogDC->Enabled(true);
    analogDC->SetDCOffset(complex16_t(0, 0));

    auto measure = [ctx](int averages) { return la9310_measure_complex(ctx, 0, averages); };
    auto setAnalog = [&analogDC](float i, float q) {
        analogDC->SetDCOffset(complex16_t(static_cast<int16_t>(i), static_cast<int16_t>(q)));
    };

    // Steps of 32 move the DC ~40 dB above the noise, so the model's slopes need little averaging
    const lime::Range<float> range = analogDC->GetRange();
    const lime::Range<float> steps(range.min, range.max, 32);
    constexpr int modelAverages = 4;
    constexpr int finalAverages = 16;
    DCResult best{};
    DCLinearModel model{};
    if (!dc_solve_zero(rfsoc, "RxDC", steps, steps, 1, modelAverages, finalAverages, setAnalog, measure, best, model))
        LMS7002M_LOG(rfsoc, lime_LogLevel_Warning, "%s", "RxDC residual is larger than one corrector step");

    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Verbose,
        "RxDC offset (analog) I:%3i, Q:%3i, residual %.2f dBFS (sigma %.2f dBFS), one step %.2f dBFS",
        static_cast<int>(best.i),
        static_cast<int>(best.q),
        to_dbfs(std::abs(best.dc.mean)),
        to_dbfs(best.dc.sigma),
        to_dbfs(model.StepAmplitude()));

    if (rxDigitalDCTrim)
    {
        // VSPA DC offset in 1/32768 of full scale; 256 is ~-42 dBFS, well above the noise
        auto setDigital = [&digitalDC](float i, float q) {
            digitalDC->SetDCOffset(complex16_t(static_cast<int16_t>(i), static_cast<int16_t>(q)));
        };
        DCResult trim{};
        DCLinearModel digitalModel{};
        if (dc_solve_zero(rfsoc,
                "RxDC digital",
                lime::Range<float>(-2048, 2048, 256),
                lime::Range<float>(-2048, 2048, 256),
                1,
                finalAverages,
                finalAverages,
                setDigital,
                measure,
                trim,
                digitalModel))
        {
            LMS7002M_LOG(rfsoc,
                lime_LogLevel_Verbose,
                "RxDC offset (digital) I:%5i, Q:%5i, residual %.2f dBFS (sigma %.2f dBFS)",
                static_cast<int>(trim.i),
                static_cast<int>(trim.q),
                to_dbfs(std::abs(trim.dc.mean)),
                to_dbfs(trim.dc.sigma));
        }
        else
        {
            LMS7002M_LOG(rfsoc, lime_LogLevel_Verbose, "%s", "RxDC digital trim failed, left at 0");
            setDigital(0, 0);
        }
    }

    if (trackingWindow != 0)
        ctx->vspa->SetRxDCTracking(ctx->vspa_rx, trackingWindow);
}

/// @brief Rx DC calibration for the other calibration steps, with the transmitter off.
static void limesdrmicro_calibrate_rx_dc(CalibrationContext* ctx, uint8_t channel)
{
    lms7002m_spi_modify_csr(ctx->rfsoc, LMS7002M_EN_G_TRF, 0);
    limesdrmicro_solve_rx_dc(ctx, channel);
    lms7002m_spi_modify_csr(ctx->rfsoc, LMS7002M_EN_G_TRF, 1);
}

static OpStatus lms7002m_calibrate_rx_setup(CalibrationContext* ctx, uint32_t calibrationRF)
{
    lms7002m_context* rfsoc = ctx->rfsoc;
    const uint16_t x0020val = lms7002m_spi_read(rfsoc, 0x0020);

    // use external ADC/DAC
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_OSW_PGA_RBB, 1);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_TSTIN_TBB, 3);

    // Select Tx band for internal loopback
    {
        switch (lms7002m_spi_read_csr(rfsoc, LMS7002M_SEL_PATH_RFE))
        {
        case 2: //LNAL
            lms7002m_spi_modify(rfsoc, 0x0103, 11, 10, 1);
            break;
        case 3: //LNAW
        case 1: //LNAH
            lms7002m_spi_modify(rfsoc, 0x0103, 11, 10, 2);
            break;
        default:
            return OpStatus::Error;
        }
    }

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 2);

    lime_Result status = lime_Result_Success;
    if (lms7002m_spi_read_csr(rfsoc, LMS7002M_PD_LOCH_T2RBUF) == 0) //isTDD
    {
        // TDD: SXT drives Tx and Rx. With both on the same LO the image of the Tx test tone lands exactly on the
        // Rx image frequency, so the Rx IQ search minimises the sum of the uncalibrated Tx and the Rx image and
        // returns wrong values. Calibrate in FDD mode like CalibrateTx does: SXR on the Rx frequency, SXT offset
        // by tx_lo_offset. lms7002m_save_chip_state() at the end restores the SX registers (0x011C-0x0123), i.e. TDD.
        const double rxlo = lms7002m_get_frequency_sx(rfsoc, true);
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LOCH_T2RBUF, 1);
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 1);
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_VCO, 0);
        status = lms7002m_set_frequency_sx(rfsoc, false, rxlo);
        ctx->rx_lo = lms7002m_get_frequency_sx(rfsoc, false);
        if (status == lime_Result_Success)
        {
            lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 2);
            status = lms7002m_set_frequency_sx(rfsoc, true, rxlo - (ctx->adc_rate / 8));
            ctx->tx_lo = lms7002m_get_frequency_sx(rfsoc, true);
        }
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "TDD -> FDD for calibration: RxLO@%.0f, TxLO@%.0f", ctx->rx_lo, ctx->tx_lo);
    }
    else
    {
        //SXR
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 1);
        //check if Rx is tuned
        if (!lms7002m_is_pll_tuned(rfsoc, false))
            return OpStatus::Error;
        const double sxr_lo = lms7002m_get_frequency_sx(rfsoc, false);
        ctx->rx_lo = sxr_lo;

        //SXT
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 2);
        status = lms7002m_set_frequency_sx(rfsoc, true, sxr_lo - (ctx->adc_rate / 8));
        ctx->tx_lo = lms7002m_get_frequency_sx(rfsoc, true);
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "RxLO@%.0f, TxLO@%.0f", sxr_lo, ctx->tx_lo);
    }
    lms7002m_spi_write(rfsoc, 0x0020, x0020val);
    if (status != lime_Result_Success)
        return OpStatus::Error;

    // modifications when calibrating channel B
    lms7002m_enable_mimo_buffers_if_necessary(rfsoc);
    lms7002m_enable_channel_power_controls(rfsoc);
    return OpStatus::Success;
}

// TXPAD loss in dB for a LOSS_MAIN_TXPAD_TRF value: 1 dB steps for 0..10, 2 dB steps above
static float txpad_loss_to_db(int loss)
{
    return loss <= 10 ? loss : 10 + 2 * (loss - 10);
}

// LOSS_MAIN_TXPAD_TRF value for a TXPAD loss in dB, rounded up (more loss)
static int8_t txpad_loss_from_db(float loss_db)
{
    const float loss = loss_db <= 10 ? loss_db : 10 + (loss_db - 10) / 2;
    return static_cast<int8_t>(std::clamp(static_cast<int>(std::ceil(loss)), 0, 31));
}

// Rx loopback gain in dB relative to its maximum for a G_RXLOOPB_RFE value (LMS7002M datasheet)
static float rxloopb_to_db(uint8_t g_rxloopb_rfe)
{
    static constexpr float gain_db[16] = { -40, -24, -17, -14, -11, -9, -7.5, -6.2, -5, -4, -3, -2.4, -1.6, -1, -0.5, 0 };
    return gain_db[std::min<uint8_t>(g_rxloopb_rfe, 15)];
}

// Lowest G_RXLOOPB_RFE value (above 0, which does not follow the table) with at least the given gain
static uint8_t rxloopb_from_db(float gain_db)
{
    uint8_t g = 1;
    while (g < 15 && rxloopb_to_db(g) < gain_db)
        ++g;
    return g;
}

// Sets the TXPAD loss like lms7002m_set_trfpad_db() does: LOSS_LIN and LOSS_MAIN together. Changing only
// LOSS_MAIN gives smaller steps above 10 that flatten out above ~20.
static void set_txpad_loss(lms7002m_context* rfsoc, int8_t loss)
{
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_LOSS_LIN_TXPAD_TRF, loss);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_LOSS_MAIN_TXPAD_TRF, loss);
}

static OpStatus RaiseGainsToOptimalLevel(CalibrationContext* ctx, const uint32_t bandwidth_Hz)
{
    lms7002m_context* rfsoc = ctx->rfsoc;
    const double txToneFreq = ctx->rx_lo - ctx->tx_lo + bandwidth_Hz;

    const double rxMeasureOffset = bandwidth_Hz;
    float target_rssi = -12.0; // dbfs

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 1);

    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Debug,
        ">Gains setup: RxMeasure@%g, TxTone@%g,",
        ctx->rx_lo + rxMeasureOffset,
        ctx->tx_lo + txToneFreq);

    uint8_t cg_iamp = lms7002m_spi_read_csr(rfsoc, LMS7002M_CG_IAMP_TBB);
    int8_t g_lossmain = 15;
    set_txpad_loss(rfsoc, g_lossmain);

    auto tone_generator = ctx->vspa->GetTxToneGenerator(0);
    if (!tone_generator)
        return OpStatus::Error;

    OpStatus status = tone_generator->SetAmplitude(txToneAmplitude);
    const float tone_freq_weight = txToneFreq / ctx->dac_rate;
    status = tone_generator->SetFrequency(tone_freq_weight);

    status = tone_generator->Enabled(true);
    if (status != OpStatus::Success)
    {
        printf("Failed to generate tone\n");
        return status;
    }

    // Measure at the highest Rx loopback gain, where the test tone is furthest above the noise. If that is above
    // the target, lower the gain by what the G_RXLOOPB_RFE table says (it matches the measured steps to ~0.5 dB),
    // keeping the RSSI at or above the target. Otherwise the Tx gains below raise the level further.
    uint8_t g_rxloopb_rfe = 15;
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_G_RXLOOPB_RFE, g_rxloopb_rfe);
    float rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Debug,
        "Initial Rx gains:\tG_RXLOOPB: %2i, CG_IAMP: %2i LOSS_TXPAD: %2i| %s",
        g_rxloopb_rfe,
        cg_iamp,
        g_lossmain,
        rssi_to_string(rssi));
    while (rssi > target_rssi)
    {
        const uint8_t next_rxloopb = rxloopb_from_db(rxloopb_to_db(g_rxloopb_rfe) - (rssi - target_rssi));
        if (next_rxloopb >= g_rxloopb_rfe)
            break;
        g_rxloopb_rfe = next_rxloopb;
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_G_RXLOOPB_RFE, g_rxloopb_rfe);
        rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "G_RXLOOPB: %2i, | %s", g_rxloopb_rfe, rssi_to_string(rssi));
    }

    // Calculate the TXPAD loss from the missing gain instead of stepping it down one by one. The TXPAD loss is
    // 1 dB per step for 0..10 and 2 dB per step above 10 (see lms7002m_set_trfpad_db()). The steps measure a little
    // less near 0, so the value is recalculated from each new measurement; every pass lowers it by at least one.
    // It is rounded towards more loss so the RSSI does not overshoot the target.
    while (rssi < target_rssi && g_lossmain > 0)
    {
        const float loss_db = txpad_loss_to_db(g_lossmain) - (target_rssi - rssi);
        int8_t next_lossmain = txpad_loss_from_db(loss_db);
        if (next_lossmain >= g_lossmain)
            next_lossmain = g_lossmain - 1; // the model is off by less than a step, go on by one
        g_lossmain = next_lossmain;
        set_txpad_loss(rfsoc, g_lossmain);
        rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "LOSS_TXPAD: %2i, | %s", g_lossmain, rssi_to_string(rssi));
    }

    // The TBB output current scales linearly with CG_IAMP, so a step from a to b should raise the RSSI by
    // 20*log10(b/a) dB. The target might not be reachable, then raising CG_IAMP up to its maximum only drives the
    // Tx into compression. Stop as soon as a step gains less than half of what it should, and go back to the
    // previous value, which was still in the linear range.
    target_rssi = -17.0; // dBFS
    while (rssi < target_rssi)
    {
        const int step = cg_iamp > 57 ? 1 : 2;
        const uint8_t next_cg_iamp = cg_iamp + step;
        if (next_cg_iamp > 63)
            break;
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_CG_IAMP_TBB, next_cg_iamp);
        const float next_rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
        const float gain = next_rssi - rssi;
        const float expected_gain = cg_iamp > 0 ? 20 * std::log10(static_cast<float>(next_cg_iamp) / cg_iamp) : 6.0f;
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Debug,
            "CG_IAMP_TBB: %2i, | %s (%+.2f dB, expected %+.2f dB)",
            next_cg_iamp,
            rssi_to_string(next_rssi),
            gain,
            expected_gain);
        if (gain < expected_gain / 2)
        {
            lms7002m_spi_modify_csr(rfsoc, LMS7002M_CG_IAMP_TBB, cg_iamp);
            LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "CG_IAMP_TBB: diminishing returns, staying at %2i", cg_iamp);
            break;
        }
        cg_iamp = next_cg_iamp;
        rssi = next_rssi;
    }

    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Debug,
        "Adjusted gains: G_RXLOOPB: %2i, CG_IAMP: %2i | %s",
        lms7002m_spi_read_csr(rfsoc, LMS7002M_G_RXLOOPB_RFE),
        lms7002m_spi_read_csr(rfsoc, LMS7002M_CG_IAMP_TBB),
        rssi_to_string(rssi));

    tone_generator->Enabled(false);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 0);

    const float expectedRSSI_level = -30.0;
    const float failureRSSI_level = -50.0;
    if (rssi < expectedRSSI_level)
    {
        char expectedRSSI_string[32];
        strcpy(expectedRSSI_string, rssi_to_string(expectedRSSI_level));
        LMS7002M_LOG(rfsoc,
            rssi > failureRSSI_level ? lime_LogLevel_Warning : lime_LogLevel_Error,
            "%s: Low calibration test signal level %s, expected to be more than %s."
            " Calibration results might be impacted. Try re-calibrating or adjusting the RX gains.",
            __func__,
            rssi_to_string(rssi),
            expectedRSSI_string);
    }
    return rssi > failureRSSI_level ? OpStatus::Success : OpStatus::Error;
}

static OpStatus la9310_calibrate_iq_imbalance(CalibrationContext* ctx, bool isTx, double calibrationRF)
{
    double txToneFreq;
    double rxMeasureOffset;
    if (isTx)
    {
        txToneFreq = calibrationRF;
        rxMeasureOffset = ctx->tx_lo - ctx->rx_lo - txToneFreq;
    }
    else
    {
        txToneFreq = (ctx->rx_lo + calibrationRF) - ctx->tx_lo;
        rxMeasureOffset = -calibrationRF;
    }
    lms7002m_context* rfsoc = ctx->rfsoc;

    const char* const dirName = isTx ? "Tx" : "Rx";
    LMS7002M_LOG(
        rfsoc, lime_LogLevel_Debug, ">%s QEC setup: RxMeasure@%+g, TxTestSignal@%+g", dirName, rxMeasureOffset, txToneFreq);

    std::shared_ptr<IQuadratureErrorCorrector> iqcorr =
        isTx ? ctx->vspa->GetTxQEC(ctx->vspa_tx) : ctx->vspa->GetRxQEC(ctx->vspa_rx);
    iqcorr->SetImbalance(0, 0);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 1);

    auto tone_generator = ctx->vspa->GetTxToneGenerator(0);
    if (!tone_generator)
        return OpStatus::Error;

    OpStatus status = tone_generator->SetAmplitude(txToneAmplitude);
    const float tone_freq_weight = txToneFreq / ctx->dac_rate;
    status = tone_generator->SetFrequency(tone_freq_weight);
    status = tone_generator->Enabled(true);
    if (status != OpStatus::Success)
    {
        printf("Failed to generate tone\n");
        return status;
    }

    {
        // The image keeps its phase from one DFT to the next (CalcFFT() references them to the PHY timer), and for small
        // imbalances it is close to linear in the gain and phase corrections: solve them from its complex value, as the
        // DC is. Steps of 0.5 dB and 2 deg move it ~-43 and ~-47 dBFS against the -12 dBFS tone, well above the noise.
        // The Rx QEC applies before the DFT, as on the streamed samples.
        const char* const qecName = isTx ? "TxQEC" : "RxQEC";
        auto measure = [ctx, rxMeasureOffset](int averages) { return la9310_measure_complex(ctx, rxMeasureOffset, averages); };
        auto setImbalance = [&iqcorr](float gain, float phase) { iqcorr->SetImbalance(gain, phase); };
        const lime::Range<float> gainRange = iqcorr->GetGainRange();
        const lime::Range<float> phaseRange = iqcorr->GetPhaseRange();
        DCResult best{};
        DCLinearModel model{};
        if (dc_solve_zero(rfsoc,
                qecName,
                lime::Range<float>(gainRange.min, gainRange.max, 0.5f),
                lime::Range<float>(phaseRange.min, phaseRange.max, 2.0f),
                0,
                4,
                32,
                setImbalance,
                measure,
                best,
                model))
        {
            LMS7002M_LOG(rfsoc,
                lime_LogLevel_Verbose,
                "QEC gain: %g db, phase: %g deg, image %.2f dBFS (sigma %.2f dBFS)",
                best.i,
                best.q,
                to_dbfs(std::abs(best.dc.mean)),
                to_dbfs(best.dc.sigma));
            lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 0);
            return tone_generator->Enabled(false);
        }
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Warning,
            "%s: the image's complex value does not solve (firmware whose DFTs do not keep the phase?), searching the "
            "lowest power",
            qecName);
        iqcorr->SetImbalance(0, 0);
    }

    float lastPhase = 0;
    float lastGain = 0;

    LMS7002M_LOG(
        ctx->rfsoc, lime_LogLevel_Verbose, "QEC gain range [%g:%g]", iqcorr->GetGainRange().min, iqcorr->GetGainRange().max);
    lastGain = bisection_find_min_rssi2(
        iqcorr->GetGainRange(),
        [&iqcorr, &lastPhase](float value) { iqcorr->SetImbalance(value, lastPhase); },
        [&ctx, rxMeasureOffset]() { return la9310_get_rssi_dbfs(ctx, rxMeasureOffset); });
    LMS7002M_LOG(ctx->rfsoc,
        lime_LogLevel_Verbose,
        "QEC gain: %g db, (RSSI: %f dBFS)",
        lastGain,
        la9310_get_rssi_dbfs(ctx, rxMeasureOffset));

    LMS7002M_LOG(
        ctx->rfsoc, lime_LogLevel_Verbose, "QEC phase range [%g:%g]", iqcorr->GetPhaseRange().min, iqcorr->GetPhaseRange().max);
    lastPhase = bisection_find_min_rssi2(
        iqcorr->GetPhaseRange(),
        [&iqcorr, &lastGain](float value) { iqcorr->SetImbalance(lastGain, value); },
        [&ctx, rxMeasureOffset]() { return la9310_get_rssi_dbfs(ctx, rxMeasureOffset); });
    LMS7002M_LOG(
        ctx->rfsoc, lime_LogLevel_Verbose, "QEC phase: %g, (RSSI: %f dBFS)", lastPhase, la9310_get_rssi_dbfs(ctx, rxMeasureOffset));

    // repeat gain search again, just around the last found value
    auto gainLocalRange = iqcorr->GetGainRange();
    float gainSpan = (gainLocalRange.max - gainLocalRange.min) / 16;
    gainLocalRange.min = std::clamp(lastGain - gainSpan / 2, gainLocalRange.min, gainLocalRange.max);
    gainLocalRange.max = std::clamp(lastGain + gainSpan / 2, gainLocalRange.min, gainLocalRange.max);
    LMS7002M_LOG(ctx->rfsoc, lime_LogLevel_Verbose, "QEC gain range [%g:%g]", gainLocalRange.min, gainLocalRange.max);
    lastGain = bisection_find_min_rssi2(
        gainLocalRange,
        [&iqcorr, &lastPhase](float value) { iqcorr->SetImbalance(value, lastPhase); },
        [&ctx, rxMeasureOffset]() { return la9310_get_rssi_dbfs(ctx, rxMeasureOffset); });
    LMS7002M_LOG(ctx->rfsoc,
        lime_LogLevel_Verbose,
        "QEC gain: %g db, (RSSI: %f dBFS)",
        lastGain,
        la9310_get_rssi_dbfs(ctx, rxMeasureOffset));

    // repeat phase search again, just around the last found value
    auto phaseLocalRange = iqcorr->GetPhaseRange();
    float phaseSpan = (phaseLocalRange.max - phaseLocalRange.min) / 16;
    phaseLocalRange.min = std::clamp(lastPhase - phaseSpan / 2, phaseLocalRange.min, phaseLocalRange.max);
    phaseLocalRange.max = std::clamp(lastPhase + phaseSpan / 2, phaseLocalRange.min, phaseLocalRange.max);
    LMS7002M_LOG(ctx->rfsoc, lime_LogLevel_Verbose, "QEC phase range [%g:%g]", phaseLocalRange.min, phaseLocalRange.max);
    lastPhase = bisection_find_min_rssi2(
        phaseLocalRange,
        [&iqcorr, &lastGain](float value) { iqcorr->SetImbalance(lastGain, value); },
        [&ctx, rxMeasureOffset]() { return la9310_get_rssi_dbfs(ctx, rxMeasureOffset); });
    LMS7002M_LOG(
        ctx->rfsoc, lime_LogLevel_Verbose, "QEC phase: %g, (RSSI: %f dBFS)", lastPhase, la9310_get_rssi_dbfs(ctx, rxMeasureOffset));

    iqcorr->SetImbalance(lastGain, lastPhase);

    const float rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
    LMS7002M_LOG(ctx->rfsoc, lime_LogLevel_Verbose, "QEC gain: %g db, phase: %g deg, (RSSI: %f dBFS)", lastGain, lastPhase, rssi);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 0);

    status = tone_generator->Enabled(false);
    return status;
}

static void SetupInternalLoopbackForRx(lms7002m_context* rfsoc)
{
    spi_batch_t batch;
    spi_batch_init(&batch);

    if (lms7002m_spi_read_csr(rfsoc, LMS7002M_SEL_PATH_RFE) == 2)
    {
        spi_batch_modify_csr(&batch, LMS7002M_PD_RLOOPB_2_RFE, 0);
        spi_batch_modify_csr(&batch, LMS7002M_EN_INSHSW_LB2_RFE, 0);
    }
    else
    {
        spi_batch_modify_csr(&batch, LMS7002M_PD_RLOOPB_1_RFE, 0);
        spi_batch_modify_csr(&batch, LMS7002M_EN_INSHSW_LB1_RFE, 0);
    }
    spi_batch_modify_csr(&batch, LMS7002M_EN_LOOPB_TXPAD_TRF, 1);
    lms7002m_spi_batch_flush(&batch, rfsoc);
}

OpStatus LimeSDR_Micro::CalibrateRx(uint8_t channel)
{
    CalibrationContext context;
    context.vspa = iqstreamer.get();
    float sampleRate = GetSampleRate(0, TRXDir::Rx, 0, nullptr);
    context.adc_rate = sampleRate;
    context.dac_rate = sampleRate;
    context.rfsoc = mLMSChips[0]->mC_impl;
    lms7002m_context* rfsoc = context.rfsoc;
    const uint16_t x0020val = lms7002m_spi_read(rfsoc, 0x0020); //remember used channel
    // const uint16_t channel = (x0020val & 0x3) == 1 ? 0 : 1;
    context.vspa_rx = ApiToVSPARxChannel(channel);
    context.vspa_tx = ApiToVSPATxChannel(channel);

    context.tx_lo = 0;
    context.rx_lo = lms7002m_get_frequency_sx(rfsoc, false);

    const bool dcOnly = false;
    const uint32_t bandwidthRF = 5e6;
    const double calibrationRF = bandwidthRF / calibUserBwDivider;

    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Verbose,
        "Rx calibrate ch.%s @ %lu Hz, BW: %u Hz, RF input: %s, PGA: %i, LNA: %i, TIA: %i",
        (x0020val & 0x3) == 1 ? "A" : "B",
        static_cast<uint64_t>(context.rx_lo),
        bandwidthRF,
        get_lna_name(lms7002m_spi_read_csr(rfsoc, LMS7002M_SEL_PATH_RFE)),
        lms7002m_spi_read_csr(rfsoc, LMS7002M_G_PGA_RBB),
        lms7002m_spi_read_csr(rfsoc, LMS7002M_G_LNA_RFE),
        lms7002m_spi_read_csr(rfsoc, LMS7002M_G_TIA_RFE));
    lms7002m_save_chip_state(rfsoc, false);

    context.vspa->GetRxQEC(context.vspa_rx)->SetImbalance(0, 0);
    OpStatus status = lms7002m_calibrate_rx_setup(&context, calibrationRF);
    if (status != OpStatus::Success)
        goto RxCalibrationEndStage;

    limesdrmicro_calibrate_rx_dc(&context, channel);

    if (dcOnly)
        goto RxCalibrationEndStage;

    SetupInternalLoopbackForRx(rfsoc);

    status = RaiseGainsToOptimalLevel(&context, calibrationRF);
    if (status != OpStatus::Success)
        goto RxCalibrationEndStage;

    status = la9310_calibrate_iq_imbalance(&context, false, calibrationRF);

RxCalibrationEndStage: {
    lms7002m_save_chip_state(rfsoc, true);
    lms7002m_spi_write(rfsoc, 0x0020, x0020val);
    if (status != OpStatus::Success)
    {
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s", "Rx calibration failed");
        return status;
    }
}
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_DCMODE, 1);
    if (x0020val & 0x1)
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_DCDAC_RXA, 0);
    else
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_DCDAC_RXB, 0);
    LMS7002M_LOG(rfsoc, lime_LogLevel_Verbose, "%s", "Rx calibration finished");
    return ResultToStatus(lime_Result_Success);
}

void LimeSDR_Micro::CalibrateRxDCWithTx(uint8_t channel)
{
    CalibrationContext context{};
    context.vspa = iqstreamer.get();
    context.adc_rate = GetSampleRate(0, TRXDir::Rx, 0, nullptr);
    context.dac_rate = context.adc_rate;
    context.rfsoc = mLMSChips[0]->mC_impl;
    context.vspa_rx = ApiToVSPARxChannel(channel);
    context.vspa_tx = ApiToVSPATxChannel(channel);
    lms7002m_context* rfsoc = context.rfsoc;

    // An idle DAC holds the last sample it transmitted. Play zeros, so that only the leakage of the idle transmitter is
    // measured. Stopping the generator also gives the restored LOs and gains time to settle.
    if (auto tone_generator = context.vspa->GetTxToneGenerator(0))
    {
        tone_generator->SetAmplitude(0);
        tone_generator->Enabled(true);
        tone_generator->Enabled(false);
    }

    const uint16_t x0020val = lms7002m_spi_read(rfsoc, 0x0020);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, channel == 0 ? 1 : 2);
    limesdrmicro_solve_rx_dc(&context, channel);
    lms7002m_spi_write(rfsoc, 0x0020, x0020val);
    mRxDCCalibrated.at(channel) = true;
}

static OpStatus SetupInternalLoopbackForTx(lms7002m_context* rfsoc)
{
    // Select Rx LNA for loopback
    const uint8_t sel_band1_2_trf = lms7002m_spi_read_bits(rfsoc, 0x0103, 11, 10);
    if (sel_band1_2_trf != 0x1 && sel_band1_2_trf != 0x2) //BAND1
    {
        LMS7002M_LOG(rfsoc, lime_LogLevel_Error, "%s", "Tx Calibration: band not selected");
        return OpStatus::Error;
    }

    spi_batch_t batch;
    spi_batch_init(&batch);
    spi_batch_modify_csr(&batch, LMS7002M_SEL_PATH_RFE, sel_band1_2_trf + 1);
    spi_batch_modify(&batch, 0x010C, 6, 5, sel_band1_2_trf ^ 0x3);
    spi_batch_modify(&batch, 0x010D, 4, 3, sel_band1_2_trf ^ 0x3);
    spi_batch_modify_csr(&batch, LMS7002M_EN_LOOPB_TXPAD_TRF, 1);
    lms7002m_spi_batch_flush(&batch, rfsoc);

    return OpStatus::Success;
}

static OpStatus lms7002m_calibrate_tx_setup(CalibrationContext* ctx, uint32_t bandwidthRF)
{
    lms7002m_context* rfsoc = ctx->rfsoc;
    const uint16_t x0020val = lms7002m_spi_read(rfsoc, 0x0020);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_EN_DIR_TRF, 0);
    // use external ADC/DAC
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_OSW_PGA_RBB, 1);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_TSTIN_TBB, 3);

    SetupInternalLoopbackForTx(rfsoc);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 2);

    lime_Result status = lime_Result_Success;
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LOCH_T2RBUF, 1);

    // SXT
    const double sxt_lo = lms7002m_get_frequency_sx(rfsoc, true);
    ctx->tx_lo = sxt_lo;

    // SXR
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_MAC, 1);
    const double sxr_lo = sxt_lo - (ctx->dac_rate / 8);
    status = lms7002m_set_frequency_sx(rfsoc, false, sxr_lo);
    ctx->rx_lo = lms7002m_get_frequency_sx(rfsoc, false);
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "RxLO@%.0f, TxLO@%.0f", ctx->rx_lo, sxt_lo);

    lms7002m_spi_write(rfsoc, 0x0020, x0020val);
    if (status != lime_Result_Success)
        return OpStatus::Error;

    // modifications when calibrating channel B
    lms7002m_enable_mimo_buffers_if_necessary(rfsoc);
    lms7002m_enable_channel_power_controls(rfsoc);
    return OpStatus::Success;
}

static OpStatus RaiseRxGainToOptimalLevel(CalibrationContext* ctx, double txToneFreq)
{
    const double rxMeasureOffset = txToneFreq + ctx->tx_lo - ctx->rx_lo;
    const float saturationLevel = -12.86; // dBFS
    lms7002m_context* rfsoc = ctx->rfsoc;

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 1);

    auto tone_generator = ctx->vspa->GetTxToneGenerator(0);
    OpStatus status = tone_generator->SetAmplitude(txToneAmplitude);
    const float tone_freq_weight = txToneFreq / ctx->dac_rate;
    status = tone_generator->SetFrequency(tone_freq_weight);
    status = tone_generator->Enabled(true);
    if (status != OpStatus::Success)
        return status;

    uint8_t g_pga = lms7002m_spi_read_csr(rfsoc, LMS7002M_G_PGA_RBB);
    uint8_t g_rfe = lms7002m_spi_read_csr(rfsoc, LMS7002M_G_RXLOOPB_RFE);

    float rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "Receiver saturation search, target level: %s", rssi_to_string(saturationLevel));
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "initial  PGA: %2i, RXLOOPB: %2i, %s", g_pga, g_rfe, rssi_to_string(rssi));

    while (rssi < saturationLevel)
    {
        if (g_rfe < 15)
            ++g_rfe;
        else
            break;

        lms7002m_spi_modify_csr(rfsoc, LMS7002M_G_RXLOOPB_RFE, g_rfe);

        rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);
        printf_dbg_log("g_rfe: %i, rssi: %s\n", g_rfe, rssi_to_string(rssi));
    }

    {
        float rssi_prev = rssi;
        while (g_pga < 25 && g_rfe == 15 && rssi < saturationLevel)
        {
            if (g_pga < 25)
                ++g_pga;
            else
                break;

            lms7002m_spi_modify_csr(rfsoc, LMS7002M_G_PGA_RBB, g_pga);
            rssi = la9310_get_rssi_dbfs(ctx, rxMeasureOffset);

            printf_dbg_log("g_pga: %i, rssi: %s\n", g_pga, rssi_to_string(rssi));

            if (rssi - rssi_prev < 0.9)
                break;

            rssi_prev = rssi;
        }
    }
    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Debug,
        "adjusted PGA: %2i, RXLOOPB: %2i, %s",
        lms7002m_spi_read_csr(rfsoc, LMS7002M_G_PGA_RBB),
        g_rfe,
        rssi_to_string(rssi));

    tone_generator->Enabled(false);

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 0);

    const float expectedRSSI_level = -30.0;
    const float failureRSSI_level = -50;
    if (rssi < expectedRSSI_level)
    {
        char expectedRSSI_string[32];
        strcpy(expectedRSSI_string, rssi_to_string(expectedRSSI_level));
        LMS7002M_LOG(rfsoc,
            rssi > failureRSSI_level ? lime_LogLevel_Warning : lime_LogLevel_Error,
            "Low calibration test signal level %s, expected to be more than %s."
            " Calibration results might be impacted. Try re-calibrating or adjusting the TX gains.",
            rssi_to_string(rssi),
            expectedRSSI_string);
        if (rssi < failureRSSI_level)
            return OpStatus::Error;
    }
    return OpStatus::Success;
}

/// @brief An averaged power measurement of one DFT bin.
struct PowerLevel {
    float mean; ///< power, full scale = 1, as la9310_get_rssi_dbfs() in linear units
    float sigma; ///< standard error of the mean, same units
};

static float power_to_dbfs(float power)
{
    return power > 0 ? 10 * log10(power) : -150;
}

/// @brief Measures the power at freq_offset from the Rx LO, averaging several DFTs.
/// Does not need the phase, unlike la9310_measure_complex(): also for firmware whose DFTs do not keep it.
static PowerLevel la9310_measure_power(CalibrationContext* ctx, double freq_offset, int averages)
{
    const uint32_t fcw = la9310_dft_fcw(ctx, freq_offset);
    float sum = 0;
    float sumSquares = 0;
    int count = 0;
    for (int n = 0; n < averages; ++n)
    {
        complex32f_t value;
        if (!la9310_dft(ctx, fcw, value))
            continue;
        const float power = std::norm(value);
        sum += power;
        sumSquares += power * power;
        ++count;
    }
    if (count == 0)
        return { std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity() };
    const float mean = sum / count;
    const float variance = count > 1 ? std::max(0.0f, sumSquares / count - mean * mean) * count / (count - 1) : 0;
    return { mean, std::sqrt(variance / count) };
}

/// @brief Quadratic model of the power left by a two-control DC corrector, around a center (ci, cq):
/// p(ci + x, cq + y) = p(ci, cq) + bi * x + bq * y + hii * x^2 + 2 * hiq * x * y + hqq * y^2.
/// It is exact for a linear corrector, |dc + gi * i + gq * q|^2 plus the noise floor, and does not need the DC's phase.
struct DCPowerModel {
    float bi, bq; ///< gradient at the center
    float hii, hiq, hqq; ///< curvature, does not depend on the center: |gi|^2, Re(gi * conj(gq)), |gq|^2

    /// @brief The offset (x, y) from the center to the minimum.
    /// @return false if the curvature is not positive definite, so there is no minimum
    bool Solve(float& x, float& y) const
    {
        const float det = hii * hqq - hiq * hiq;
        if (!(hii > 0 && hqq > 0 && det > 0.1f * hii * hqq)) // controls more than ~18 deg from parallel
            return false;
        x = (hiq * bq - hqq * bi) / (2 * det);
        y = (hiq * bi - hii * bq) / (2 * det);
        return true;
    }
    /// @brief The power of the DC (I, Q) away from the minimum, where the corrector cancels it: without the noise floor
    float Leakage(float x, float y) const { return hii * x * x + 2 * hiq * x * y + hqq * y * y; }
};

struct DCPowerResult {
    int16_t i;
    int16_t q;
    PowerLevel measured; ///< at (i, q): the leakage and the noise floor, which hides the leakage close to the minimum
    float minI, minQ; ///< the minimum estimated from the last gradient
    float leakage; ///< leakage power at (i, q) estimated by the model, from its distance to the minimum
};

/// @brief Finds the corrector values (I, Q) that minimize the power of a tone whose phase is not stable between
/// measurements, such as the Tx LO leakage seen through a receiver tuned to another LO. Fits the quadratic power model
/// on a 3x3 grid around (0,0), then refines its minimum with Newton steps: gradients from central differences of
/// smaller steps around the solution, curvature kept from the grid fit. Every measurement is printed to the debug log.
/// The noise floor adds the same power at both sides of a central difference, so the gradients locate the minimum
/// even where the measured power around it is no lower than the floor.
/// @param steps central difference steps of the Newton refinements, the last one repeats until the solution holds
/// @param averages DFTs averaged per measurement of the Newton steps but the last one
/// @param finalAverages DFTs averaged per measurement of the last Newton step, whose gradient gives the result
/// @return false if the model could not be solved
template<typename SetIQ, typename Measure>
static bool dc_solve_min_power(lms7002m_context* rfsoc,
    const char* name,
    int lo,
    int hi,
    int gridStep,
    int gridAverages,
    const std::vector<int>& steps,
    int averages,
    int finalAverages,
    SetIQ&& setIQ,
    Measure&& measure,
    DCPowerResult& result)
{
    auto measureAt = [&](int i, int q, int count) {
        i = std::clamp(i, lo, hi);
        q = std::clamp(q, lo, hi);
        setIQ(static_cast<int16_t>(i), static_cast<int16_t>(q));
        const PowerLevel p = measure(count);
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Debug,
            "%s (%i,%i): %.2f dBFS (sigma %.2f dBFS, %i avg)",
            name,
            i,
            q,
            power_to_dbfs(p.mean),
            power_to_dbfs(p.sigma),
            count);
        return p;
    };

    // 3x3 grid: least squares fit of the six model terms, in closed form for the symmetric grid
    DCPowerModel model{};
    {
        float p[3][3];
        for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
                p[x + 1][y + 1] = measureAt(x * gridStep, y * gridStep, gridAverages).mean;
        const float s = static_cast<float>(gridStep);
        float sumX = 0, sumY = 0, sumXY = 0;
        float colEdges = 0, colCenter = 0, rowEdges = 0, rowCenter = 0;
        for (int x = -1; x <= 1; ++x)
            for (int y = -1; y <= 1; ++y)
            {
                const float v = p[x + 1][y + 1];
                sumX += x * v;
                sumY += y * v;
                sumXY += x * y * v;
                (x == 0 ? colCenter : colEdges) += v;
                (y == 0 ? rowCenter : rowEdges) += v;
            }
        model.bi = sumX / (6 * s);
        model.bq = sumY / (6 * s);
        model.hiq = sumXY / (4 * 2 * s * s);
        model.hii = (colEdges / 6 - colCenter / 3) / (s * s);
        model.hqq = (rowEdges / 6 - rowCenter / 3) / (s * s);
    }
    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Debug,
        "%s model: per I step %.2f dBFS, per Q step %.2f dBFS, %.1f deg apart",
        name,
        power_to_dbfs(model.hii),
        power_to_dbfs(model.hqq),
        std::acos(std::clamp(model.hiq / std::sqrt(std::max(model.hii * model.hqq, 1e-30f)), -1.0f, 1.0f)) * 180 / M_PI);

    float x, y;
    if (!model.Solve(x, y))
    {
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s model has no minimum", name);
        setIQ(0, 0);
        result = { 0, 0, measure(finalAverages), 0, 0, std::numeric_limits<float>::quiet_NaN() };
        return false;
    }
    int ci = std::clamp(static_cast<int>(std::lround(x)), lo, hi);
    int cq = std::clamp(static_cast<int>(std::lround(y)), lo, hi);
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s solution (%.2f,%.2f) -> (%i,%i)", name, x, y, ci, cq);
    float minI = x;
    float minQ = y;

    // Newton steps: only the gradient changes with the center
    constexpr int maxRepeats = 3;
    for (size_t n = 0, repeats = 0; n < steps.size() && repeats < maxRepeats; n = std::min(n + 1, steps.size() - 1))
    {
        const int step = steps[n];
        const bool last = n + 1 == steps.size();
        const int count = last ? finalAverages : averages;
        const float s = static_cast<float>(step);
        const PowerLevel pi1 = measureAt(ci + step, cq, count);
        const PowerLevel pi0 = measureAt(ci - step, cq, count);
        const PowerLevel pq1 = measureAt(ci, cq + step, count);
        const PowerLevel pq0 = measureAt(ci, cq - step, count);
        model.bi = (pi1.mean - pi0.mean) / (2 * s);
        model.bq = (pq1.mean - pq0.mean) / (2 * s);
        if (!model.Solve(x, y))
            break;
        minI = ci + x;
        minQ = cq + y;
        const int ni = std::clamp(ci + static_cast<int>(std::lround(x)), lo, hi);
        const int nq = std::clamp(cq + static_cast<int>(std::lround(y)), lo, hi);
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s Newton step %i: move (%.2f,%.2f) -> (%i,%i)", name, step, x, y, ni, nq);
        if (last && ni == ci && nq == cq)
            break;
        ci = ni;
        cq = nq;
        if (last)
            ++repeats;
    }

    result.i = static_cast<int16_t>(ci);
    result.q = static_cast<int16_t>(cq);
    result.measured = measureAt(ci, cq, finalAverages);
    result.minI = minI;
    result.minQ = minQ;
    result.leakage = model.Leakage(ci - minI, cq - minQ);
    return true;
}

static OpStatus limesdrmicro_calibrate_tx_dc(CalibrationContext* ctx, uint16_t channel, double txToneFreq)
{
    lms7002m_context* rfsoc = ctx->rfsoc;
    LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, ">%s", __func__);

    spi_batch_t batch;
    spi_batch_init(&batch);
    spi_batch_modify_csr(&batch, LMS7002M_PD_LNA_RFE, 1);
    spi_batch_modify_csr(&batch, LMS7002M_EN_G_TRF, 1); // enable transmitter
    spi_batch_modify_csr(&batch, LMS7002M_DCMODE, 1); // Rx DC correctors selection
    lms7002m_spi_batch_flush(&batch, rfsoc);

    std::unique_ptr<IDCCorrector> analogDC = std::make_unique<LMS7002M_DC>(rfsoc, TRXDir::Tx, channel);
    analogDC->Enabled(true);
    analogDC->SetDCOffset(complex16_t(0, 0));

    // The Tx LO leakage, at the Tx LO, seen by the receiver tuned to another LO
    const double rxMeasureOffset = ctx->tx_lo - ctx->rx_lo;

    auto tone_generator = ctx->vspa->GetTxToneGenerator(0);
    OpStatus status = tone_generator->SetAmplitude(txToneAmplitude);
    const float tone_freq_weight = txToneFreq / ctx->dac_rate;
    status = tone_generator->SetFrequency(tone_freq_weight);
    status = tone_generator->Enabled(true);
    if (status != OpStatus::Success)
    {
        LMS7002M_LOG(rfsoc, lime_LogLevel_Error, "%s", "TxDC: failed to generate tone");
        return status;
    }

    const lime::Range<float> range = analogDC->GetRange();

    // The leakage keeps its phase from one DFT to the next (CalcFFT() references them to the PHY timer), so its complex
    // value is solved as the Rx DC's is. The corrector moves it by ~-83 dBFS per code: steps of 128 lift it ~40 dB
    // above the noise of one DFT, and 32 complex averages bring the noise down to ~-90 dBFS.
    auto measureComplex = [ctx, rxMeasureOffset](int averages) { return la9310_measure_complex(ctx, rxMeasureOffset, averages); };
    auto setAnalogF = [&analogDC](float i, float q) {
        analogDC->SetDCOffset(complex16_t(static_cast<int16_t>(i), static_cast<int16_t>(q)));
    };
    DCResult best{};
    DCLinearModel model{};
    const lime::Range<float> steps(range.min, range.max, 128);
    if (dc_solve_zero(rfsoc, "TxDC", steps, steps, 1, 4, 32, setAnalogF, measureComplex, best, model))
    {
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Verbose,
            "TxDC offset (analog) I:%5i, Q:%5i, residual %.2f dBFS (sigma %.2f dBFS), one step %.2f dBFS",
            static_cast<int>(best.i),
            static_cast<int>(best.q),
            to_dbfs(std::abs(best.dc.mean)),
            to_dbfs(best.dc.sigma),
            to_dbfs(model.StepAmplitude()));
        tone_generator->Enabled(false);
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 0);
        return OpStatus::Success;
    }
    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Warning,
        "%s",
        "TxDC: the leakage's complex value does not solve (firmware whose DFTs do not keep the phase?), minimizing its power");
    analogDC->SetDCOffset(complex16_t(0, 0));

    // Without the phase: minimize the power instead
    auto measure = [ctx, rxMeasureOffset](int averages) { return la9310_measure_power(ctx, rxMeasureOffset, averages); };
    auto setAnalog = [&analogDC](int16_t i, int16_t q) { analogDC->SetDCOffset(complex16_t(i, q)); };

    const int lo = static_cast<int>(range.min);
    const int hi = static_cast<int>(range.max);
    constexpr int gridStep = 256;
    constexpr int gridAverages = 4;
    // Measured at the device: a single ±16 gradient of 8 DFTs puts the minimum within ~0.45 code (1 sigma), of 32 DFTs
    // within ~0.3, where the leakage drifts as much between calibrations. Larger steps bias it: the corrector is not
    // exactly linear over ±64 and more.
    const std::vector<int> newtonSteps{ 64, 16 };
    constexpr int newtonAverages = 8;
    constexpr int finalAverages = 32;
    DCPowerResult result{};
    if (dc_solve_min_power(
            rfsoc, "TxDC", lo, hi, gridStep, gridAverages, newtonSteps, newtonAverages, finalAverages, setAnalog, measure, result))
    {
        // At the minimum the measurement is mostly the receiver's noise floor: the model tells the leakage itself
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Verbose,
            "TxDC offset (analog) I:%5i, Q:%5i, minimum at (%.2f,%.2f), leakage %.2f dBFS estimated, "
            "%.2f dBFS measured (sigma %.2f dBFS) with the noise floor",
            result.i,
            result.q,
            result.minI,
            result.minQ,
            power_to_dbfs(result.leakage),
            power_to_dbfs(result.measured.mean),
            power_to_dbfs(result.measured.sigma));
    }
    else
    {
        LMS7002M_LOG(rfsoc, lime_LogLevel_Warning, "%s", "TxDC power model has no minimum, searching I and Q separately");
        const int16_t dci = bisection_find_min_rssi2(
            range, [&analogDC](float value) { analogDC->SetDCI(value); }, [&measure]() { return power_to_dbfs(measure(1).mean); });
        const int16_t dcq = bisection_find_min_rssi2(
            range, [&analogDC](float value) { analogDC->SetDCQ(value); }, [&measure]() { return power_to_dbfs(measure(1).mean); });
        const PowerLevel residual = measure(finalAverages);
        LMS7002M_LOG(rfsoc,
            lime_LogLevel_Verbose,
            "TxDC offset (analog) I:%5i, Q:%5i, %.2f dBFS measured (sigma %.2f dBFS)",
            dci,
            dcq,
            power_to_dbfs(residual.mean),
            power_to_dbfs(residual.sigma));
    }

    tone_generator->Enabled(false);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_LNA_RFE, 0);
    return OpStatus::Success;
}

OpStatus LimeSDR_Micro::CalibrateTx()
{
    CalibrationContext context;
    context.vspa = iqstreamer.get();
    float sampleRate = GetSampleRate(0, TRXDir::Tx, 0, nullptr);
    context.adc_rate = sampleRate;
    context.dac_rate = sampleRate;
    context.rfsoc = mLMSChips[0]->mC_impl;
    lms7002m_context* rfsoc = context.rfsoc;
    const uint16_t x0020val = lms7002m_spi_read(rfsoc, 0x0020); //remember used channel
    const uint16_t channel = (x0020val & 0x3) == 1 ? 0 : 1;

    if (channel > 0)
        return OpStatus::NotSupported;
    context.vspa_rx = ApiToVSPARxChannel(channel);
    context.vspa_tx = ApiToVSPATxChannel(channel);
    context.vspa->GetTxQEC(context.vspa_tx)->SetImbalance(0, 0);

    const uint32_t bandwidthRF = 5e6;
    const double calibrationRF = bandwidthRF / calibUserBwDivider;

    LMS7002M_LOG(rfsoc,
        lime_LogLevel_Verbose,
        "Tx calibrate ch.%s , BW: %u Hz, RF output: %s, LOSS_MAIN:%i IAMP: %i",
        (x0020val & 3) == 0x1 ? "A" : "B",
        bandwidthRF,
        lms7002m_spi_read_csr(rfsoc, LMS7002M_SEL_BAND1_TRF) == 1 ? "BAND1" : "BAND2",
        lms7002m_spi_read_csr(rfsoc, LMS7002M_LOSS_MAIN_TXPAD_TRF),
        lms7002m_spi_read_csr(rfsoc, LMS7002M_CG_IAMP_TBB));

    lms7002m_save_chip_state(rfsoc, false);
    // The chip state does not include the DC correctors' values, and the Rx one is recalibrated for the loopback
    LMS7002M_DC rxDC(rfsoc, TRXDir::Rx, channel);
    const complex16_t rxDCOffset = rxDC.GetDCOffset();
    OpStatus status = lms7002m_calibrate_tx_setup(&context, calibrationRF);
    if (status != OpStatus::Success)
        goto TxCalibrationEnd; //go to ending stage to restore registers

    status = RaiseRxGainToOptimalLevel(&context, calibrationRF);
    if (status != OpStatus::Success)
        goto TxCalibrationEnd;

    limesdrmicro_calibrate_rx_dc(&context, channel);

    limesdrmicro_calibrate_tx_dc(&context, channel, calibrationRF);

    status = la9310_calibrate_iq_imbalance(&context, true, calibrationRF);
TxCalibrationEnd: {
    lms7002m_save_chip_state(rfsoc, true);
    rxDC.SetDCOffset(rxDCOffset);
    lms7002m_spi_write(rfsoc, 0x0020, x0020val);
    if (status != OpStatus::Success)
    {
        if (auto tone_generator = context.vspa->GetTxToneGenerator(0))
            tone_generator->Enabled(false); // the failed step may have left it running
        LMS7002M_LOG(rfsoc, lime_LogLevel_Debug, "%s", "Tx calibration failed");
        return status;
    }

    lms7002m_spi_modify_csr(rfsoc, LMS7002M_DCMODE, 1);
    if ((x0020val & 1) == 1)
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_DCDAC_TXA, 0);
    else
        lms7002m_spi_modify_csr(rfsoc, LMS7002M_PD_DCDAC_TXB, 0);
    return OpStatus::Success;
}
}

} // namespace lime
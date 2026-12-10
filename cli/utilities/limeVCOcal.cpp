// limeVCOcal - LMS7002M SX and CGEN VCO CSW_VCO characterization and prediction model generation
//
// Typical flow:
//   limeVCOcal -i --scan scan.csv            measure comparator response for all CSW codes across VCO ranges
//   limeVCOcal --fit scan.csv --save m.txt   fit CSW prediction polynomials, print C initializer
//   limeVCOcal --bench --model m.txt         compare tuning time with and without prediction
// SX bias current compensation, scan at several ICT_VCO values and fit them together:
//   limeVCOcal -i --scan sx.csv --ict 128,160,192,220,255
// Quick SX model of a single board: only frequencies locking at CSW 16k-1/16k boundaries (narrowest locking range),
// window of codes around the built-in model prediction, polynomial fit with built-in bit weights:
//   limeVCOcal -i --scan quick.csv --quick --ict 192,220,255
//   limeVCOcal --fit quick.csv --fixed-weights --save board.txt --eval dense.csv
// CGEN VCO, add --cgen to the commands above:
//   limeVCOcal -i --cgen --scan ict16.csv --step 5e6 --margin 400e6 --ict 16   repeat for several ICT_VCO_CGEN values
//   limeVCOcal --cgen --fit ict8.csv,ict16.csv,ict24.csv,ict31.csv            fits bias current compensation too
//   limeVCOcal --cgen --bench --step 2.5e6 --random  CGEN frequency hops, legacy vs prediction written with dividers
// Quick CGEN model, only the VCO frequencies used by sample rates that are multiples of 7.68 Msps:
//   limeVCOcal -i --cgen --scan quick.csv --quick --ict 8,16,24,31
//   limeVCOcal --cgen --fit quick.csv --fixed-weights --eval ict16.csv  fit and check against a dense scan
// Store models in the device (LimeSDR-Micro EEPROM), the device uses them instead of the built-in defaults:
//   limeVCOcal --store --model board.txt [--sx rx|tx]      SX models
//   limeVCOcal --store --cgen --model cgen.txt             CGEN model
//   limeVCOcal --erase-stored [--cgen]                     back to the built-in defaults

#include "limesuiteng/DeviceHandle.h"
#include "limesuiteng/DeviceRegistry.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/ToString.h"

#include "limesuiteng/embedded/lms7002m/lms7002m.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "args.hxx"
#include "common.h"

using namespace lime;
using namespace std::literals::string_literals;

namespace {

const uint64_t VCO_min_frequency[3] = { 3800000000, 4961000000, 6306000000 };
const uint64_t VCO_max_frequency[3] = { 5222000000, 6754000000, 7714000000 };
const char* const vcoNames[] = { "VCOL", "VCOM", "VCOH" };
const uint64_t CGEN_VCO_min_frequency = 1930000000;
const uint64_t CGEN_VCO_max_frequency = 2940000000;

// Sample rates that are multiples of 7.68 Msps (and their power of two fractions) set CGEN to
// fs * 4 * 2^k = m * 30.72 MHz. CGEN VCO runs at 2 * (DIV_OUTCH_CGEN + 1) times that, so it lands only on multiples of
// 61.44 MHz: e.g. 15.36, 30.72, 61.44 and 122.88 Msps all use 1966.08 MHz. Quick characterization measures all of the
// multiples within the VCO range, which also covers the range evenly for the polynomial fit.
std::vector<uint64_t> CgenQuickFrequencies()
{
    const uint64_t step = 61440000;
    std::vector<uint64_t> freqs;
    for (uint64_t f = (CGEN_VCO_min_frequency / step + 1) * step; f < CGEN_VCO_max_frequency; f += step)
        freqs.push_back(f);
    return freqs;
}

struct SPIContext {
    SDRDevice* device;
    uint32_t chipSelect;
    uint64_t transfers;
    uint64_t cswWrites; // transactions writing CSW_VCO_CGEN or CSW_VCO register
};

int spi16_transact(const uint32_t* mosi, uint32_t* miso, uint32_t count, void* userData)
{
    auto* ctx = static_cast<SPIContext*>(userData);
    // embedded library places address in upper 16 bits for both reads and writes,
    // device SPI interface expects plain address for reads
    std::vector<uint32_t> tx(mosi, mosi + count);
    bool cswWrite = false;
    for (auto& w : tx)
        if ((w & (1u << 31)) == 0)
            w >>= 16;
        else
            cswWrite |= ((w >> 16) & 0x7FFF) == 0x008B || ((w >> 16) & 0x7FFF) == 0x0121;
    ctx->cswWrites += cswWrite;
    std::vector<uint32_t> rx(count, 0);
    OpStatus status = ctx->device->SPI(ctx->chipSelect, tx.data(), rx.data(), count);
    ctx->transfers += count;
    if (miso)
        for (uint32_t i = 0; i < count; ++i)
            miso[i] = rx[i] & 0xFFFF;
    return status == OpStatus::Success ? 0 : -1;
}

int g_logLevel = 3;
void log_hook(int level, const char* message, void*)
{
    if (level <= g_logLevel)
        std::cerr << message << std::endl;
}

using ModelSet = std::array<std::array<lms7002m_vco_csw_model, 3>, 2>; // [SXR,SXT][VCO]

// ---------------------------------------------------------------------------------------------
// Fitting (host side, floating point)

struct ScanRow {
    int sx; // 0 - SXR, 1 - SXT, 2 - CGEN
    int vco;
    uint64_t freq;
    std::string cmphl;
    int ict; // ICT_VCO or ICT_VCO_CGEN from scan file header, -1 if unknown
};

constexpr int CGEN_ICT_REF = 16; // ICT_VCO_CGEN default, CGEN polynomial is fitted for it
constexpr int SX_ICT_REF = 220; // ICT_VCO used by LimeSDR XTRX and Mini, SX polynomials are fitted for it
int IctRef(int sx)
{
    return sx == 2 ? CGEN_ICT_REF : SX_ICT_REF;
}

std::vector<ScanRow> LoadScan(const std::string& filename)
{
    std::vector<ScanRow> rows;
    std::ifstream in(filename);
    std::string line;
    int ict = -1;
    const std::string ictTag = "# CGEN ICT_VCO_CGEN=";
    const std::string sxIctTag = "# SX ICT_VCO=";
    while (std::getline(in, line))
    {
        if (line.compare(0, ictTag.size(), ictTag) == 0)
            ict = std::stoi(line.substr(ictTag.size()));
        if (line.compare(0, sxIctTag.size(), sxIctTag) == 0)
            ict = std::stoi(line.substr(sxIctTag.size()));
        if (line.empty() || line[0] == '#' || line[0] == 's')
            continue;
        std::stringstream ss(line);
        std::string sx, vco, freq, cmphl;
        std::getline(ss, sx, ',');
        std::getline(ss, vco, ',');
        std::getline(ss, freq, ',');
        std::getline(ss, cmphl, ',');
        if (cmphl.size() != 256)
            continue;
        rows.push_back({ sx == "T" ? 1 : (sx == "C" ? 2 : 0), std::stoi(vco), std::stoull(freq), cmphl, ict });
    }
    return rows;
}

// widest continuous locking interval, at least minWidth codes wide
bool WidestLock(const std::string& cmphl, int& low, int& high, int minWidth = 1)
{
    low = 0;
    high = -1;
    for (int i = 0; i < 256; ++i)
    {
        if (cmphl[i] != '2')
            continue;
        int j = i;
        while (j + 1 < 256 && cmphl[j + 1] == '2')
            ++j;
        if (j - i > high - low)
        {
            low = i;
            high = j;
        }
        i = j;
    }
    return high - low + 1 >= minWidth;
}

// Locking interval touches the end of the code range or unmeasured codes ('.', quick scans measure a window only),
// its true extent is unknown
bool Clipped(const std::string& cmphl, int low, int high)
{
    return low == 0 || high == 255 || cmphl[low - 1] == '.' || cmphl[high + 1] == '.';
}

// solves A x = b, A is NxN, gaussian elimination with partial pivoting
std::vector<double> Solve(std::vector<std::vector<double>> A, std::vector<double> b)
{
    const size_t N = b.size();
    for (size_t i = 0; i < N; ++i)
    {
        size_t pivot = i;
        for (size_t r = i + 1; r < N; ++r)
            if (std::fabs(A[r][i]) > std::fabs(A[pivot][i]))
                pivot = r;
        std::swap(A[i], A[pivot]);
        std::swap(b[i], b[pivot]);
        for (size_t r = 0; r < N; ++r)
        {
            if (r == i)
                continue;
            const double f = A[r][i] / A[i][i];
            for (size_t c = i; c < N; ++c)
                A[r][c] -= f * A[i][c];
            b[r] -= f * b[i];
        }
    }
    std::vector<double> x(N);
    for (size_t i = 0; i < N; ++i)
        x[i] = b[i] / A[i][i];
    return x;
}

struct FitOptions {
    int minWidth = 1; ///< locking intervals narrower than this are treated as comparator glitches and ignored
    /// use bit weights of this model instead of fitting them, for sparse data that does not constrain the weights
    const lms7002m_vco_csw_model* fixedWeights = nullptr;
};

// Evaluates integer model on scan data: how often predicted code locks directly, and distance from the locking
// interval edge. Reports per ICT_VCO_CGEN if data has several.
void EvaluateModel(
    const std::vector<ScanRow>& rows, int sx, int vco, const std::string& name, const lms7002m_vco_csw_model& m, int minWidth)
{
    std::vector<int> icts;
    uint64_t fmin = UINT64_MAX, fmax = 0;
    for (const auto& r : rows)
    {
        int low, high;
        if (r.sx != sx || r.vco != vco || !WidestLock(r.cmphl, low, high, minWidth))
            continue;
        if (std::find(icts.begin(), icts.end(), r.ict) == icts.end())
            icts.push_back(r.ict);
        fmin = std::min(fmin, r.freq);
        fmax = std::max(fmax, r.freq);
    }
    std::sort(icts.begin(), icts.end());

    int hits = 0, count = 0, marginHist[4] = { 0 };
    for (int ict : icts)
    {
        int ictHits = 0, ictCount = 0, ictMargin[4] = { 0 };
        for (const auto& r : rows)
        {
            int low, high;
            if (r.sx != sx || r.vco != vco || r.ict != ict || !WidestLock(r.cmphl, low, high, minWidth))
                continue;
            const uint8_t ict = r.ict < 0 ? IctRef(sx) : r.ict;
            const int16_t p = sx == 2 ? lms7002m_predict_cgen_vco_csw(&m, r.freq, ict) : lms7002m_predict_vco_csw(&m, r.freq, ict);
            if (p >= 0 && p <= 255 && r.cmphl[p] == '.')
                continue; // quick scan, prediction outside of the measured window: unknown
            ++ictCount;
            if (p < 0 || p > 255 || r.cmphl[p] != '2')
                continue;
            ++ictHits;
            low = p;
            high = p;
            while (low > 0 && r.cmphl[low - 1] == '2')
                --low;
            while (high < 255 && r.cmphl[high + 1] == '2')
                ++high;
            if (Clipped(r.cmphl, low, high))
                continue;
            ++ictMargin[std::min(3, std::min(p - low, high - p))];
        }
        if (icts.size() > 1)
            std::cerr << name << " ICT " << ict << ": " << ictCount << " points, direct lock " << std::fixed << std::setprecision(1)
                      << 100.0 * ictHits / ictCount << "%, edge margin 0/1/2/3+: " << ictMargin[0] << '/' << ictMargin[1] << '/'
                      << ictMargin[2] << '/' << ictMargin[3] << std::defaultfloat << std::setprecision(6) << std::endl;
        hits += ictHits;
        count += ictCount;
        for (int i = 0; i < 4; ++i)
            marginHist[i] += ictMargin[i];
    }
    if (count == 0)
    {
        std::cerr << name << ": no locking data" << std::endl;
        return;
    }
    std::cerr << name << ": " << count << " points, " << fmin / 1e6 << "-" << fmax / 1e6 << " MHz, direct lock " << std::fixed
              << std::setprecision(1) << 100.0 * hits / count << "%, edge margin 0/1/2/3+: " << marginHist[0] << '/'
              << marginHist[1] << '/' << marginHist[2] << '/' << marginHist[3] << std::defaultfloat << std::setprecision(6)
              << std::endl;
}

// Bias current shift terms g(t) + p*d + q*d^2 + r*d*t, d = ict - ict_ref, fitted to the locking interval centers of scans
// at other bias currents, with weights and g(t) of the model already fitted at the reference bias current.
// Only frequencies within the reference fit range are used: at low bias currents the VCO locks beyond its normal
// range, where the locking range does not follow the shift (e.g. VCOM at ICT_VCO 96..128). Outliers are rejected.
void FitIctShift(
    const std::vector<ScanRow>& rows, int sx, int vco, const std::string& name, lms7002m_vco_csw_model& m, int minWidth)
{
    struct Point {
        double d, t, r;
    };
    const double halfSpan = std::ldexp(1.0, 47) / m.t_scale;
    std::vector<Point> points;
    for (const auto& row : rows)
    {
        int low, high;
        if (row.sx != sx || row.vco != vco || row.ict < 0 || row.ict == m.ict_ref || !WidestLock(row.cmphl, low, high, minWidth) ||
            Clipped(row.cmphl, low, high))
            continue;
        const double t = (static_cast<double>(row.freq) - m.center_mhz * 1e6) / halfSpan;
        if (std::fabs(t) > 1.0)
            continue;
        double eLow = 1e9, eHigh = -1e9;
        for (int csw = low; csw <= high; ++csw)
        {
            const double e = lms7002m_vco_csw_effective(&m, csw) / 256.0;
            eLow = std::min(eLow, e);
            eHigh = std::max(eHigh, e);
        }
        double g = 0;
        for (int k = 3; k >= 0; --k)
            g = g * t + m.coef[k] / 256.0;
        points.push_back({ static_cast<double>(row.ict - m.ict_ref), t, (eLow + eHigh) / 2 - g });
    }
    if (points.size() < 8)
    {
        std::cerr << name << ": not enough data at other bias currents, bias current compensation not fitted" << std::endl;
        return;
    }

    std::vector<double> x(3, 0);
    std::vector<bool> used(points.size(), true);
    auto terms = [](const Point& p) { return std::array<double, 3>{ p.d, p.d * p.d, p.d * p.t }; };
    for (int iteration = 0; iteration < 4; ++iteration)
    {
        std::vector<std::vector<double>> AtA(3, std::vector<double>(3, 0));
        std::vector<double> Atb(3, 0);
        for (size_t i = 0; i < points.size(); ++i)
        {
            if (!used[i])
                continue;
            const auto a = terms(points[i]);
            for (int j = 0; j < 3; ++j)
            {
                for (int k = 0; k < 3; ++k)
                    AtA[j][k] += a[j] * a[k];
                Atb[j] += a[j] * points[i].r;
            }
        }
        x = Solve(AtA, Atb);
        // reject points further than 3 sigma (robust, from median absolute residual), but not closer than 1.5 codes
        std::vector<double> residuals(points.size());
        for (size_t i = 0; i < points.size(); ++i)
        {
            const auto a = terms(points[i]);
            residuals[i] = std::fabs(points[i].r - (x[0] * a[0] + x[1] * a[1] + x[2] * a[2]));
        }
        std::vector<double> sorted = residuals;
        std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
        const double limit = std::max(1.5, 3 * 1.4826 * sorted[sorted.size() / 2]);
        for (size_t i = 0; i < points.size(); ++i)
            used[i] = residuals[i] <= limit;
    }
    const size_t usedCount = std::count(used.begin(), used.end(), true);
    std::cerr << name << ": bias current shift fitted from " << usedCount << "/" << points.size() << " scans, shift(d) = " << x[0]
              << "*d + " << x[1] << "*d^2 + " << x[2] << "*d*t codes" << std::endl;
    for (int k = 0; k < 3; ++k)
        m.ict_coef[k] = std::lround(x[k] * 65536);
}

// Joint least squares fit of CSW bit weights w[0..7] and cubic g(t), such that for every locking code
//   sum(w[bit] * bit(csw)) ~= g(t)
// Scale is fixed by constraint sum(w) = 255, substituted as w7 = 255 - sum(w0..w6).
// Unknowns: w0..w6 (unless fixed), a0..a3
// Cubic is needed, quadratic g(t) leaves S-shaped residual of CGEN, some predictions miss the locking interval.
// Scans made at several ICT_VCO (ICT_VCO_CGEN) values add bias current shift terms, d = ict - IctRef(sx):
//   g(t) + p*d + q*d^2 + r*d*t
// SX locking range shift is concave in d and changes sign at the reference, the linear term is needed.
// If the reference bias current was scanned, weights and g(t) are fitted from it alone, and the shift terms after
// (FitIctShift), so that the erratic locking at low bias currents does not distort the model at the reference.
bool FitModel(const std::vector<ScanRow>& rows,
    int sx,
    int vco,
    const std::string& name,
    lms7002m_vco_csw_model& m,
    const FitOptions& opt = {})
{
    std::memset(&m, 0, sizeof(m));

    std::vector<const ScanRow*> sel;
    std::vector<int> widths;
    uint64_t fmin = UINT64_MAX, fmax = 0;
    for (const auto& r : rows)
    {
        int low, high;
        if (r.sx != sx || r.vco != vco || !WidestLock(r.cmphl, low, high, opt.minWidth))
            continue;
        sel.push_back(&r);
        if (Clipped(r.cmphl, low, high))
            continue;
        widths.push_back(high - low + 1);
        fmin = std::min(fmin, r.freq);
        fmax = std::max(fmax, r.freq);
    }
    if (widths.size() < 8)
    {
        std::cerr << name << ": not enough data points (" << widths.size() << "), model disabled" << std::endl;
        return false;
    }
    // models hold the center in whole MHz
    const double center = std::round((fmin + fmax) / 2.0 / 1e6) * 1e6;
    const double halfSpan = (fmax - fmin) / 2.0;

    std::vector<int> icts;
    for (const ScanRow* r : sel)
        if (std::find(icts.begin(), icts.end(), r->ict) == icts.end())
            icts.push_back(r->ict);
    std::sort(icts.begin(), icts.end());
    const bool fitIct = icts.size() > 1 && icts.front() >= 0;
    if (icts.size() > 1 && !fitIct)
        std::cerr << name << ": scans without ICT_VCO header, bias current compensation not fitted" << std::endl;
    if (fitIct && std::find(icts.begin(), icts.end(), IctRef(sx)) != icts.end())
    {
        std::vector<ScanRow> refRows;
        for (const ScanRow* r : sel)
            if (r->ict == IctRef(sx))
                refRows.push_back(*r);
        if (!FitModel(refRows, sx, vco, name + " ICT " + std::to_string(IctRef(sx)), m, opt))
            return false;
        m.ict_ref = IctRef(sx);
        FitIctShift(rows, sx, vco, name, m, opt.minWidth);
        EvaluateModel(rows, sx, vco, name, m, opt.minWidth);
        return true;
    }

    // unknowns layout: [weights w0..w6][polynomial a0..a3][ict p, q, r]
    constexpr int order = 3;
    const int nWeights = opt.fixedWeights ? 0 : 7;
    const int polyIndex = nWeights;
    const int ictIndex = polyIndex + order + 1;
    const int N = ictIndex + (fitIct ? 3 : 0);
    std::vector<std::vector<double>> AtA(N, std::vector<double>(N, 0));
    std::vector<double> Atb(N, 0);
    std::vector<double> row(N);
    for (const ScanRow* r : sel)
    {
        const double t = (r->freq - center) / halfSpan;
        const double d = r->ict - IctRef(sx);
        // every locking code of continuous intervals not touching the code range ends
        for (int i = 0; i < 256; ++i)
        {
            if (r->cmphl[i] != '2')
                continue;
            int j = i;
            while (j + 1 < 256 && r->cmphl[j + 1] == '2')
                ++j;
            if (!Clipped(r->cmphl, i, j) && j - i + 1 >= opt.minWidth)
                for (int csw = i; csw <= j; ++csw)
                {
                    double rhs;
                    if (opt.fixedWeights)
                        rhs = -lms7002m_vco_csw_effective(opt.fixedWeights, csw) / 256.0;
                    else
                    {
                        const double bit7 = (csw >> 7) & 1;
                        for (int bit = 0; bit < 7; ++bit)
                            row[bit] = ((csw >> bit) & 1) - bit7;
                        rhs = -255 * bit7;
                    }
                    double tp = 1;
                    for (int k = 0; k <= order; ++k, tp *= t)
                        row[polyIndex + k] = -tp;
                    if (fitIct)
                    {
                        row[ictIndex] = -d;
                        row[ictIndex + 1] = -d * d;
                        row[ictIndex + 2] = -d * t;
                    }
                    for (int a = 0; a < N; ++a)
                    {
                        for (int b = 0; b < N; ++b)
                            AtA[a][b] += row[a] * row[b];
                        Atb[a] += row[a] * rhs;
                    }
                }
            i = j;
        }
    }
    const auto x = Solve(AtA, Atb);
    if (opt.fixedWeights)
        std::memcpy(m.weight, opt.fixedWeights->weight, sizeof(m.weight));
    else
    {
        double w7 = 255;
        for (int bit = 0; bit < 7; ++bit)
        {
            m.weight[bit] = std::lround(x[bit] * 256);
            w7 -= x[bit];
        }
        m.weight[7] = std::lround(w7 * 256);
    }
    m.center_mhz = static_cast<uint16_t>(std::lround(center / 1e6));
    m.t_scale = std::llround(std::ldexp(1.0, 47) / halfSpan);
    for (int k = 0; k <= order; ++k)
        m.coef[k] = std::lround(x[polyIndex + k] * 256);
    std::nth_element(widths.begin(), widths.begin() + widths.size() / 2, widths.end());
    m.lock_width = widths[widths.size() / 2];
    // quick scans measure only the narrowest locking intervals, typical width comes with the weights
    if (opt.fixedWeights && opt.fixedWeights->lock_width)
        m.lock_width = opt.fixedWeights->lock_width;
    if (fitIct)
    {
        m.ict_ref = IctRef(sx);
        for (int k = 0; k < 3; ++k)
            m.ict_coef[k] = std::lround(x[ictIndex + k] * 65536);
    }

    EvaluateModel(rows, sx, vco, name, m, opt.minWidth);
    std::cerr << name << ": lock width " << int(m.lock_width) << ", bit weights" << (opt.fixedWeights ? " (fixed):" : ":");
    for (int bit = 0; bit < 8; ++bit)
        std::cerr << ' ' << std::fixed << std::setprecision(2) << m.weight[bit] / 256.0;
    std::cerr << std::defaultfloat << std::setprecision(6) << std::endl;
    return true;
}

// fixedWeights: keep bit weights of these models, fit polynomials (and bias current terms) only
bool FitModels(const std::vector<ScanRow>& rows, ModelSet& models, const ModelSet* fixedWeights = nullptr)
{
    for (int sx = 0; sx < 2; ++sx)
        for (int vco = 0; vco < 3; ++vco)
        {
            FitOptions opt;
            if (fixedWeights)
                opt.fixedWeights = &(*fixedWeights)[sx][vco];
            FitModel(rows, sx, vco, std::string(sx ? "SXT " : "SXR ") + vcoNames[vco], models[sx][vco], opt);
        }
    return true;
}

// Model target (locking effective capacitance in codes) in floating point, including bias current shift
double TargetCodes(const lms7002m_vco_csw_model& m, uint64_t freq, int ict)
{
    const double t = std::clamp((static_cast<double>(freq) - m.center_mhz * 1e6) * m.t_scale / std::ldexp(1.0, 47), -2.0, 2.0);
    double g = 0;
    for (int k = 3; k >= 0; --k)
        g = g * t + m.coef[k] / 256.0;
    const double d = ict - m.ict_ref;
    return g + (m.ict_coef[0] * d + m.ict_coef[1] * d * d + m.ict_coef[2] * d * t) / 65536.0;
}

// Quick SX characterization frequencies: where the model locks at the boundary between codes 16k-1 and 16k.
// Locking intervals are narrowest there (VCOM: ~3 codes, ~11 codes in the middle of the 16 code block), so these
// frequencies carry most of the information about prediction misses. Narrow boundary intervals alone bias the fit:
// chip specific deviations of the low bit weights shift them asymmetrically around the target (~1.5 codes), and the
// range ends (codes below 16 and above 240) are extrapolated. Wide intervals in the middle of each 16 code block
// (codes 8, 24 ... 248) anchor the polynomial. Locking effective capacitance increases with VCO frequency, the frequency
// is found by bisection.
std::vector<uint64_t> SxQuickFrequencies(const lms7002m_vco_csw_model& m, int vco, int ict, uint64_t margin)
{
    std::vector<uint64_t> freqs;
    if (m.t_scale == 0)
        return freqs;
    const uint64_t fLow = VCO_min_frequency[vco] - margin;
    const uint64_t fHigh = VCO_max_frequency[vco] + margin;
    for (int k = 1; k < 32; ++k)
    {
        // odd k: block middle code 8*k, even k: boundary between codes 8*k-1 and 8*k
        const double e = k & 1 ? lms7002m_vco_csw_effective(&m, 8 * k) / 256.0
                               : (lms7002m_vco_csw_effective(&m, 8 * k - 1) + lms7002m_vco_csw_effective(&m, 8 * k)) / 512.0;
        uint64_t low = fLow, high = fHigh;
        if (TargetCodes(m, low, ict) > e || TargetCodes(m, high, ict) < e)
            continue; // boundary is outside of the VCO range
        while (high - low > 100000)
        {
            const uint64_t mid = low + (high - low) / 2;
            (TargetCodes(m, mid, ict) < e ? low : high) = mid;
        }
        freqs.push_back((low + high) / 2 / 100000 * 100000);
    }
    return freqs;
}

// Measures only a window of codes around the predicted locking interval, widens it until both interval edges are seen.
// Unmeasured codes are left as 0xFF.
int ScanSxWindow(lms7002m_context* chip,
    bool isTx,
    int vco,
    uint64_t freq,
    const lms7002m_vco_csw_model& m,
    int ict,
    uint16_t settle,
    uint8_t* cmphl)
{
    std::memset(cmphl, 0xFF, 256);
    const int center = std::clamp<int>(lms7002m_predict_vco_csw(&m, freq, ict), 0, 255);
    const int half = m.lock_width / 2 + 6;
    int low = std::max(0, center - half), high = std::min(255, center + half);
    int measured = 0;
    int scannedLow = 256, scannedHigh = -1;
    for (int iteration = 0; iteration < 40; ++iteration)
    {
        // measure new codes only
        if (scannedHigh < 0)
        {
            lms7002m_scan_sx_vco_csw_range(chip, isTx, vco, freq, low, high, cmphl, settle);
            measured += high - low + 1;
        }
        else
        {
            if (low < scannedLow)
            {
                lms7002m_scan_sx_vco_csw_range(chip, isTx, vco, freq, low, scannedLow - 1, cmphl, settle);
                measured += scannedLow - low;
            }
            if (high > scannedHigh)
            {
                lms7002m_scan_sx_vco_csw_range(chip, isTx, vco, freq, scannedHigh + 1, high, cmphl, settle);
                measured += high - scannedHigh;
            }
        }
        scannedLow = low;
        scannedHigh = high;

        const bool lockAny = std::any_of(cmphl + low, cmphl + high + 1, [](uint8_t c) { return c == 2; });
        int newLow = low, newHigh = high;
        if (lockAny)
        {
            // locking interval reaches the window edge: widen
            if (cmphl[low] == 2)
                newLow = std::max(0, low - 8);
            if (cmphl[high] == 2)
                newHigh = std::min(255, high + 8);
        }
        else
        {
            if (cmphl[high] == 0) // CSW too low even at the window top
                newHigh = std::min(255, high + 16);
            if (cmphl[low] != 0) // CSW too high even at the window bottom
                newLow = std::max(0, low - 16);
        }
        if (newLow == low && newHigh == high)
            break;
        low = newLow;
        high = newHigh;
    }
    return measured;
}

// ---------------------------------------------------------------------------------------------
// Model storage
// line: sx vco center_mhz t_scale coef0..coef3 weight0..weight7 lock_width ict_ref ict_d ict_d2 ict_dt

void WriteModelLine(std::ostream& out, char sx, int vco, const lms7002m_vco_csw_model& m)
{
    out << sx << ' ' << vco << ' ' << m.center_mhz << ' ' << m.t_scale;
    for (int i = 0; i < 4; ++i)
        out << ' ' << m.coef[i];
    for (int i = 0; i < 8; ++i)
        out << ' ' << m.weight[i];
    out << ' ' << int(m.lock_width) << ' ' << int(m.ict_ref);
    for (int i = 0; i < 3; ++i)
        out << ' ' << m.ict_coef[i];
    out << '\n';
}

bool ParseModelLine(const std::string& line, char& sx, int& vco, lms7002m_vco_csw_model& m)
{
    std::memset(&m, 0, sizeof(m));
    std::stringstream ss(line);
    int lockWidth = 0;
    int ictRef = 0;
    ss >> sx >> vco >> m.center_mhz >> m.t_scale;
    for (int i = 0; i < 4; ++i)
        ss >> m.coef[i];
    for (int i = 0; i < 8; ++i)
        ss >> m.weight[i];
    ss >> lockWidth >> ictRef;
    for (int i = 0; i < 3; ++i)
        ss >> m.ict_coef[i];
    if (!ss)
        return false;
    m.lock_width = lockWidth;
    m.ict_ref = ictRef;
    return true;
}

bool SaveModels(const std::string& filename, const ModelSet& models)
{
    std::ofstream out(filename);
    if (!out)
        return false;
    out << "# sx vco center_mhz t_scale coef0..coef3 weight0..weight7 lock_width ict_ref ict_d ict_d2 ict_dt\n";
    for (int sx = 0; sx < 2; ++sx)
        for (int vco = 0; vco < 3; ++vco)
            WriteModelLine(out, sx ? 'T' : 'R', vco, models[sx][vco]);
    return true;
}

bool LoadModels(const std::string& filename, ModelSet& models)
{
    std::ifstream in(filename);
    if (!in)
        return false;
    std::memset(&models, 0, sizeof(models));
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#' || line[0] == 'C')
            continue;
        char sx;
        int vco;
        lms7002m_vco_csw_model m;
        if (!ParseModelLine(line, sx, vco, m) || vco < 0 || vco > 2)
            return false;
        models[sx == 'T' ? 1 : 0][vco] = m;
    }
    return true;
}

void PrintModelInitializer(const lms7002m_vco_csw_model& m);

void PrintCInitializer(const ModelSet& models)
{
    std::cout << "static const struct lms7002m_vco_csw_model default_sx_csw_model[2][3] = {\n";
    for (int sx = 0; sx < 2; ++sx)
    {
        std::cout << "    // " << (sx ? "SXT" : "SXR") << "\n    {\n";
        for (int vco = 0; vco < 3; ++vco)
        {
            std::cout << "        ";
            PrintModelInitializer(models[sx][vco]);
            std::cout << ", // " << vcoNames[vco] << "\n";
        }
        std::cout << "    },\n";
    }
    std::cout << "};\n";
}

void PrintModelInitializer(const lms7002m_vco_csw_model& m)
{
    std::cout << "{ " << m.center_mhz << ", " << m.t_scale << ", { " << m.coef[0] << ", " << m.coef[1] << ", " << m.coef[2] << ", "
              << m.coef[3] << " }, { ";
    for (int i = 0; i < 8; ++i)
        std::cout << m.weight[i] << (i < 7 ? ", " : " }, ");
    std::cout << int(m.lock_width);
    if (m.ict_coef[0] != 0 || m.ict_coef[1] != 0 || m.ict_coef[2] != 0)
        std::cout << ", " << int(m.ict_ref) << ", { " << m.ict_coef[0] << ", " << m.ict_coef[1] << ", " << m.ict_coef[2] << " }";
    std::cout << " }";
}

void PrintCgenInitializer(const lms7002m_vco_csw_model& m)
{
    std::cout << "static const struct lms7002m_vco_csw_model default_cgen_csw_model = ";
    PrintModelInitializer(m);
    std::cout << ";\n";
}

// CGEN model file holds single line in the same format as SX models, with 'C' as synthesizer id
bool SaveCgenModel(const std::string& filename, const lms7002m_vco_csw_model& m)
{
    std::ofstream out(filename);
    if (!out)
        return false;
    out << "# sx vco center_mhz t_scale coef0..coef3 weight0..weight7 lock_width ict_ref ict_d ict_d2 ict_dt\n";
    WriteModelLine(out, 'C', 0, m);
    return true;
}

bool LoadCgenModel(const std::string& filename, lms7002m_vco_csw_model& m)
{
    std::ifstream in(filename);
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] != 'C')
            continue;
        char sx;
        int vco;
        return ParseModelLine(line, sx, vco, m);
    }
    return false;
}

void ApplyModels(lms7002m_context* chip, const ModelSet* models)
{
    for (int sx = 0; sx < 2; ++sx)
        for (int vco = 0; vco < 3; ++vco)
            lms7002m_set_vco_csw_model(chip, sx == 1, vco, models ? &(*models)[sx][vco] : nullptr);
}

// Stores CSW models [firstId, firstId + count) in the device's VCO_CSW_MODELS memory region, models null erases them (the
// device uses built-in defaults). The other stored models are kept. Reads the models back and checks them.
int StoreModels(SDRDevice* device, uint8_t firstId, uint8_t count, const lms7002m_vco_csw_model* models)
{
    const auto& memories = device->GetDescriptor().memoryDevices;
    const auto eeprom = memories.find(ToString(eMemoryDevice::EEPROM));
    if (eeprom == memories.end() || !eeprom->second)
    {
        std::cerr << "Device has no EEPROM" << std::endl;
        return EXIT_FAILURE;
    }
    const auto regionIter = eeprom->second->regions.find("VCO_CSW_MODELS"s);
    if (regionIter == eeprom->second->regions.end() || regionIter->second.size != LMS7002M_VCO_CSW_MODELS_SIZE)
    {
        std::cerr << "Device has no VCO CSW model storage" << std::endl;
        return EXIT_FAILURE;
    }
    const Region region = regionIter->second;

    std::vector<uint8_t> data(LMS7002M_VCO_CSW_MODELS_SIZE);
    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> set{};
    uint8_t stored = 0;
    if (device->MemoryRead(eeprom->second, region, data.data()) != OpStatus::Success)
    {
        std::cerr << "Failed to read the stored VCO CSW models" << std::endl;
        return EXIT_FAILURE;
    }
    if (lms7002m_vco_csw_models_unpack(data.data(), set.data(), &stored) != lime_Result_Success)
        stored = 0; // nothing valid stored yet
    for (uint8_t i = 0; i < count; ++i)
    {
        const uint8_t id = firstId + i;
        if (models)
        {
            set[id] = models[i];
            stored |= 1u << id;
        }
        else
            stored &= ~(1u << id);
    }
    lms7002m_vco_csw_models_pack(set.data(), stored, data.data());
    if (device->MemoryWrite(eeprom->second, region, data.data()) != OpStatus::Success)
    {
        std::cerr << "Failed to write the VCO CSW models" << std::endl;
        return EXIT_FAILURE;
    }

    std::vector<uint8_t> readback(LMS7002M_VCO_CSW_MODELS_SIZE);
    uint8_t readbackStored = 0;
    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> readbackSet{};
    if (device->MemoryRead(eeprom->second, region, readback.data()) != OpStatus::Success || readback != data ||
        lms7002m_vco_csw_models_unpack(readback.data(), readbackSet.data(), &readbackStored) != lime_Result_Success)
    {
        std::cerr << "VCO CSW models read back from the device do not match" << std::endl;
        return EXIT_FAILURE;
    }
    for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_COUNT; ++id)
    {
        const std::string name =
            id == LMS7002M_VCO_CSW_MODEL_CGEN ? "CGEN"s : std::string(id < 3 ? "SXR " : "SXT ") + vcoNames[id % 3];
        std::cout << name << ": " << ((readbackStored & (1u << id)) ? "stored" : "built-in default") << std::endl;
    }
    return EXIT_SUCCESS;
}

uint16_t ReadReg(lms7002m_context*, SPIContext& spi, uint16_t addr)
{
    uint32_t mosi = addr << 16, miso = 0;
    spi16_transact(&mosi, &miso, 1, &spi);
    return miso;
}

void WriteReg(SPIContext& spi, uint16_t addr, uint16_t value)
{
    uint32_t mosi = (1u << 31) | (addr << 16) | value;
    spi16_transact(&mosi, nullptr, 1, &spi);
}

} // namespace

int main(int argc, char** argv)
{
    // clang-format off
    args::ArgumentParser            parser("limeVCOcal - LMS7002M SX and CGEN VCO CSW_VCO characterization"s, ""s);
    args::HelpFlag                  help(parser, "help"s, "Print out help information"s, {'h', "help"s});
    args::ValueFlag<std::string>    deviceFlag(parser, "name", "Specifies which device to use", {'d', "device"});
    args::ValueFlag<int>            chipFlag(parser, "index", "LMS7002M chip index", {"chip"}, 0);
    args::Flag                      initFlag(parser, "init"s, "Initialize the device before measurements"s, {'i', "init"s});
    args::ValueFlag<int>            logFlag(parser, "level"s, "Log level 0-critical..5-debug"s, {'l', "log"s}, 3);

    args::Group                     commands(parser, "commands", args::Group::Validators::AtMostOne);
    args::ValueFlag<std::string>    scanFlag(commands, "file.csv", "Scan all CSW codes for each VCO across frequency range, write CSV", {"scan"});
    args::ValueFlag<std::string>    fitFlag(commands, "file.csv", "Fit CSW prediction models from scan data, comma separated list of files", {"fit"});
    args::ValueFlag<double>         loFlag(commands, "Hz", "Tune LO and report timing", {"lo"});
    args::Flag                      benchFlag(commands, "bench", "Sweep LO, compare tuning with and without prediction", {"bench"});
    args::Flag                      storeFlag(commands, "store", "Store --model models in the device (LimeSDR-Micro EEPROM), SX models of --sx, or with --cgen the CGEN model", {"store"});
    args::Flag                      eraseStoredFlag(commands, "erase-stored", "Erase models stored in the device, SX models of --sx, or with --cgen the CGEN model, the device uses built-in defaults", {"erase-stored"});

    args::ValueFlag<std::string>    saveFlag(parser, "file", "Save fitted models to file", {"save"});
    args::ValueFlag<std::string>    modelFlag(parser, "file", "Load models from file instead of built-in defaults", {"model"});
    args::Flag                      noModelFlag(parser, "no-model", "Disable CSW prediction", {"no-model"});
    args::Flag                      randomFlag(parser, "random", "Bench LO frequencies in random order", {"random"});
    args::Flag                      cgenFlag(parser, "cgen", "Operate on CGEN VCO instead of SX VCOs", {"cgen"});
    args::ValueFlag<std::string>    ictFlag(parser, "ict[,...]", "Set ICT_VCO (0-255) or with --cgen ICT_VCO_CGEN (0-31) before scan or bench, scan accepts a list. Fit/eval: use only scans at listed values", {"ict"});
    args::Flag                      quickFlag(parser, "quick", "Quick scan. CGEN: only VCO frequencies of sample rates that are multiples of 7.68 Msps. SX: only frequencies locking at CSW 16k-1/16k boundaries (narrowest locking range), window of codes around the model prediction", {"quick"});
    args::Flag                      fixedWeightsFlag(parser, "fixed-weights", "Fit: keep bit weights of the built-in (or --model) models, fit polynomials only", {"fixed-weights"});
    args::ValueFlag<std::string>    evalFlag(parser, "file.csv", "Evaluate fitted (or --model, or built-in) models on scan data, comma separated list", {"eval"});

    args::ValueFlag<double>         stepFlag(parser, "Hz", "Scan VCO frequency step / bench LO step", {"step"}, 20e6);
    args::ValueFlag<double>         marginFlag(parser, "Hz", "Extend scan beyond nominal VCO range", {"margin"}, 100e6);
    args::ValueFlag<int>            settleFlag(parser, "us", "Settling time per comparator read", {"settle"}, 50);
    args::ValueFlag<double>         startFlag(parser, "Hz", "Bench LO start", {"start"}, 30e6);
    args::ValueFlag<double>         endFlag(parser, "Hz", "Bench LO end", {"end"}, 3800e6);
    args::ValueFlag<std::string>    sxFlag(parser, "rx|tx|both", "Which synthesizer", {"sx"}, "both"s);
    // clang-format on

    try
    {
        parser.ParseCLI(argc, argv);
    } catch (args::Help&)
    {
        std::cout << parser << std::endl;
        return EXIT_SUCCESS;
    } catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }
    g_logLevel = args::get(logFlag);

    std::vector<int> ictList;
    if (ictFlag)
    {
        std::stringstream ss(args::get(ictFlag));
        std::string item;
        while (std::getline(ss, item, ','))
            ictList.push_back(std::stoi(item) & (cgenFlag ? 0x1F : 0xFF));
    }
    // scan files, comma separated; with --ict only rows measured at listed bias currents
    auto loadScans = [&](const std::string& list) {
        std::vector<ScanRow> rows;
        std::stringstream files(list);
        std::string file;
        while (std::getline(files, file, ','))
            for (const auto& r : LoadScan(file))
                if (ictList.empty() || std::find(ictList.begin(), ictList.end(), r.ict) != ictList.end())
                    rows.push_back(r);
        return rows;
    };
    auto evaluate = [&](const std::function<void(const std::vector<ScanRow>&, const std::string&)>& eval) {
        std::stringstream files(args::get(evalFlag));
        std::string file;
        while (std::getline(files, file, ','))
            eval(loadScans(file), "eval " + file);
    };

    if (cgenFlag && (fitFlag || evalFlag))
    {
        lms7002m_vco_csw_model m{};
        constexpr int minWidth = 3;
        if (fitFlag)
        {
            const auto rows = loadScans(args::get(fitFlag));
            FitOptions opt;
            opt.minWidth = minWidth;
            lms7002m_vco_csw_model builtin{};
            if (fixedWeightsFlag)
            {
                lms7002m_hooks noHooks{};
                lms7002m_context* tmp = lms7002m_create(&noHooks);
                lms7002m_get_cgen_vco_csw_model(tmp, &builtin);
                lms7002m_destroy(tmp);
                opt.fixedWeights = &builtin;
            }
            if (rows.empty() || !FitModel(rows, 2, 0, "CGEN", m, opt))
                return EXIT_FAILURE;
            PrintCgenInitializer(m);
            if (saveFlag && !SaveCgenModel(args::get(saveFlag), m))
            {
                std::cerr << "Failed to save " << args::get(saveFlag) << std::endl;
                return EXIT_FAILURE;
            }
        }
        else if (modelFlag)
        {
            if (!LoadCgenModel(args::get(modelFlag), m))
            {
                std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
                return EXIT_FAILURE;
            }
        }
        else
        {
            lms7002m_hooks noHooks{};
            lms7002m_context* tmp = lms7002m_create(&noHooks);
            lms7002m_get_cgen_vco_csw_model(tmp, &m);
            lms7002m_destroy(tmp);
        }
        if (evalFlag)
            evaluate(
                [&](const std::vector<ScanRow>& rows, const std::string& name) { EvaluateModel(rows, 2, 0, name, m, minWidth); });
        return EXIT_SUCCESS;
    }

    if (fitFlag || evalFlag)
    {
        ModelSet models;
        if (fitFlag)
        {
            const auto rows = loadScans(args::get(fitFlag));
            if (rows.empty())
            {
                std::cerr << "No scan data loaded" << std::endl;
                return EXIT_FAILURE;
            }
            ModelSet weights;
            if (fixedWeightsFlag)
            {
                if (modelFlag && !LoadModels(args::get(modelFlag), weights))
                {
                    std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
                    return EXIT_FAILURE;
                }
                if (!modelFlag)
                {
                    lms7002m_hooks noHooks{};
                    lms7002m_context* tmp = lms7002m_create(&noHooks);
                    for (int sx = 0; sx < 2; ++sx)
                        for (int vco = 0; vco < 3; ++vco)
                            lms7002m_get_vco_csw_model(tmp, sx == 1, vco, &weights[sx][vco]);
                    lms7002m_destroy(tmp);
                }
            }
            FitModels(rows, models, fixedWeightsFlag ? &weights : nullptr);
            PrintCInitializer(models);
            if (saveFlag && !SaveModels(args::get(saveFlag), models))
            {
                std::cerr << "Failed to save " << args::get(saveFlag) << std::endl;
                return EXIT_FAILURE;
            }
        }
        else if (modelFlag)
        {
            if (!LoadModels(args::get(modelFlag), models))
            {
                std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
                return EXIT_FAILURE;
            }
        }
        else
        {
            lms7002m_hooks noHooks{};
            lms7002m_context* tmp = lms7002m_create(&noHooks);
            for (int sx = 0; sx < 2; ++sx)
                for (int vco = 0; vco < 3; ++vco)
                    lms7002m_get_vco_csw_model(tmp, sx == 1, vco, &models[sx][vco]);
            lms7002m_destroy(tmp);
        }
        if (evalFlag)
            evaluate([&](const std::vector<ScanRow>& rows, const std::string& name) {
                for (int sx = 0; sx < 2; ++sx)
                    for (int vco = 0; vco < 3; ++vco)
                        EvaluateModel(rows, sx, vco, name + (sx ? " SXT " : " SXR ") + vcoNames[vco], models[sx][vco], 1);
            });
        return EXIT_SUCCESS;
    }

    SDRDevice* device = cli::ConnectToFilteredOrDefaultDevice(args::get(deviceFlag));
    if (!device)
        return EXIT_FAILURE;
    if (initFlag && device->Init() != OpStatus::Success)
    {
        std::cerr << "Device init failed" << std::endl;
        return EXIT_FAILURE;
    }

    if (storeFlag || eraseStoredFlag)
    {
        const std::string sxName = args::get(sxFlag);
        const uint8_t firstId = cgenFlag ? LMS7002M_VCO_CSW_MODEL_CGEN : lms7002m_vco_csw_model_id_sx(sxName == "tx"s, 0);
        const uint8_t count = cgenFlag ? 1 : (sxName == "both"s ? 6 : 3);
        std::vector<lms7002m_vco_csw_model> models;
        if (storeFlag)
        {
            if (!modelFlag)
            {
                std::cerr << "--store needs --model" << std::endl;
                return EXIT_FAILURE;
            }
            if (cgenFlag)
            {
                models.resize(1);
                if (!LoadCgenModel(args::get(modelFlag), models[0]))
                {
                    std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
                    return EXIT_FAILURE;
                }
            }
            else
            {
                ModelSet set;
                if (!LoadModels(args::get(modelFlag), set))
                {
                    std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
                    return EXIT_FAILURE;
                }
                for (uint8_t i = 0; i < count; ++i)
                    models.push_back(set[(firstId + i) / 3][(firstId + i) % 3]);
            }
        }
        const int result = StoreModels(device, firstId, count, models.empty() ? nullptr : models.data());
        DeviceRegistry::freeDevice(device);
        return result;
    }

    const auto& desc = device->GetDescriptor();
    auto csIter = desc.spiSlaveIds.find("LMS7002M"s);
    if (csIter == desc.spiSlaveIds.end())
    {
        std::cerr << "LMS7002M SPI id not found" << std::endl;
        return EXIT_FAILURE;
    }
    SPIContext spi{ device, csIter->second, 0, 0 };

    lms7002m_hooks hooks;
    std::memset(&hooks, 0, sizeof(hooks));
    hooks.spi16_transact = spi16_transact;
    hooks.spi16_userData = &spi;
    hooks.log = log_hook;
    lms7002m_context* chip = lms7002m_create(&hooks);
    const double refClk = device->GetClockFreq(0 /*reference*/, args::get(chipFlag) * 2);
    lms7002m_set_reference_clock(chip, static_cast<uint32_t>(refClk));
    std::cerr << "Reference clock: " << refClk << " Hz" << std::endl;

    ModelSet fileModels;
    if (modelFlag && cgenFlag)
    {
        lms7002m_vco_csw_model cgenModel;
        if (!LoadCgenModel(args::get(modelFlag), cgenModel))
        {
            std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
            return EXIT_FAILURE;
        }
        lms7002m_set_cgen_vco_csw_model(chip, &cgenModel);
    }
    else if (modelFlag)
    {
        if (!LoadModels(args::get(modelFlag), fileModels))
        {
            std::cerr << "Failed to load " << args::get(modelFlag) << std::endl;
            return EXIT_FAILURE;
        }
        ApplyModels(chip, &fileModels);
    }
    ModelSet activeModels;
    for (int sx = 0; sx < 2; ++sx)
        for (int vco = 0; vco < 3; ++vco)
            lms7002m_get_vco_csw_model(chip, sx == 1, vco, &activeModels[sx][vco]);
    if (noModelFlag)
    {
        ApplyModels(chip, nullptr);
        lms7002m_set_cgen_vco_csw_model(chip, nullptr);
    }

    std::vector<bool> sxList;
    if (args::get(sxFlag) != "tx"s)
        sxList.push_back(false);
    if (args::get(sxFlag) != "rx"s)
        sxList.push_back(true);

    auto setIct = [&](int ict) { WriteReg(spi, 0x008B, (ReadReg(chip, spi, 0x008B) & ~(0x1F << 9)) | ((ict & 0x1F) << 9)); };
    auto setSxIct = [&](bool isTx, int ict) {
        lms7002m_set_active_channel(chip, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
        WriteReg(spi, 0x0120, (ReadReg(chip, spi, 0x0120) & 0xFF00) | (ict & 0xFF));
    };
    if (cgenFlag && !ictList.empty())
        setIct(ictList.front());

    int ret = EXIT_SUCCESS;
    if (scanFlag)
    {
        std::ofstream out(args::get(scanFlag));
        for (bool isTx : { false, true })
        {
            lms7002m_set_active_channel(chip, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
            out << "# " << desc.name << (isTx ? " SXT" : " SXR") << " ICT_VCO=" << (ReadReg(chip, spi, 0x0120) & 0xFF)
                << " chip_id=0x" << std::hex << ReadReg(chip, spi, 0x002F) << std::dec << '\n';
        }
        out << "sx,vco,freq_hz,cmphl[0..255]\n";
        uint8_t cmphl[256];
        const uint64_t step = args::get(stepFlag);
        const uint64_t margin = args::get(marginFlag);
        if (cgenFlag)
        {
            std::vector<uint64_t> freqs;
            if (quickFlag)
                freqs = CgenQuickFrequencies();
            else
                for (uint64_t f = CGEN_VCO_min_frequency - margin; f <= CGEN_VCO_max_frequency + margin; f += step)
                    freqs.push_back(f);
            std::vector<int> icts = ictList;
            if (icts.empty())
                icts.push_back((ReadReg(chip, spi, 0x008B) >> 9) & 0x1F);
            auto t0 = std::chrono::steady_clock::now();
            for (int ict : icts)
            {
                setIct(ict);
                out << "# CGEN ICT_VCO_CGEN=" << ict << '\n';
                for (uint64_t f : freqs)
                {
                    lms7002m_scan_cgen_vco_csw(chip, f, cmphl, args::get(settleFlag));
                    out << "C,0," << f << ',';
                    for (int i = 0; i < 256; ++i)
                        out << static_cast<char>('0' + cmphl[i]);
                    out << '\n';
                }
            }
            auto t1 = std::chrono::steady_clock::now();
            std::cerr << "CGEN scanned in " << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << " ms"
                      << std::endl;
            sxList.clear();
        }
        // SX scans at several ICT_VCO values, empty list keeps the current bias current
        std::vector<int> sxIcts = cgenFlag ? std::vector<int>{} : ictList;
        if (sxIcts.empty() && !sxList.empty())
            sxIcts.push_back(-1);
        uint16_t savedIct[2] = {};
        for (bool isTx : sxList)
        {
            lms7002m_set_active_channel(chip, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
            savedIct[isTx] = ReadReg(chip, spi, 0x0120) & 0xFF;
        }
        for (int ict : sxIcts)
        {
            for (bool isTx : sxList)
            {
                if (ict >= 0)
                    setSxIct(isTx, ict);
                lms7002m_set_active_channel(chip, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
                const int actualIct = ReadReg(chip, spi, 0x0120) & 0xFF;
                out << "# SX ICT_VCO=" << actualIct << '\n';
                for (int vco = 0; vco < 3; ++vco)
                {
                    auto t0 = std::chrono::steady_clock::now();
                    const lms7002m_vco_csw_model& m = activeModels[isTx][vco];
                    std::vector<uint64_t> freqs;
                    if (quickFlag)
                        freqs = SxQuickFrequencies(m, vco, actualIct, margin);
                    else
                        for (uint64_t f = VCO_min_frequency[vco] - margin; f <= VCO_max_frequency[vco] + margin; f += step)
                            freqs.push_back(f);
                    int measured = 0;
                    for (uint64_t f : freqs)
                    {
                        if (quickFlag)
                            measured += ScanSxWindow(chip, isTx, vco, f, m, actualIct, args::get(settleFlag), cmphl);
                        else
                        {
                            lms7002m_scan_sx_vco_csw(chip, isTx, vco, f, cmphl, args::get(settleFlag));
                            measured += 256;
                        }
                        out << (isTx ? "T" : "R") << ',' << vco << ',' << f << ',';
                        for (int i = 0; i < 256; ++i)
                            out << (cmphl[i] > 3 ? '.' : static_cast<char>('0' + cmphl[i]));
                        out << '\n';
                    }
                    out.flush();
                    auto t1 = std::chrono::steady_clock::now();
                    std::cerr << (isTx ? "SXT " : "SXR ") << vcoNames[vco] << " ICT_VCO " << actualIct << ": " << freqs.size()
                              << " frequencies, " << measured << " codes measured in "
                              << std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count() << " ms" << std::endl;
                }
            }
        }
        for (bool isTx : sxList) // restore bias current
            setSxIct(isTx, savedIct[isTx]);
    }
    else if (cgenFlag && benchFlag)
    {
        // CGEN frequency hops: legacy search vs prediction written together with the dividers.
        // Each tune starts from the previous frequency of the list, so the PLL always jumps.
        lms7002m_context* legacyChip = lms7002m_create(&hooks);
        lms7002m_set_reference_clock(legacyChip, static_cast<uint32_t>(refClk));
        lms7002m_set_cgen_vco_csw_model(legacyChip, nullptr);
        lms7002m_context* contexts[2] = { legacyChip, chip };

        const double start = startFlag ? args::get(startFlag) : 20e6;
        const double end = endFlag ? args::get(endFlag) : 640e6;
        std::vector<double> freqList;
        for (double f = start; f <= end; f += args::get(stepFlag))
            freqList.push_back(f);
        if (randomFlag)
            std::shuffle(freqList.begin(), freqList.end(), std::mt19937(1));

        struct Stats {
            double time_us = 0;
            uint64_t transfers = 0;
            uint64_t cswWrites = 0;
            int fails = 0;
            int count = 0;
            int marginHist[4] = { 0 };
        } stats[2];
        std::cout << "cgen_hz,vco_hz,mode,us,spi,csw_writes,csw,locked,locked_10ms,lock_low,lock_high\n";
        double previous = freqList.back();
        for (double f : freqList)
        {
            for (int mode = 0; mode < 2; ++mode)
            {
                lms7002m_set_frequency_cgen(legacyChip, previous);
                lms7002m_context* ctx = contexts[mode];
                spi.transfers = 0;
                spi.cswWrites = 0;
                auto t0 = std::chrono::steady_clock::now();
                lime_Result r = lms7002m_set_frequency_cgen(ctx, f);
                auto t1 = std::chrono::steady_clock::now();
                const double us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
                const uint64_t transfers = spi.transfers, cswWrites = spi.cswWrites;
                const bool locked = r == lime_Result_Success && lms7002m_get_cgen_locked(ctx);
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                const bool lockedLater = lms7002m_get_cgen_locked(ctx);
                // probe neighboring codes for the locking interval around the selected code, then restore it
                const uint16_t reg8b = ReadReg(chip, spi, 0x008B);
                const int csw = (reg8b >> 1) & 0xFF;
                auto probe = [&](int code) {
                    WriteReg(spi, 0x008B, (reg8b & ~(0xFF << 1)) | (code << 1));
                    std::this_thread::sleep_for(std::chrono::microseconds(50));
                    return ((ReadReg(chip, spi, 0x008C) >> 12) & 3) == 2;
                };
                int low = csw, high = csw;
                if (lockedLater)
                {
                    while (low > 0 && csw - low < 8 && probe(low - 1))
                        --low;
                    while (high < 255 && high - csw < 8 && probe(high + 1))
                        ++high;
                    WriteReg(spi, 0x008B, reg8b);
                }
                const uint64_t divOutch = (ReadReg(chip, spi, 0x0089) >> 3) & 0xFF;
                const uint64_t vco = 2 * (divOutch + 1) * static_cast<uint64_t>(f);
                std::cout << uint64_t(f) << ',' << vco << ',' << (mode ? "pred" : "legacy") << ',' << us << ',' << transfers << ','
                          << cswWrites << ',' << csw << ',' << locked << ',' << lockedLater << ',' << low << ',' << high << '\n';
                Stats& st = stats[mode];
                st.time_us += us;
                st.transfers += transfers;
                st.cswWrites += cswWrites;
                st.fails += !(locked && lockedLater);
                st.count++;
                if (lockedLater && low > 0 && high < 255)
                    ++st.marginHist[std::min(3, std::min(csw - low, high - csw))];
            }
            previous = f;
        }
        for (int mode = 0; mode < 2; ++mode)
        {
            const Stats& st = stats[mode];
            std::cerr << (mode ? "predicted: " : "legacy:    ") << "avg " << std::fixed << std::setprecision(0)
                      << st.time_us / st.count << " us, avg " << std::setprecision(1) << double(st.transfers) / st.count
                      << " SPI transfers, avg " << double(st.cswWrites) / st.count << " CSW writes, " << st.fails << "/" << st.count
                      << " failed to lock, edge margin 0/1/2/3+: " << st.marginHist[0] << '/' << st.marginHist[1] << '/'
                      << st.marginHist[2] << '/' << st.marginHist[3] << std::endl;
        }
        lms7002m_destroy(legacyChip);
    }
    else if (loFlag)
    {
        for (bool isTx : sxList)
        {
            spi.transfers = 0;
            auto t0 = std::chrono::steady_clock::now();
            lime_Result r = lms7002m_set_frequency_sx(chip, isTx, args::get(loFlag));
            auto t1 = std::chrono::steady_clock::now();
            std::cerr << (isTx ? "SXT" : "SXR") << " result " << r << ", "
                      << std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count() << " us, " << spi.transfers
                      << " SPI transfers, locked " << lms7002m_get_sx_locked(chip, isTx) << std::endl;
        }
    }
    else if (benchFlag)
    {
        // alternate legacy and predicted tuning at each LO, compare time, SPI transfers and selected VCO/CSW
        struct Stats {
            double time_us = 0;
            uint64_t transfers = 0;
            int fails = 0;
            int count = 0;
        } stats[2];
        int differentVCO = 0, cswDiffMax = 0;
        // tuning raises ICT_VCO on failures, restore it before each tune for comparable conditions
        uint16_t ictVCO[2];
        for (bool isTx : { false, true })
        {
            lms7002m_set_active_channel(chip, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
            ictVCO[isTx] = ReadReg(chip, spi, 0x0120);
            if (!ictList.empty())
                ictVCO[isTx] = (ictVCO[isTx] & 0xFF00) | ictList.front();
        }
        std::cout
            << "sx,lo_hz,legacy_us,legacy_spi,legacy_vco,legacy_csw,legacy_lock,pred_us,pred_spi,pred_csw_writes,pred_vco,pred_"
               "csw,pred_lock,pred_lock_low,pred_lock_high\n";
        int marginHist[4] = { 0 };
        int predDirect = 0;
        // separate context for legacy tuning
        lms7002m_context* legacyChip = lms7002m_create(&hooks);
        lms7002m_set_reference_clock(legacyChip, static_cast<uint32_t>(refClk));
        ApplyModels(legacyChip, nullptr);
        lms7002m_context* contexts[2] = { legacyChip, chip };

        std::vector<double> loList;
        for (double lo = args::get(startFlag); lo <= args::get(endFlag); lo += args::get(stepFlag))
            loList.push_back(lo);
        if (randomFlag)
            std::shuffle(loList.begin(), loList.end(), std::mt19937(1));
        for (double lo : loList)
            for (bool isTx : sxList)
            {
                std::cout << (isTx ? 'T' : 'R') << ',' << uint64_t(lo);
                int vcoSel[2], csw[2];
                for (int mode = 0; mode < 2; ++mode)
                {
                    lms7002m_context* ctx = contexts[mode];
                    lms7002m_set_active_channel(ctx, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
                    WriteReg(spi, 0x0120, ictVCO[isTx]);
                    spi.transfers = 0;
                    spi.cswWrites = 0;
                    auto t0 = std::chrono::steady_clock::now();
                    lime_Result r = lms7002m_set_frequency_sx(ctx, isTx, lo);
                    auto t1 = std::chrono::steady_clock::now();
                    const double us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
                    const uint64_t transfers = spi.transfers;
                    const bool lockedNow = r == lime_Result_Success && lms7002m_get_sx_locked(ctx, isTx);
                    // lock must hold after the PLL has settled
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    const bool locked = lockedNow && lms7002m_get_sx_locked(ctx, isTx);
                    lms7002m_set_active_channel(ctx, isTx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
                    const uint16_t reg = ReadReg(chip, spi, 0x0121);
                    vcoSel[mode] = (reg >> 1) & 0x3;
                    csw[mode] = (reg >> 3) & 0xFF;
                    stats[mode].time_us += us;
                    stats[mode].transfers += transfers;
                    stats[mode].fails += !locked;
                    stats[mode].count++;
                    if (mode == 1)
                    {
                        predDirect += spi.cswWrites == 1;
                        std::cout << ',' << us << ',' << transfers << ',' << spi.cswWrites;
                    }
                    else
                        std::cout << ',' << us << ',' << transfers;
                    std::cout << ',' << vcoSel[mode] << ',' << csw[mode] << ',' << locked;
                    if (mode == 1)
                    {
                        // probe neighboring codes for the locking interval around the selected code, then restore it
                        auto probe = [&](int code) {
                            WriteReg(spi, 0x0121, (reg & ~(0xFF << 3)) | (code << 3));
                            std::this_thread::sleep_for(std::chrono::microseconds(50));
                            return ((ReadReg(chip, spi, 0x0123) >> 12) & 3) == 2;
                        };
                        int low = csw[mode], high = csw[mode];
                        if (locked)
                        {
                            while (low > 0 && csw[mode] - low < 8 && probe(low - 1))
                                --low;
                            while (high < 255 && high - csw[mode] < 8 && probe(high + 1))
                                ++high;
                            WriteReg(spi, 0x0121, reg);
                            if (low > 0 && high < 255)
                                ++marginHist[std::min(3, std::min(csw[mode] - low, high - csw[mode]))];
                        }
                        std::cout << ',' << low << ',' << high;
                    }
                }
                std::cout << '\n';
                if (vcoSel[0] != vcoSel[1])
                    ++differentVCO;
                else
                    cswDiffMax = std::max(cswDiffMax, std::abs(csw[0] - csw[1]));
            }
        for (int mode = 0; mode < 2; ++mode)
        {
            const Stats& s = stats[mode];
            std::cerr << (mode ? "predicted: " : "legacy:    ") << "avg " << std::fixed << std::setprecision(0)
                      << s.time_us / s.count << " us, avg " << double(s.transfers) / s.count << " SPI transfers, " << s.fails << "/"
                      << s.count << " failed to lock" << std::endl;
        }
        lms7002m_destroy(legacyChip);
        std::cerr << "different VCO selected: " << differentVCO << ", max CSW difference (same VCO): " << cswDiffMax << std::endl;
        std::cerr << "predicted: " << predDirect << "/" << stats[1].count
                  << " locked with single CSW write, edge margin 0/1/2/3+: " << marginHist[0] << '/' << marginHist[1] << '/'
                  << marginHist[2] << '/' << marginHist[3] << std::endl;
    }

    lms7002m_destroy(chip);
    DeviceRegistry::freeDevice(device);
    return ret;
}

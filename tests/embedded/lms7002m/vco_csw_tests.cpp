#include "lms7002m_embedded_tests.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>

#include "limesuiteng/embedded/lms7002m/lms7002m.h"

#include "lms7002m/csr_data.h"
#include "lms7002m/privates.h"

using namespace lime::testing;

namespace {

uint64_t CenterHz(const lms7002m_vco_csw_model& m)
{
    return m.center_mhz * 1000000ULL;
}

double TargetFloat(const lms7002m_vco_csw_model& m, uint64_t freq)
{
    const double halfSpan = std::ldexp(1.0, 47) / m.t_scale;
    double t = (static_cast<double>(freq) - (m.center_mhz * 1e6)) / halfSpan;
    t = std::clamp(t, -2.0, 2.0);
    double y = 0;
    for (int i = 3; i >= 0; --i)
        y = y * t + m.coef[i] / 256.0;
    return y;
}

double WeightFloat(const lms7002m_vco_csw_model& m, int bit)
{
    return m.weight[7] == 0 ? (1 << bit) : m.weight[bit] / 256.0;
}

double EffectiveFloat(const lms7002m_vco_csw_model& m, int csw)
{
    double e = 0;
    for (int bit = 0; bit < 8; ++bit)
        if (csw & (1 << bit))
            e += WeightFloat(m, bit);
    return e;
}

// Emulated VCO comparators, response is defined by function of CSW: <0 too low, 0 locked, >0 too high
struct ComparatorEmulator {
    std::function<int(int)> response;
    int measurements{ 0 };

    uint16_t operator()(LMS7002M_SPI_STUB& stub, uint16_t addr, uint16_t value)
    {
        if (addr != LMS7002M_VCO_CMPHO.address || !response)
            return value;
        ++measurements;
        const uint8_t mac = stub.registers[0][0x0020] & 0x3;
        const int csw = (stub.registers[mac - 1][LMS7002M_CSW_VCO.address] >> 3) & 0xFF;
        const int r = response(csw);
        const uint16_t cmphl = r < 0 ? 0 : (r == 0 ? 2 : 3);
        return (value & ~0x3000) | (cmphl << 12);
    }

    // CSW MSB capacitor is smaller than sum of lower bits by msbStep codes
    void SetWindow(int lockLow, int lockHigh, int msbStep = 0)
    {
        response = [=](int csw) {
            const int effective = csw - (csw >= 128 ? msbStep : 0);
            return effective < lockLow ? -1 : (effective > lockHigh ? 1 : 0);
        };
    }
};

class lms7002m_sx_vco_csw : public lms7002m_embedded
{
  protected:
    ComparatorEmulator emulator;

    void SetUp() override
    {
        lms7002m_embedded::SetUp();
        spi_stub.registers[0][0x0020] = 0xFFFE; // SXT
        spi_stub.onRead = [this](uint16_t addr, uint16_t value) { return emulator(spi_stub, addr, value); };
    }

    int FinalCSW() { return (spi_stub.registers[1][LMS7002M_CSW_VCO.address] >> 3) & 0xFF; }

    // CSW_VCO holds predicted code written together with the dividers, verify it and search if it misses
    lime_Result TuneSearch(int16_t predicted, uint8_t lockWidth, uint8_t* csw)
    {
        lms7002m_vco_csw_model model{ 6000, 200000, {}, {}, lockWidth };
        lms7002m_set_vco_csw_model(chip, true, 0, &model);
        spi_stub.Set(1, LMS7002M_CSW_VCO, predicted);
        return lms7002m_tune_sx_vco_with_model(chip, true, 0, predicted, csw);
    }
};

} // namespace

TEST_F(lms7002m_embedded, PredictVcoCsw_IntegerMatchesFloatingPoint)
{
    for (int sx = 0; sx < 2; ++sx)
        for (int vco = 0; vco < 3; ++vco)
        {
            lms7002m_vco_csw_model model;
            ASSERT_EQ(lms7002m_get_vco_csw_model(chip, sx, vco, &model), lime_Result_Success);
            ASSERT_NE(model.t_scale, 0u) << "default model missing";
            const double halfSpan = std::ldexp(1.0, 47) / model.t_scale;
            for (double t = -0.98; t <= 0.98; t += 0.01)
            {
                const uint64_t freq = CenterHz(model) + static_cast<int64_t>(t * halfSpan);
                const int16_t predicted = lms7002m_predict_vco_csw(&model, freq, model.ict_ref);
                ASSERT_GE(predicted, 0);
                ASSERT_LE(predicted, 255);
                // effective capacitance of predicted code is within the predicted locking window
                const double target = TargetFloat(model, freq);
                EXPECT_NEAR(EffectiveFloat(model, predicted), target, (model.lock_width - 1) / 2.0 + 0.01)
                    << "sx " << sx << " vco " << vco << " t " << t;
                EXPECT_NEAR(lms7002m_vco_csw_effective(&model, predicted) / 256.0, EffectiveFloat(model, predicted), 0.01);
            }
        }
}

TEST_F(lms7002m_embedded, PredictVcoCsw_DefaultModelsCoverVcoRange)
{
    const uint64_t VCO_min_frequency[3] = { 3850000000, 5100000000, 6450000000 };
    const uint64_t VCO_max_frequency[3] = { 5200000000, 6750000000, 7700000000 };
    for (int sx = 0; sx < 2; ++sx)
        for (int vco = 0; vco < 3; ++vco)
        {
            lms7002m_vco_csw_model model;
            lms7002m_get_vco_csw_model(chip, sx, vco, &model);
            for (uint64_t f = VCO_min_frequency[vco]; f <= VCO_max_frequency[vco]; f += 10000000)
            {
                const int16_t csw = lms7002m_predict_sx_csw(chip, sx, vco, f, model.ict_ref);
                ASSERT_GT(csw, 0) << f;
                ASSERT_LT(csw, 255) << f;
            }
            // far outside of the VCO range prediction is rejected
            EXPECT_EQ(lms7002m_predict_sx_csw(chip, sx, vco, VCO_min_frequency[vco] - 1000000000, model.ict_ref), -1);
            EXPECT_EQ(lms7002m_predict_sx_csw(chip, sx, vco, VCO_max_frequency[vco] + 1000000000, model.ict_ref), -1);
        }
}

TEST_F(lms7002m_embedded, PredictVcoCsw_BinaryWeightsAreDefault)
{
    lms7002m_vco_csw_model model{ 6000, 200000, { 100 * 256, 0, 0, 0 }, {}, 8 };
    EXPECT_EQ(lms7002m_predict_vco_csw(&model, 6000000000ULL, 0), 100);
    EXPECT_EQ(lms7002m_vco_csw_effective(&model, 0xFF), 255 * 256);
}

TEST_F(lms7002m_embedded, PredictVcoCsw_ExtremeFrequenciesDoNotOverflow)
{
    lms7002m_vco_csw_model model{ 6000, 200000, { 32000, 32000, -8000, -2000 }, {}, 8 };
    const double halfSpan = std::ldexp(1.0, 47) / model.t_scale;
    // extrapolation is limited at t = +-2.0
    const int16_t low = lms7002m_predict_vco_csw(&model, 0, 0);
    EXPECT_NEAR(low, TargetFloat(model, CenterHz(model) - 2 * halfSpan), 1.0);
    const int16_t high = lms7002m_predict_vco_csw(&model, std::numeric_limits<uint64_t>::max() / 2, 0);
    EXPECT_NEAR(high, TargetFloat(model, CenterHz(model) + 2 * halfSpan), 1.0);
    EXPECT_NEAR(lms7002m_predict_vco_csw(&model, std::numeric_limits<uint64_t>::max(), 0), high, 1.0);

    // largest possible scale must not overflow either
    model.t_scale = std::numeric_limits<uint32_t>::max();
    EXPECT_EQ(lms7002m_predict_vco_csw(&model, std::numeric_limits<uint64_t>::max(), 0), high);
    EXPECT_EQ(lms7002m_predict_vco_csw(&model, 0, 0), low);

    // extreme bias current offsets do not overflow
    model.ict_ref = 0;
    model.ict_coef[0] = std::numeric_limits<int32_t>::max();
    model.ict_coef[1] = std::numeric_limits<int32_t>::max();
    model.ict_coef[2] = std::numeric_limits<int32_t>::min();
    EXPECT_GT(lms7002m_predict_vco_csw(&model, CenterHz(model), 255), 255);
}

TEST_F(lms7002m_embedded, SetVcoCswModel_NullDisablesModel)
{
    lms7002m_vco_csw_model model;
    ASSERT_EQ(lms7002m_set_vco_csw_model(chip, true, 1, nullptr), lime_Result_Success);
    lms7002m_get_vco_csw_model(chip, true, 1, &model);
    EXPECT_EQ(model.t_scale, 0u);
    EXPECT_EQ(lms7002m_predict_sx_csw(chip, true, 1, 6000000000ULL, 220), -1);
    EXPECT_EQ(lms7002m_set_vco_csw_model(chip, true, 3, nullptr), lime_Result_InvalidValue);
}

namespace {

lms7002m_vco_csw_model StorageTestModel(uint8_t id)
{
    // every field with bytes that differ, negative values to check sign handling, id makes models differ
    return { static_cast<uint16_t>(4000 + id),
        0x89ABCDEFu - id,
        { -1, 0x12345678, -0x12345678, 0x7FFFFFFF - id },
        { 1, 0x0203, 0x0405, 0x0607, 0x0809, 0x0A0B, 0x0C0D, static_cast<uint16_t>(0xFFFF - id) },
        static_cast<uint8_t>(0xA0 + id),
        0xCD,
        { std::numeric_limits<int32_t>::min(), -2, 0x31415926 + id } };
}

std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> StorageTestModels()
{
    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> models{};
    for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_COUNT; ++id)
        models[id] = StorageTestModel(id);
    return models;
}

void ExpectModelsEqual(const lms7002m_vco_csw_model& a, const lms7002m_vco_csw_model& b)
{
    EXPECT_EQ(a.center_mhz, b.center_mhz);
    EXPECT_EQ(a.t_scale, b.t_scale);
    for (int i = 0; i < 4; ++i)
        EXPECT_EQ(a.coef[i], b.coef[i]);
    for (int i = 0; i < 8; ++i)
        EXPECT_EQ(a.weight[i], b.weight[i]);
    EXPECT_EQ(a.lock_width, b.lock_width);
    EXPECT_EQ(a.ict_ref, b.ict_ref);
    for (int i = 0; i < 3; ++i)
        EXPECT_EQ(a.ict_coef[i], b.ict_coef[i]);
}

constexpr uint8_t allModels = (1 << LMS7002M_VCO_CSW_MODEL_COUNT) - 1;

} // namespace

TEST(lms7002m_vco_csw_models_storage, PackUnpack_RoundTrip)
{
    const auto models = StorageTestModels();
    uint8_t data[LMS7002M_VCO_CSW_MODELS_SIZE];
    ASSERT_EQ(lms7002m_vco_csw_models_pack(models.data(), allModels, data), lime_Result_Success);
    EXPECT_EQ(data[0], LMS7002M_VCO_CSW_MODELS_VERSION);
    EXPECT_EQ(data[1], allModels);

    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> unpacked{};
    uint8_t stored = 0;
    ASSERT_EQ(lms7002m_vco_csw_models_unpack(data, unpacked.data(), &stored), lime_Result_Success);
    EXPECT_EQ(stored, allModels);
    for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_COUNT; ++id)
        ExpectModelsEqual(unpacked[id], models[id]);
}

TEST(lms7002m_vco_csw_models_storage, Layout_IsLittleEndianAtDocumentedOffsets)
{
    const auto models = StorageTestModels();
    uint8_t data[LMS7002M_VCO_CSW_MODELS_SIZE];
    ASSERT_EQ(lms7002m_vco_csw_models_pack(models.data(), allModels, data), lime_Result_Success);
    const uint8_t* cgen = &data[2 + LMS7002M_VCO_CSW_MODEL_CGEN * 52];
    const uint16_t center_mhz = 4000 + LMS7002M_VCO_CSW_MODEL_CGEN;
    EXPECT_EQ(cgen[0], center_mhz & 0xFF);
    EXPECT_EQ(cgen[1], center_mhz >> 8);
    EXPECT_EQ(cgen[2], (0x89ABCDEFu - LMS7002M_VCO_CSW_MODEL_CGEN) & 0xFF); // t_scale LSB
    EXPECT_EQ(cgen[6], 0xFF); // coef[0] = -1
    EXPECT_EQ(cgen[22], 0x01); // weight[0]
    EXPECT_EQ(cgen[38], 0xA0 + LMS7002M_VCO_CSW_MODEL_CGEN); // lock_width
    EXPECT_EQ(cgen[39], 0xCD); // ict_ref
    EXPECT_EQ(cgen[43], 0x80); // ict_coef[0] MSB of INT32_MIN
    EXPECT_EQ(cgen + 52, &data[LMS7002M_VCO_CSW_MODELS_SIZE - 4]); // last model ends at the CRC
    // CRC-32 of everything before it, little endian
    uint32_t crc = 0xFFFFFFFF;
    for (int i = 0; i < LMS7002M_VCO_CSW_MODELS_SIZE - 4; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320 & (0u - (crc & 1)));
    }
    crc = ~crc;
    const uint8_t* stored = &data[LMS7002M_VCO_CSW_MODELS_SIZE - 4];
    EXPECT_EQ(stored[0] | (stored[1] << 8) | (stored[2] << 16) | (static_cast<uint32_t>(stored[3]) << 24), crc);
}

TEST(lms7002m_vco_csw_models_storage, Unpack_RejectsInvalidData)
{
    const auto models = StorageTestModels();
    uint8_t data[LMS7002M_VCO_CSW_MODELS_SIZE];
    ASSERT_EQ(lms7002m_vco_csw_models_pack(models.data(), allModels, data), lime_Result_Success);

    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> out{};
    uint8_t stored = 0x55;
    // every single bit flip is detected
    for (int byte = 0; byte < LMS7002M_VCO_CSW_MODELS_SIZE; ++byte)
        for (int bit = 0; bit < 8; ++bit)
        {
            uint8_t corrupted[LMS7002M_VCO_CSW_MODELS_SIZE];
            std::copy(std::begin(data), std::end(data), corrupted);
            corrupted[byte] ^= 1 << bit;
            EXPECT_EQ(lms7002m_vco_csw_models_unpack(corrupted, out.data(), &stored), lime_Result_InvalidValue)
                << "byte " << byte << " bit " << bit;
        }
    // erased and zeroed storage
    for (uint8_t fill : { 0x00, 0xFF })
    {
        uint8_t blank[LMS7002M_VCO_CSW_MODELS_SIZE];
        std::fill(std::begin(blank), std::end(blank), fill);
        EXPECT_EQ(lms7002m_vco_csw_models_unpack(blank, out.data(), &stored), lime_Result_InvalidValue);
    }
    // outputs are not modified by rejected data
    EXPECT_EQ(stored, 0x55);
    EXPECT_EQ(out[0].t_scale, 0u);
    // stored mask with bits beyond the models
    EXPECT_EQ(lms7002m_vco_csw_models_pack(models.data(), 0x80, data), lime_Result_InvalidValue);
}

TEST_F(lms7002m_embedded, LoadVcoCswModels_SetsStoredModelsAndDefaultsForOthers)
{
    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> defaults{};
    for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_CGEN; ++id)
        lms7002m_get_vco_csw_model(chip, id >= 3, id % 3, &defaults[id]);
    lms7002m_get_cgen_vco_csw_model(chip, &defaults[LMS7002M_VCO_CSW_MODEL_CGEN]);
    auto currentModels = [this]() {
        std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> models{};
        for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_CGEN; ++id)
            lms7002m_get_vco_csw_model(chip, id >= 3, id % 3, &models[id]);
        lms7002m_get_cgen_vco_csw_model(chip, &models[LMS7002M_VCO_CSW_MODEL_CGEN]);
        return models;
    };

    const auto models = StorageTestModels();
    const uint8_t sxtVcoh = lms7002m_vco_csw_model_id_sx(true, 2);
    ASSERT_EQ(sxtVcoh, LMS7002M_VCO_CSW_MODEL_SXT_VCOH);
    const uint8_t mask = (1 << sxtVcoh) | (1 << LMS7002M_VCO_CSW_MODEL_CGEN);
    uint8_t data[LMS7002M_VCO_CSW_MODELS_SIZE];
    ASSERT_EQ(lms7002m_vco_csw_models_pack(models.data(), mask, data), lime_Result_Success);

    uint8_t stored = 0;
    EXPECT_EQ(lms7002m_load_vco_csw_models(chip, data, &stored), lime_Result_Success);
    EXPECT_EQ(stored, mask);
    auto current = currentModels();
    for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_COUNT; ++id)
        ExpectModelsEqual(current[id], (mask & (1 << id)) ? models[id] : defaults[id]);

    // invalid data, or none, restores all built-in defaults
    data[100] ^= 0x10;
    EXPECT_EQ(lms7002m_load_vco_csw_models(chip, data, &stored), lime_Result_InvalidValue);
    EXPECT_EQ(stored, 0);
    current = currentModels();
    for (uint8_t id = 0; id < LMS7002M_VCO_CSW_MODEL_COUNT; ++id)
        ExpectModelsEqual(current[id], defaults[id]);
    ASSERT_EQ(lms7002m_vco_csw_models_pack(models.data(), allModels, data), lime_Result_Success);
    EXPECT_EQ(lms7002m_load_vco_csw_models(chip, data, nullptr), lime_Result_Success);
    EXPECT_EQ(lms7002m_load_vco_csw_models(chip, nullptr, &stored), lime_Result_InvalidValue);
    current = currentModels();
    ExpectModelsEqual(current[LMS7002M_VCO_CSW_MODEL_CGEN], defaults[LMS7002M_VCO_CSW_MODEL_CGEN]);

    // a stored disabled model disables prediction
    std::array<lms7002m_vco_csw_model, LMS7002M_VCO_CSW_MODEL_COUNT> disabled{};
    ASSERT_EQ(lms7002m_vco_csw_models_pack(disabled.data(), 1 << sxtVcoh, data), lime_Result_Success);
    EXPECT_EQ(lms7002m_load_vco_csw_models(chip, data, nullptr), lime_Result_Success);
    EXPECT_EQ(lms7002m_predict_sx_csw(chip, true, 2, 7000000000ULL, 220), -1);
}

TEST_F(lms7002m_sx_vco_csw, PredictionLocks_AcceptedWithoutSearch)
{
    emulator.SetWindow(60, 66);
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(62, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 62);
    EXPECT_EQ(FinalCSW(), 62);
    EXPECT_EQ(emulator.measurements, 2); // two consecutive locked reads;
}

TEST_F(lms7002m_sx_vco_csw, TransientLock_SearchesCenter)
{
    // predicted code reads locked right after the frequency change, but drifts out while the PLL settles
    emulator.SetWindow(60, 66);
    const auto window = emulator.response;
    int reads = 0;
    emulator.response = [&](int csw) {
        ++reads;
        if (csw == 57)
            return reads == 1 ? 0 : -1;
        return window(csw);
    };
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(57, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 63);
    EXPECT_EQ(FinalCSW(), 63);
}

TEST_F(lms7002m_sx_vco_csw, PredictionMiss_SearchesCenter)
{
    emulator.SetWindow(60, 66);
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(57, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 63);
    EXPECT_EQ(FinalCSW(), 63);
    EXPECT_LE(emulator.measurements, 12);
}

TEST_F(lms7002m_sx_vco_csw, BadPrediction_StillFindsLock)
{
    emulator.SetWindow(200, 206);
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(140, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 203);

    emulator.SetWindow(2, 8);
    ASSERT_EQ(TuneSearch(250, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 5);
}

TEST_F(lms7002m_sx_vco_csw, LockInOtherHalfBehindMsbStep)
{
    // lock exists only above 128, which behaves like 118 due to MSB step
    emulator.SetWindow(125, 131, 10); // csw 135..141
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(120, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 138);
}

TEST_F(lms7002m_sx_vco_csw, DualIntervalsAtMsbStep_PicksWider)
{
    // lower half locks 116..124, upper half locks 128..134 (effective 118..124)
    emulator.SetWindow(116, 124, 10);
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(136, 7, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 120);
}

TEST_F(lms7002m_sx_vco_csw, IntervalAcrossBoundary_IsJoined)
{
    emulator.SetWindow(120, 135);
    uint8_t csw = 0;
    ASSERT_EQ(TuneSearch(118, 16, &csw), lime_Result_Success);
    EXPECT_EQ(csw, 127);
}

TEST_F(lms7002m_sx_vco_csw, NoLock_ReturnsError)
{
    emulator.SetWindow(300, 310); // always too low
    uint8_t csw = 0;
    EXPECT_NE(TuneSearch(100, 7, &csw), lime_Result_Success);

    emulator.SetWindow(-20, -10); // always too high
    EXPECT_NE(TuneSearch(100, 7, &csw), lime_Result_Success);
}

TEST_F(lms7002m_sx_vco_csw, SetFrequencySx_FallsBackToExhaustiveSearch)
{
    // Prediction in the upper half, which never locks. Lower half locks at 40..44, but has a comparator glitch
    // at code 33, which misleads model guided bisection (probes 127, 125 ... 65, 1, 33) into empty bracket.
    // Legacy bitwise search probes 64, 32, 48, 40 ... and does not touch the glitch.
    lms7002m_set_reference_clock(chip, 30720000);
    for (int vco = 0; vco < 3; ++vco)
    {
        lms7002m_vco_csw_model model{ 4000, 200000, { 200 * 256, 0, 0, 0 }, {}, 5 };
        lms7002m_set_vco_csw_model(chip, true, vco, &model);
    }
    emulator.response = [](int csw) {
        if (csw >= 128)
            return csw == 255 ? 1 : -1;
        if (csw == 33)
            return 1; // glitch
        return csw < 40 ? -1 : (csw > 44 ? 1 : 0);
    };
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
    EXPECT_EQ(FinalCSW(), 42);
}

namespace {

// Emulated SXT VCOs: comparators respond to SEL_VCO, CSW_VCO, ICT_VCO and VCO frequency programmed in the PLL dividers
class lms7002m_sx_vco_model : public lms7002m_embedded
{
  protected:
    static constexpr uint32_t refClk = 30720000;
    static constexpr uint8_t ictRef = 220;
    // locking interval in effective capacitance units of the chip model, relative to the model target
    double offset{ 0 };
    double halfWidth{ 3.5 };
    lms7002m_vco_csw_model chipModel[3]{}; // emulated chip characteristics
    int measurements{ 0 };

    void SetUp() override
    {
        lms7002m_embedded::SetUp();
        lms7002m_set_reference_clock(chip, refClk);
        spi_stub.registers[0][0x0020] = 0xFFFE; // SXT
        spi_stub.Set(1, LMS7002M_ICT_VCO, ictRef);
        for (int vco = 0; vco < 3; ++vco)
            lms7002m_get_vco_csw_model(chip, true, vco, &chipModel[vco]);
        spi_stub.onRead = [this](uint16_t addr, uint16_t value) {
            if (addr != LMS7002M_VCO_CMPHO.address)
                return value;
            ++measurements;
            const lms7002m_vco_csw_model& m = chipModel[spi_stub.Get(1, LMS7002M_SEL_VCO) % 3];
            const uint64_t vco = VcoFrequency();
            const double target = TargetFloat(m, vco) + IctShift(m, vco) + offset;
            const double e = EffectiveFloat(m, spi_stub.Get(1, LMS7002M_CSW_VCO));
            const int r = e < target - halfWidth ? -1 : (e > target + halfWidth ? 1 : 0);
            const uint16_t cmphl = r < 0 ? 0 : (r == 0 ? 2 : 3);
            return static_cast<uint16_t>((value & ~0x3000) | (cmphl << 12));
        };
    }

    uint64_t VcoFrequency()
    {
        const uint64_t integer = spi_stub.Get(1, LMS7002M_INT_SDM) + 4;
        const uint64_t frac = (static_cast<uint64_t>(spi_stub.registers[1][0x011E] & 0xF) << 16) | spi_stub.registers[1][0x011D];
        const uint64_t ref = static_cast<uint64_t>(refClk) << spi_stub.Get(1, LMS7002M_EN_DIV2_DIVPROG);
        return integer * ref + ((frac * ref) >> 20);
    }

    double IctShift(const lms7002m_vco_csw_model& m, uint64_t vco)
    {
        const double d = spi_stub.Get(1, LMS7002M_ICT_VCO) - static_cast<double>(m.ict_ref);
        const double t = (static_cast<double>(vco) - (m.center_mhz * 1e6)) * m.t_scale / std::ldexp(1.0, 47);
        return (m.ict_coef[0] * d + m.ict_coef[1] * d * d + m.ict_coef[2] * d * t) / 65536.0;
    }

    int FinalCSW() { return spi_stub.Get(1, LMS7002M_CSW_VCO); }
    int SelectedVCO() { return spi_stub.Get(1, LMS7002M_SEL_VCO); }

    // number of SPI transactions writing divider registers, and whether CSW_VCO was changed in the same transaction
    // (SEL_VCO shares the register with CSW_VCO, the register is written together with the dividers in any case)
    struct WriteLog {
        int cswWrites{ 0 };
        int dividerWrites{ 0 };
        int dividerWritesWithCsw{ 0 };
    } writes;

    void TrackWrites()
    {
        writes = {};
        spi_stub.onTransact = [this](const uint32_t* mosi, uint32_t count) {
            bool csw = false, divider = false;
            const uint16_t cswMask = 0xFF << LMS7002M_CSW_VCO.lsb;
            for (uint32_t i = 0; i < count; ++i)
            {
                if (!(mosi[i] & (1u << 31)))
                    continue;
                const uint16_t addr = (mosi[i] >> 16) & 0x7FFF;
                csw |= addr == LMS7002M_CSW_VCO.address &&
                       ((mosi[i] ^ spi_stub.registers[1][LMS7002M_CSW_VCO.address]) & cswMask) != 0;
                divider |= addr == 0x011D || addr == 0x011E || addr == LMS7002M_DIV_LOCH.address;
            }
            writes.cswWrites += csw;
            writes.dividerWrites += divider;
            writes.dividerWritesWithCsw += divider && csw;
        };
    }
};

} // namespace

TEST_F(lms7002m_sx_vco_model, PredictedCswIsWrittenWithDividers)
{
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success); // VCOL at 4 GHz
    EXPECT_EQ(writes.dividerWrites, 1);
    EXPECT_EQ(writes.dividerWritesWithCsw, 1);
    EXPECT_EQ(writes.cswWrites, 1);
    EXPECT_EQ(measurements, 2);
    EXPECT_EQ(SelectedVCO(), 0);
    EXPECT_NEAR(VcoFrequency(), 4000000000.0, 100);
    EXPECT_EQ(FinalCSW(), lms7002m_predict_vco_csw(&chipModel[0], 4000000000ULL, ictRef));
    EXPECT_TRUE(lms7002m_get_sx_locked(chip, true));
}

TEST_F(lms7002m_sx_vco_model, ModelGivesSameResultAsLegacySearch)
{
    // locking window centered on the model target: prediction and legacy interval center pick the same code
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
    const int predictedCSW = FinalCSW();
    const int predictedMeasurements = measurements;

    for (int vco = 0; vco < 3; ++vco)
        lms7002m_set_vco_csw_model(chip, true, vco, nullptr);
    measurements = 0;
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
    EXPECT_EQ(writes.dividerWritesWithCsw, 0);
    // both within the locking window, codes picked by legacy (interval center) and prediction (window median) can
    // differ due to uneven effective capacitance steps
    const double target = TargetFloat(chipModel[0], VcoFrequency());
    EXPECT_NEAR(EffectiveFloat(chipModel[0], FinalCSW()), target, halfWidth);
    EXPECT_NEAR(EffectiveFloat(chipModel[0], predictedCSW), target, halfWidth);
    EXPECT_EQ(predictedMeasurements, 2);
    EXPECT_GT(measurements, 5);
}

TEST_F(lms7002m_sx_vco_model, PredictionMiss_SearchesEveryTime)
{
    // chip locks 6 codes above the model: prediction does not lock, no runtime learning, every tune searches
    offset = 6;
    for (int i = 0; i < 2; ++i)
    {
        measurements = 0;
        ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
        EXPECT_GT(measurements, 1);
        const double target = TargetFloat(chipModel[0], VcoFrequency()) + offset;
        EXPECT_NEAR(EffectiveFloat(chipModel[0], FinalCSW()), target, 2.0);
        EXPECT_TRUE(lms7002m_get_sx_locked(chip, true));
    }
}

TEST_F(lms7002m_sx_vco_model, BiasCurrentShiftIsCompensated)
{
    // locking range shifts with ICT_VCO: ~9 codes lower at ICT_VCO 128
    for (int vco = 0; vco < 3; ++vco)
    {
        chipModel[vco].ict_ref = ictRef;
        chipModel[vco].ict_coef[0] = 5000; // ~0.076 codes per ICT_VCO step
        chipModel[vco].ict_coef[1] = -18;
        chipModel[vco].ict_coef[2] = 0;
        lms7002m_set_vco_csw_model(chip, true, vco, &chipModel[vco]);
    }
    spi_stub.Set(1, LMS7002M_ICT_VCO, 128);
    ASSERT_GT(std::fabs(IctShift(chipModel[0], 4000000000ULL)), 7.0);
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
    EXPECT_EQ(measurements, 2);
    EXPECT_EQ(spi_stub.Get(1, LMS7002M_ICT_VCO), 128); // bias current is preserved

    // the same chip with uncompensated model: prediction misses, has to search
    lms7002m_vco_csw_model uncompensated = chipModel[0];
    uncompensated.ict_coef[0] = uncompensated.ict_coef[1] = 0;
    lms7002m_set_vco_csw_model(chip, true, 0, &uncompensated);
    measurements = 0;
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
    EXPECT_GT(measurements, 1);
    EXPECT_TRUE(lms7002m_get_sx_locked(chip, true));
}

TEST_F(lms7002m_sx_vco_model, VcoPredictedOutOfRangeIsSkipped)
{
    // LO 1.92 GHz: VCOH at 7.68 GHz or VCOL at 3.84 GHz. VCOH is preferred, but its model predicts out of the bank
    // range, so VCOL is tuned first, directly.
    chipModel[2].coef[0] = 300 * 256;
    chipModel[2].coef[1] = chipModel[2].coef[2] = chipModel[2].coef[3] = 0;
    lms7002m_set_vco_csw_model(chip, true, 2, &chipModel[2]);
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1920000000), lime_Result_Success);
    EXPECT_EQ(SelectedVCO(), 0);
    EXPECT_EQ(writes.dividerWrites, 1);
    EXPECT_EQ(measurements, 2);
}

TEST_F(lms7002m_sx_vco_model, ModelDisabled_UsesLegacySearch)
{
    for (int vco = 0; vco < 3; ++vco)
        lms7002m_set_vco_csw_model(chip, true, vco, nullptr);
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_sx(chip, true, 1000000000), lime_Result_Success);
    EXPECT_EQ(writes.dividerWritesWithCsw, 0);
    EXPECT_GT(measurements, 5);
    EXPECT_TRUE(lms7002m_get_sx_locked(chip, true));
}

namespace {

// Emulated CGEN VCO: comparators respond to CSW_VCO_CGEN and VCO frequency programmed in the PLL dividers
class lms7002m_cgen_vco_csw : public lms7002m_embedded
{
  protected:
    static constexpr uint32_t refClk = 30720000;
    // locking interval in effective capacitance units of the default model, relative to the model target
    double offset{ 0 };
    double halfWidth{ 3.5 };
    std::function<int(int, uint64_t)> response; // overrides window model if set
    int measurements{ 0 };
    lms7002m_vco_csw_model model{};

    void SetUp() override
    {
        lms7002m_embedded::SetUp();
        lms7002m_set_reference_clock(chip, refClk);
        lms7002m_get_cgen_vco_csw_model(chip, &model);
        spi_stub.Set(0, LMS7002M_ICT_VCO_CGEN, 16);
        ictShiftCoef[0] = model.ict_coef[0] / 65536.0;
        ictShiftCoef[1] = model.ict_coef[1] / 65536.0;
        ictShiftCoef[2] = model.ict_coef[2] / 65536.0;
        spi_stub.onRead = [this](uint16_t addr, uint16_t value) {
            if (addr != LMS7002M_VCO_CMPHO_CGEN.address)
                return value;
            ++measurements;
            const int csw = spi_stub.Get(0, LMS7002M_CSW_VCO_CGEN);
            const uint64_t vco = VcoFrequency();
            int r;
            if (response)
                r = response(csw, vco);
            else
            {
                const double target = TargetFloat(model, vco) + IctShift(vco) + offset;
                const double e = EffectiveFloat(model, csw);
                r = e < target - halfWidth ? -1 : (e > target + halfWidth ? 1 : 0);
            }
            const uint16_t cmphl = r < 0 ? 0 : (r == 0 ? 2 : 3);
            return static_cast<uint16_t>((value & ~0x3000) | (cmphl << 12));
        };
    }

    uint64_t VcoFrequency()
    {
        const uint64_t integer = spi_stub.Get(0, LMS7002M_INT_SDM_CGEN) + 1;
        const uint64_t frac = (static_cast<uint64_t>(spi_stub.registers[0][0x0088] & 0xF) << 16) | spi_stub.registers[0][0x0087];
        return integer * refClk + ((frac * refClk) >> 20);
    }

    // emulated chip locking range shift with bias current, as characterized
    double IctShift(uint64_t vco)
    {
        const double d = spi_stub.Get(0, LMS7002M_ICT_VCO_CGEN) - 16.0;
        const double t = (static_cast<double>(vco) - (model.center_mhz * 1e6)) * model.t_scale / std::ldexp(1.0, 47);
        return (ictShiftCoef[0] * d + ictShiftCoef[1] * d * d + ictShiftCoef[2] * d * t);
    }
    double ictShiftCoef[3]{}; // set from the default model

    int FinalCSW() { return spi_stub.Get(0, LMS7002M_CSW_VCO_CGEN); }
    bool Locked() { return lms7002m_get_cgen_locked(chip); }

    // number of SPI transactions writing CSW_VCO_CGEN, and whether every divider write had CSW in the same transaction
    struct WriteLog {
        int cswWrites{ 0 };
        int dividerWrites{ 0 };
        int dividerWritesWithCsw{ 0 };
    } writes;

    void TrackWrites()
    {
        writes = {};
        spi_stub.onTransact = [this](const uint32_t* mosi, uint32_t count) {
            bool csw = false, divider = false;
            for (uint32_t i = 0; i < count; ++i)
            {
                if (!(mosi[i] & (1u << 31)))
                    continue;
                const uint16_t addr = (mosi[i] >> 16) & 0x7FFF;
                csw |= addr == LMS7002M_CSW_VCO_CGEN.address;
                divider |= addr == 0x0087 || addr == 0x0088 || addr == LMS7002M_DIV_OUTCH_CGEN.address;
            }
            writes.cswWrites += csw;
            writes.dividerWrites += divider;
            writes.dividerWritesWithCsw += divider && csw;
        };
    }
};

} // namespace

TEST_F(lms7002m_embedded, PredictCgenCsw_DefaultModelCoversVcoRange)
{
    lms7002m_vco_csw_model model;
    ASSERT_EQ(lms7002m_get_cgen_vco_csw_model(chip, &model), lime_Result_Success);
    ASSERT_NE(model.t_scale, 0u) << "default model missing";
    int16_t prev = -1;
    for (uint64_t f = 1930000000; f <= 2940000000; f += 5000000)
    {
        const int16_t csw = lms7002m_predict_cgen_csw(chip, f, 16);
        ASSERT_GE(csw, 0) << f;
        ASSERT_LE(csw, 255) << f;
        EXPECT_GE(csw, prev) << f; // locking CSW increases with frequency
        EXPECT_EQ(csw, lms7002m_predict_cgen_vco_csw(&model, f, 16));
        // within predicted locking window
        EXPECT_NEAR(EffectiveFloat(model, csw), TargetFloat(model, f), (model.lock_width - 1) / 2.0 + 0.01) << f;
        prev = csw;
    }
    // out of range frequencies are clamped to valid codes
    EXPECT_EQ(lms7002m_predict_cgen_csw(chip, 1000000000, 16), 0);
    EXPECT_EQ(lms7002m_predict_cgen_csw(chip, 4000000000, 16), 255);

    lms7002m_set_cgen_vco_csw_model(chip, nullptr);
    EXPECT_EQ(lms7002m_predict_cgen_csw(chip, 2400000000, 16), -1);
}

TEST_F(lms7002m_embedded, PredictCgenCsw_PicksWindowMedian)
{
    // effective capacitance: codes 0..7 -> 0..7, code 8 jumps to 11 (oversized bit 3), codes 9..15 -> 12..18
    lms7002m_vco_csw_model model{ 2400, 200000, { 0, 0, 0, 0 }, { 256, 512, 1024, 11 * 256, 4096, 8192, 16384, 32768 }, 7 };
    // target 12.4: closest code is 9 (e=12), window [9.4:15.4] holds codes 8 (e=11), 9, 10, 11, 12 -> median 10
    model.coef[0] = static_cast<int32_t>(12.4 * 256);
    EXPECT_EQ(lms7002m_predict_vco_csw(&model, CenterHz(model), 0), 10);
    EXPECT_EQ(lms7002m_predict_cgen_vco_csw(&model, CenterHz(model), 0), 10);
    model.lock_width = 1; // window of single code, closest code
    EXPECT_EQ(lms7002m_predict_vco_csw(&model, CenterHz(model), 0), 9);
}

TEST_F(lms7002m_cgen_vco_csw, PredictedCswIsWrittenWithDividers)
{
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 245760000), lime_Result_Success);
    EXPECT_TRUE(Locked());
    EXPECT_EQ(writes.dividerWrites, 1);
    EXPECT_EQ(writes.dividerWritesWithCsw, 1);
    EXPECT_EQ(lms7002m_get_frequency_cgen(chip), 245760000u);
}

TEST_F(lms7002m_cgen_vco_csw, PredictionLocks_AcceptedWithoutCswChanges)
{
    // chip locks 1 code above the model, prediction still locks
    offset = 1;
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 245760000), lime_Result_Success);
    EXPECT_EQ(writes.cswWrites, 1);
    EXPECT_EQ(writes.dividerWritesWithCsw, 1);
    EXPECT_EQ(measurements, 2);
    EXPECT_TRUE(Locked());
    EXPECT_EQ(FinalCSW(), lms7002m_predict_cgen_vco_csw(&model, VcoFrequency(), 16));
}

TEST_F(lms7002m_cgen_vco_csw, BiasCurrentShiftIsCompensated)
{
    spi_stub.Set(0, LMS7002M_ICT_VCO_CGEN, 31); // locking range shifted up by ~6 codes at 2.88 GHz
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 480000000), lime_Result_Success); // VCO 2.88 GHz
    EXPECT_EQ(measurements, 2);
    EXPECT_EQ(writes.dividerWritesWithCsw, 1);
    EXPECT_TRUE(Locked());
    EXPECT_EQ(spi_stub.Get(0, LMS7002M_ICT_VCO_CGEN), 31); // bias current is preserved
    const double target = TargetFloat(model, VcoFrequency()) + IctShift(VcoFrequency());
    EXPECT_NEAR(EffectiveFloat(model, FinalCSW()), target, 1.5);

    // the same chip with uncompensated model: prediction misses, has to search
    model.ict_coef[0] = model.ict_coef[1] = model.ict_coef[2] = 0;
    lms7002m_set_cgen_vco_csw_model(chip, &model);
    measurements = 0;
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 480000000), lime_Result_Success);
    EXPECT_GT(measurements, 1);
    EXPECT_TRUE(Locked());
}

TEST_F(lms7002m_cgen_vco_csw, PredictionMiss_SearchesCenter)
{
    // chip locks 6 codes above the model: prediction does not lock
    offset = 6;
    for (int i = 0; i < 2; ++i) // no runtime learning, every tune searches
    {
        measurements = 0;
        ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 250000000), lime_Result_Success);
        EXPECT_TRUE(Locked());
        EXPECT_GT(measurements, 1);
        const double target = TargetFloat(model, VcoFrequency()) + offset;
        EXPECT_NEAR(EffectiveFloat(model, FinalCSW()), target, 1.5);
    }
}

TEST_F(lms7002m_cgen_vco_csw, ModelDisabled_UsesLegacySearch)
{
    lms7002m_set_cgen_vco_csw_model(chip, nullptr);
    TrackWrites();
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 245760000), lime_Result_Success);
    EXPECT_TRUE(Locked());
    EXPECT_EQ(writes.dividerWritesWithCsw, 0);
    EXPECT_GT(measurements, 5);
}

TEST_F(lms7002m_cgen_vco_csw, ModelSearchFails_FallsBackToLegacySearch)
{
    // model predicts upper codes, which never lock; lower half locks at 40..46 with a glitch at 33,
    // which misleads model guided bisection, legacy bitwise search does not touch it
    lms7002m_vco_csw_model bad{ 2400, 200000, { 200 * 256, 0, 0, 0 }, {}, 7 };
    lms7002m_set_cgen_vco_csw_model(chip, &bad);
    response = [](int csw, uint64_t) {
        if (csw >= 128)
            return csw == 255 ? 1 : -1;
        if (csw == 33)
            return 1; // glitch
        return csw < 40 ? -1 : (csw > 46 ? 1 : 0);
    };
    ASSERT_EQ(lms7002m_set_frequency_cgen(chip, 245760000), lime_Result_Success);
    EXPECT_TRUE(Locked());
    EXPECT_EQ(FinalCSW(), 43);
}

TEST_F(lms7002m_cgen_vco_csw, NoLock_ReturnsError)
{
    response = [](int, uint64_t) { return -1; };
    EXPECT_NE(lms7002m_set_frequency_cgen(chip, 245760000), lime_Result_Success);
}

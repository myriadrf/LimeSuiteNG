#ifndef LIME_LMS7002M_MODULES_H
#define LIME_LMS7002M_MODULES_H

#include "limesuiteng/ILPF.h"
#include "limesuiteng/INCO.h"
#include "limesuiteng/IGFIR.h"
#include "limesuiteng/ILOMixer.h"
#include "limesuiteng/IRFChannel.h"
#include "limesuiteng/types.h"
#include "limesuiteng/IOversampler.h"
#include "limesuiteng/IQuadratureErrorCorrector.h"
#include "limesuiteng/IToneGenerator.h"
#include "limesuiteng/IRFPath.h"
#include "limesuiteng/IGainStage.h"
#include "limesuiteng/ISensor.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace lime {

class LMS7002M;

/// @brief RFE input (Rx) or TRF band (Tx) selection of one LMS7002M channel.
class LMS7002M_RFPath : public IRFPath
{
  public:
    LMS7002M_RFPath(LMS7002M* chip, TRXDir dir, uint8_t channel);

    TRXDir GetDirection() const override { return mDir; }
    std::vector<PathDescriptor> GetPaths() const override;
    OpStatus SetPath(const std::string& name) override;
    std::string GetPath() override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
};

/// @brief Group delay of the LMS7002M baseband filter sections, see LMS7002M_LPF. Each is modeled as k / bandwidth,
/// k in seconds * Hz (e.g. 740 ns * MHz = 740e-3). A coefficient of 0 means the delay of that section is not known.
///
/// The defaults are typical values for any LMS7002M board: the mean of the k measured on LimeSDR-Micro, LimeSDR XTRX
/// and LimeSDR-USB with frontendDelayTest over the internal RF loopback (Rx LPFL 740/656/547, Rx LPFH 570/569/522,
/// Tx ladder 900/835/863 ns * MHz; Tx LPFH 230/248 ns * MHz, on XTRX below the measurement resolution). The boards
/// agree within +-5%, except the Rx LPFL (+-15%). That spread is not from the TIA gain: lms7002m_set_rx_lpf() tunes the
/// TIA feedback capacitor (CFB_TIA_RFE) for the bandwidth at the current G_TIA_RFE, and tuned at G_TIA_RFE 1, 2 and 3
/// the XTRX gives 541, 676 and 622 ns * MHz. Gain changes keep it tuned (lms7002m_set_rfe_tia_gain()), a TIA left
/// tuned for another gain (G_TIA_RFE written directly) shortens the Rx LPFL delay by about a third (XTRX: 419 ns * MHz
/// at G_TIA_RFE 1 tuned for 3). On boards that
/// convert the samples in the LMS7002M, every CGEN or TSP logic reset can shift the signal path by one or two samples
/// as well, which this model does not include.
struct LMS7002M_LPFGroupDelayModel {
    double rxLowBand{ 650e-3 }; ///< RBB LPFL, Rx bandwidths up to 30 MHz
    double rxHighBand{ 550e-3 }; ///< RBB LPFH, Rx bandwidths above 30 MHz
    double txLowBand{ 870e-3 }; ///< TBB ladder filter, Tx bandwidths up to 33 MHz
    double txHighBand{ 240e-3 }; ///< TBB LPFH, Tx bandwidths of 56 MHz and above
};

/// @brief RBB/TBB low pass filter of one LMS7002M channel.
///
/// The filter is described by its tuning codes in the chip's registers, which another program may have changed, so
/// the bandwidth and the group delay are recovered from them on every call. The group delay uses the typical
/// LMS7002M_LPFGroupDelayModel, a board with its own measurements creates its own LMS7002M_LPF objects with them.
class LMS7002M_LPF : public ILPF
{
  public:
    using GroupDelayModel = LMS7002M_LPFGroupDelayModel;

    /// @brief The filter section in use, as selected by lms7002m_set_rx_lpf()/lms7002m_set_tx_lpf().
    enum class Section : uint8_t { Bypassed, RxLowBand, RxHighBand, TxLowBand, TxHighBand };

    LMS7002M_LPF(LMS7002M* chip, TRXDir dir, uint8_t channel, const GroupDelayModel& delayModel = GroupDelayModel());

    TRXDir GetDirection() const override { return mDir; }
    OpStatus SetBandwidth(double bandwidth_Hz) override;
    double GetBandwidth() override;
    Range<double> GetBandwidthRange() const override;
    TriState IsEnabled() override;
    double GetGroupDelay() override;

    /// @brief Reads the section in use and recovers its bandwidth from its tuning codes, by inverting
    /// lms7002m_set_rx_lpf()/lms7002m_set_tx_lpf(). The result is quantized by the codes' resolution.
    /// @param[out] bandwidth_Hz The section's RF bandwidth, 0 when bypassed.
    Section ReadSection(double& bandwidth_Hz);

    const GroupDelayModel& GetGroupDelayModel() const { return mDelayModel; }

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
    GroupDelayModel mDelayModel;
    double mBandwidth_Hz; ///< The last set bandwidth, exact where the one recovered from the codes is quantized
    double mRecoveredBandwidth_Hz; ///< The bandwidth recovered from the codes right after mBandwidth_Hz was set
};

/// @brief RxTSP/TxTSP CMIX NCO of one LMS7002M channel.
class LMS7002M_NCO : public INCO
{
  public:
    LMS7002M_NCO(LMS7002M* chip, TRXDir dir, uint8_t channel);

    TRXDir GetDirection() const override { return mDir; }
    OpStatus Enable(bool enable) override;
    TriState IsEnabled() override;

    uint8_t GetPresetCount() const override { return 16; }
    OpStatus SelectPreset(uint8_t index) override;
    uint8_t GetSelectedPreset() override;

    Range<double> GetFrequencyRange() override;
    OpStatus SetFrequency(uint8_t index, double frequency_Hz) override;
    double GetFrequency(uint8_t index) override;

    OpStatus SetPhaseOffset(uint8_t index, double phase_deg) override;
    double GetPhaseOffset(uint8_t index) override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
};

/// @brief One of the three RxTSP/TxTSP general purpose FIR filters of one LMS7002M channel.
class LMS7002M_GFIR : public IGFIR
{
  public:
    LMS7002M_GFIR(LMS7002M* chip, TRXDir dir, uint8_t channel, uint8_t index);

    TRXDir GetDirection() const override { return mDir; }
    OpStatus Enable(bool enable) override;
    TriState IsEnabled() override;

    std::size_t GetMaxCoefficientCount() override;
    OpStatus SetCoefficients(std::span<const double> coefficients) override;
    OpStatus GetCoefficients(std::vector<double>& coefficients) override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
    uint8_t mIndex;
};

/// @brief SXR/SXT synthesizer of the LMS7002M, shared by both channels.
class LMS7002M_LOMixer : public ILOMixer
{
  public:
    LMS7002M_LOMixer(LMS7002M* chip, TRXDir dir);

    TRXDir GetDirection() const override { return mDir; }
    Range<double> GetFrequencyRange() const override;
    OpStatus SetFrequency(double frequency_Hz) override;
    double GetFrequency() override;
    bool IsLocked() override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
};

/// @brief RxTSP HBD / TxTSP HBI decimation/interpolation of the LMS7002M.
/// The TSP clock divider is common to both channels, so one oversampler is shared by both channels of a direction.
class LMS7002M_Oversampler : public IOversampler
{
  public:
    LMS7002M_Oversampler(LMS7002M* chip, TRXDir dir);

    /// @param oversample_pow2 0 (bypass) to 5 (32x).
    OpStatus SetOversample(uint32_t ratio) override;
    uint32_t GetOversample() override;
    uint32_t GetMaxOversample() override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
};

/// @brief RxTSP/TxTSP IQ gain (GCORRI/GCORRQ) and phase (IQCORR) correction of one LMS7002M channel.
///
/// Gain correction in dB: positive values attenuate the I branch, negative values attenuate the Q branch.
/// Phase correction is in degrees, written to IQCORR.
class LMS7002M_QEC : public IQuadratureErrorCorrector
{
  public:
    LMS7002M_QEC(LMS7002M* chip, TRXDir dir, uint8_t channel);

    /// @brief Controls the GC_BYP and PH_BYP bypasses.
    OpStatus Enabled(bool enable) override;
    TriState IsEnabled() override;

    OpStatus SetImbalance(float iq_gain_imb, float phase_imb_deg) override;
    OpStatus SetPhaseCorrection(float phase_imb_deg) override;
    OpStatus SetGainCorrection(float iq_gain_imb) override;
    OpStatus GetImbalance(float& iq_gain_imb, float& phase_imb_deg) override;

    lime::Range<float> GetGainRange() override;
    lime::Range<float> GetPhaseRange() override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
};

/// @brief RxTSP/TxTSP test signal generator of one LMS7002M channel.
///
/// The frequency is relative to the stream's sample rate, in the range [-0.5; 0.5]:
/// - 0 is DC, with the amplitude on both I and Q.
/// - exactly +-1/8 and +-1/4 come from the generator itself. Its amplitude is full scale or -6 dB, the nearest is used.
/// - other frequencies are the generator's DC, shifted by the TSP's NCO, with any amplitude. The tone takes the last NCO
///   and the mixer until it is disabled, so it can't be enabled while the mixer is used for a frequency offset.
/// The settings are written to the chip only while the generator is enabled.
class LMS7002M_ToneGenerator : public IToneGenerator
{
  public:
    LMS7002M_ToneGenerator(LMS7002M* chip, TRXDir dir, uint8_t channel);

    OpStatus Enabled(bool enabled) override;
    OpStatus SetAmplitude(double amplitude) override;
    OpStatus SetFrequency(double freq_weight) override;

  private:
    OpStatus Apply();
    OpStatus ApplyIfEnabled();
    OpStatus EnableMixer();
    OpStatus ReleaseMixer();
    bool IsMixerInUse();
    bool IsMixerUsedByTone();

    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
    double mAmplitude;
    double mFrequencyWeight;
};

/// @brief A sensor whose value is read by calling the given function.
class LMS7002M_Sensor : public ISensor
{
  public:
    /// @brief The function that reads the sensor value.
    using ReadFunction = std::function<OpStatus(double& value)>;

    LMS7002M_Sensor(std::string name, Units units, ReadFunction read);

    const std::string& GetName() const override { return mName; }
    Units GetUnits() const override { return mUnits; }
    OpStatus GetValue(double& value) override { return mRead(value); }

  private:
    std::string mName;
    Units mUnits;
    ReadFunction mRead;
};

/// @brief One of the LMS7002M gain stages (LNA, TIA, PGA, PAD, ...) of a single channel.
class LMS7002M_GainStage : public IGainStage
{
  public:
    LMS7002M_GainStage(
        LMS7002M* chip, TRXDir dir, uint8_t channel, eGainTypes type, std::string name, Units units, Range<double> range);

    const std::string& GetName() const override { return mName; }
    Units GetUnits() const override { return mUnits; }
    Range<double> GetRange() const override { return mRange; }

    OpStatus SetValue(double value) override;
    OpStatus GetValue(double& value) override;

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mChannel;
    std::string mName;
    Units mUnits;
    Range<double> mRange;
    eGainTypes mType;
};

/// @brief One Rx or Tx channel of the LMS7002M.
class LMS7002M_RFChannel : public IRFChannel
{
  public:
    static constexpr uint8_t GFIR_COUNT = 3;

    LMS7002M_RFChannel(
        LMS7002M* chip, TRXDir dir, uint8_t index, std::shared_ptr<ILOMixer> loMixer, std::shared_ptr<IOversampler> oversampler);
    ~LMS7002M_RFChannel() override;

    TRXDir GetDirection() const override { return mDir; }
    uint8_t GetIndex() const override { return mIndex; }
    TriState IsEnabled() override;

    IRFPath* GetRFPath() override { return mRFPath.get(); }
    ILPF* GetLPF() override { return mLPF.get(); }
    INCO* GetNCO() override { return mNCO.get(); }

    uint8_t GetGFIRCount() const override { return GFIR_COUNT; }
    IGFIR* GetGFIR(uint8_t index) override;

    uint8_t GetGainStageCount() const override { return static_cast<uint8_t>(mGainStages.size()); }
    IGainStage* GetGainStage(uint8_t index) override;

    ILOMixer* GetLOMixer() override { return mLOMixer.get(); }
    IDCCorrector* GetDCCorrector() override;
    IOversampler* GetOversampler() override { return mOversampler.get(); }
    IQuadratureErrorCorrector* GetQuadratureErrorCorrector() override { return mQEC.get(); }
    IToneGenerator* GetToneGenerator() override { return mToneGenerator.get(); }

  private:
    LMS7002M* mChip;
    TRXDir mDir;
    uint8_t mIndex;
    std::unique_ptr<LMS7002M_RFPath> mRFPath;
    std::unique_ptr<LMS7002M_LPF> mLPF;
    std::unique_ptr<LMS7002M_NCO> mNCO;
    std::array<std::unique_ptr<LMS7002M_GFIR>, GFIR_COUNT> mGFIR;
    std::vector<std::unique_ptr<LMS7002M_GainStage>> mGainStages;
    std::unique_ptr<IDCCorrector> mDC;
    std::unique_ptr<LMS7002M_QEC> mQEC;
    std::unique_ptr<LMS7002M_ToneGenerator> mToneGenerator;
    std::shared_ptr<ILOMixer> mLOMixer; ///< Shared by both channels
    std::shared_ptr<IOversampler> mOversampler; ///< Shared by both channels
};

} // namespace lime

#endif

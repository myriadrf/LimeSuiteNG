#ifndef LIME_LMS8001_H
#define LIME_LMS8001_H

#include "limesuiteng/OpStatus.h"
#include "limesuiteng/config.h"
#include "LMS8001_parameters.h"

#include <string>
#include <memory>

namespace lime {

class ISPI;
class LMS8001_RegistersMap;

class LIME_API LMS8001
{
  public:
    static constexpr uint8_t CHANNEL_COUNT = 4;
    static constexpr uint8_t PLL_PROFILE_COUNT = 8;
    static constexpr uint8_t LO_OUTPUT_COUNT = 4;

    /// Default reference clock frequency
    static constexpr double DEFAULT_REF_CLK_MHZ = 40.0;

    /// Temperature sensor transfer function: T = T0 + T1 * code + T2 * code^2 [°C]
    static constexpr double TEMPSENS_T0_DEFAULT = -105.45;
    static constexpr double TEMPSENS_T1 = 1.2646;
    static constexpr double TEMPSENS_T2 = -0.000548;

    LMS8001(std::shared_ptr<ISPI> port);
    virtual ~LMS8001();

    OpStatus ResetChip();
    OpStatus LoadConfig(const std::string& filename);
    OpStatus SaveConfig(const std::string& filename);

    /** @brief Reads a parameter
        @param channel Channel index (0-3), used by the Channel and HLMIX registers
        @param PLLprofile PLL profile index (0-7), used by the PLL profile registers
    */
    uint16_t Get_SPI_Reg_bits(
        const LMS8Parameter& param, bool fromChip = true, uint8_t channel = 0, uint8_t PLLprofile = 0, OpStatus* status = nullptr);
    uint16_t Get_SPI_Reg_bits(uint16_t address, uint8_t msb, uint8_t lsb, bool fromChip = true, OpStatus* status = nullptr);

    OpStatus Modify_SPI_Reg_bits(
        const LMS8Parameter& param, const uint16_t value, bool fromChip = true, uint8_t channel = 0, uint8_t PLLprofile = 0);
    OpStatus Modify_SPI_Reg_bits(uint16_t address, uint8_t msb, uint8_t lsb, uint16_t value, bool fromChip = true);
    OpStatus SPI_write(uint16_t address, uint16_t data);
    uint16_t SPI_read(uint16_t address, bool fromChip = true, OpStatus* status = 0);

    /// @brief Returns the parameter with the given name, or nullptr if there is none
    static const LMS8Parameter* FindParameter(const std::string& name);

    enum MemorySection {
        MS_ChipConfig = 0,
        MS_BiasLDOConfig,
        MS_Channel,
        MS_HLMIX,
        MS_PLLConfig,
        MS_PLLProfiles,
        MEMORY_SECTIONS_COUNT
    };
    virtual OpStatus SetDefaults(MemorySection module);

    double GetReferenceClock_MHz() const { return mRefClk_MHz; }
    void SetReferenceClock_MHz(double frequency) { mRefClk_MHz = frequency; }

    // Temperature sensor
    /// @brief Runs a temperature sensor conversion, enabling the sensor and the clock buffer for its duration
    OpStatus MeasureTemperatureCode(uint16_t& code);
    double TemperatureFromCode(double code) const;
    /// @brief Calibrates the sensor offset (T0), so that the given code reads as the given temperature
    void CalibrateTemperatureSensor(double code, double temperature_C);
    void ResetTemperatureSensorCalibration() { mTempSensT0 = TEMPSENS_T0_DEFAULT; }
    double GetTemperatureSensorOffset() const { return mTempSensT0; }

    // PLL
    /** @brief Coarse tunes the VCO of a PLL profile to the given frequency with the on-chip calibration state machine.
        Uses the profile's current integer mode, feedback and feed-forward divider settings.
        @param fVCO VCO frequency [Hz]
    */
    OpStatus TuneVCO(double fVCO, uint8_t profile);

    /** @brief Configures a PLL profile to generate the LO frequency: tunes the VCO, centers VTUNE,
        optimizes the loop filter and charge pump for the loop bandwidth, sets up fast lock and the LO distribution.
        @param fLO LO frequency [Hz]
        @param loopBW PLL loop bandwidth [Hz]
        @param pm Phase margin [deg]
        @param bwef Bandwidth extension factor in fast lock mode
        @param genIQ Generate quadrature in the LO distribution
    */
    OpStatus SmartTune(double fLO, double loopBW, double pm, double bwef, bool genIQ, uint8_t profile);

    /** @brief Sets the feed-forward divider modulus (divides by 2^modulus) of a PLL profile and enables its core
        @param setCoreDivider Also sets the divider core modulus and output select to match the modulus
    */
    OpStatus SetFeedForwardDivider(uint8_t modulus, uint8_t profile, bool setCoreDivider = true);

    /// @brief Selects the divide by 2 of a LO distribution output, enables the quadrature divider when any output uses it
    OpStatus SetLOOutputDivideBy2(uint8_t output, bool divideBy2, uint8_t profile);

    /// @brief Restores the PLL profile multiplexer, so that only PLL_CFG_INT_SEL selects the active profile
    OpStatus ResetPLLProfileSelection();

    /// @brief Returns the feedback divider ratio
    static double FeedbackDivisionRatio(bool pdiv2, uint16_t intmod, uint32_t fracmod);
    /// @brief Returns the VCO frequency [Hz] that the profile's feedback divider configuration gives
    double GetVCOFrequency(uint8_t profile);
    /// @brief Returns the PLL output frequency [Hz], after the feed-forward divider
    double GetPLLFrequency(uint8_t profile);
    /// @brief Returns the frequency [Hz] of a LO distribution output, 0 if it is disabled
    double GetLOOutputFrequency(uint8_t output, uint8_t profile);
    /// @brief Returns the fast lock duration [s]
    double GetFastLockTime(uint8_t profile);

    /// @brief Charge pump pulse current [uA] for the pulse control code
    static double ChargePumpPulseCurrent_uA(uint8_t ictCP, uint8_t code) { return code * 25.0 * ictCP / 16.0; }
    /// @brief Charge pump offset current [uA] for the offset control code
    static double ChargePumpOffsetCurrent_uA(uint8_t ictCP, uint8_t code) { return code * 6.25 * ictCP / 16.0; }

  private:
    uint16_t ReadPLL(const LMS8Parameter& param, uint8_t profile);
    OpStatus WritePLL(const LMS8Parameter& param, uint16_t value, uint8_t profile);

    OpStatus setFLOCK(double bwef, int flock_N, uint8_t profile);
    void setLD(int LD_VCT, uint8_t profile);
    OpStatus optimCPandLD(uint8_t profile);
    void setCP(int PULSE, int OFS, int ICT_CP, uint8_t profile);
    void setLPF(int C1, int C2, int R2, int C3, int R3, uint8_t profile);
    OpStatus setLOFREQ(double fLO, double fref, bool slfbenXBUF, bool genIQ, bool intMode, uint8_t profile);
    OpStatus configPLL(double fLO,
        double fref,
        bool slfbenXBUF,
        bool genIQ,
        bool intMode,
        double loopBW,
        double pm,
        bool fitKVCO,
        double bwef,
        int flock_N,
        uint8_t profile);

    double getNDIV(uint8_t profile);
    OpStatus centerVTUNE2(double fref, bool slfbenXBUF, uint8_t profile);
    OpStatus optim_PLL_LoopBW(double PM_deg, double fc, bool fitKVCO, uint8_t profile);
    void enablePLL(bool pdiv2, bool intMode, bool slfbenXBUF, uint8_t profile);
    OpStatus StartVCOCalibration(uint8_t profile);
    OpStatus vco_auto_ctune(uint8_t profile,
        double fVCO,
        double fref,
        bool slfbenXBUF,
        bool intMode,
        bool pdiv2 = false,
        int vtune_vct = 1,
        int vco_sel_force = 0,
        int vco_sel_init = 2,
        int freq_init_pos = 7,
        int freq_init = 0,
        int freq_settling_N = 4,
        int vtune_wait_N = 128,
        int vco_sel_freq_max = 250,
        int vco_sel_freq_min = 5);

    OpStatus SPI_write_batch(const uint16_t* spiAddr, const uint16_t* spiData, uint16_t cnt);
    OpStatus SPI_read_batch(const uint16_t* spiAddr, uint16_t* spiData, uint16_t cnt);

    class PLLProfileOverride;

    uint16_t MemorySectionAddresses[MEMORY_SECTIONS_COUNT][2];
    std::shared_ptr<lime::ISPI> controlPort;
    std::unique_ptr<LMS8001_RegistersMap> mRegistersMap;
    double mTempSensT0;
    double mRefClk_MHz;
};

} // namespace lime

#endif // LIME_LMS8001_H

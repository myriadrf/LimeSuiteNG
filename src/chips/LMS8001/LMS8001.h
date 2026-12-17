#ifndef LIME_LMS8001_H
#define LIME_LMS8001_H

// Temperature Sensor Default Coefficients
#define TEMPSENS_T0 -105.45
#define TEMPSENS_T1 1.2646
#define TEMPSENS_T2 -0.000548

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
    LMS8001(std::shared_ptr<ISPI> port);
    virtual ~LMS8001();

    OpStatus UploadAll();
    OpStatus DownloadAll();
    bool IsSynced();

    OpStatus ResetChip();
    OpStatus LoadConfig(const std::string& filename);
    OpStatus SaveConfig(const std::string& filename);

    uint16_t Get_SPI_Reg_bits(
        const LMS8Parameter& param, bool fromChip = true, uint8_t channel = 0, uint8_t PLLprofile = 0, OpStatus* status = nullptr);
    uint16_t Get_SPI_Reg_bits(uint16_t address, uint8_t msb, uint8_t lsb, bool fromChip = true, OpStatus* status = nullptr);

    OpStatus Modify_SPI_Reg_bits(
        const LMS8Parameter& param, const uint16_t value, bool fromChip = true, uint8_t channel = 0, uint8_t PLLprofile = 0);
    OpStatus Modify_SPI_Reg_bits(uint16_t address, uint8_t msb, uint8_t lsb, uint16_t value, bool fromChip = true);
    OpStatus SPI_write(uint16_t address, uint16_t data);
    uint16_t SPI_read(uint16_t address, bool fromChip = true, OpStatus* status = 0);

    LMS8Parameter findLMS8Param(char* field);

    uint8_t channel;
    uint8_t PLLprofile;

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

    double tempSens_T0;
    double mRefClk_MHz;

    OpStatus SmartTune(double fLO, double loopBW, double pm, double bwef, uint8_t channel, uint32_t profileIndex);

  private:
    uint16_t MemorySectionAddresses[MEMORY_SECTIONS_COUNT][2];
    void BackupAllRegisters();
    void RestoreAllRegisters();

    OpStatus setFLOCK(double bwef, int flock_N, uint8_t channel, uint32_t profileIndex);
    void setLD(int LD_VCT, uint8_t channel, uint32_t profileIndex);
    OpStatus optimCPandLD(uint8_t channel, uint32_t profileIndex);
    void setCP(int PULSE, int OFS, int ICT_CP, uint8_t channel, uint32_t profileIndex);
    void setLPF(int C1, int C2, int R2, int C3, int R3, uint8_t channel, uint32_t profileIndex);
    OpStatus setLOFREQ(double fLO, int fref, bool slfbenXBUF, bool genIQ, bool intMode, uint8_t channel, uint32_t profileIndex);
    OpStatus setFFDIV(int FFMOD, uint8_t channel, uint32_t profileIndex);
    OpStatus configPLL(double fLO,
        int fref,
        bool slfbenXBUF,
        bool genIQ,
        bool intMode,
        int loopBW,
        double pm,
        bool fitKVCO,
        double bwef,
        int flock_N,
        uint8_t channel,
        uint32_t profileIndex);

    double getNDIV(uint8_t channel, uint32_t profileIndex);
    OpStatus centerVTUNE2(int fref, bool slfbenXBUF, uint8_t channel, uint32_t profileIndex);
    OpStatus optim_PLL_LoopBW(double PM_deg, double fc, bool fitKVCO, uint8_t channel, uint32_t profileIndex);
    void enablePLL(bool pdiv2, bool intMode, bool slfbenXBUF, uint8_t channel, uint32_t profileIndex);
    OpStatus vco_auto_ctune(uint8_t channel,
        uint32_t profileIndex,
        double fVCO,
        int fref,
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
    OpStatus Modify_SPI_Reg_mask(const uint16_t* addr, const uint16_t* masks, const uint16_t* values, uint8_t start, uint8_t stop);

    std::shared_ptr<lime::ISPI> controlPort;
    LMS8001_RegistersMap* mRegistersMap;
};

} // namespace lime

#endif // LIME_LMS8001_H

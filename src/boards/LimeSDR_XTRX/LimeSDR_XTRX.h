#ifndef LIME_LIMESDR_XTRX_H
#define LIME_LIMESDR_XTRX_H

#include "boards/LMS7002M_SDRDevice.h"
#include "limesuiteng/PPSDO.h"

#include <vector>
#include <mutex>
#include <memory>

namespace lime {

class ITrimDAC;

class LimePCIe;
class ISerialPort;
class ISPI;
class ICSR;

static const float XTRX_DEFAULT_REFERENCE_CLOCK = 26e6;

/** @brief Class for managing the LimeSDR XTRX device. */
class LimeSDR_XTRX : public LMS7002M_SDRDevice
{
  public:
    LimeSDR_XTRX() = delete;
    LimeSDR_XTRX(std::shared_ptr<ISPI> spiLMS7002M,
        std::shared_ptr<ISPI> spiFPGA,
        std::shared_ptr<LimePCIe> port,
        std::shared_ptr<ISerialPort> control,
        double refClk = XTRX_DEFAULT_REFERENCE_CLOCK,
        uint32_t dmaChannel = 0);
    void SetSubDeviceIndex(uint32_t index);

    OpStatus Configure(const SDRConfig& config, uint8_t socIndex) override;

    OpStatus Init() override;

    OpStatus SetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double sampleRate, uint8_t oversample) override;

    double GetClockFreq(uint8_t clk_id, uint8_t channel) override;
    OpStatus SetClockFreq(uint8_t clk_id, double freq, uint8_t channel) override;

    OpStatus SPI(uint32_t chipSelect, const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override;

    OpStatus CustomParameterWrite(const std::vector<CustomParameterIO>& parameters) override;
    OpStatus CustomParameterRead(std::vector<CustomParameterIO>& parameters) override;

    ICSR* getICSR() override;

    OpStatus UploadMemory(eMemoryDevice device,
        uint8_t moduleIndex,
        const char* data,
        size_t length,
        UploadMemoryCallback callback,
        const UploadMemoryOptions& options = {}) override;
    OpStatus MemoryWrite(std::shared_ptr<DataStorage> storage, Region region, const void* data) override;
    OpStatus MemoryRead(std::shared_ptr<DataStorage> storage, Region region, void* data) override;

    virtual OpStatus OEMTest(OEMTestReporter* reporter) override;
    virtual OpStatus WriteSerialNumber(uint64_t serialNumber) override;

    OpStatus SetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t path) override;

    std::unique_ptr<lime::RFStream> StreamCreate(const StreamConfig& config, uint8_t moduleIndex) override;

  private:
    void LMSSetPath(TRXDir dir, uint8_t chan, uint8_t path);
    OpStatus LMS1_SetSampleRate(double f_Hz, uint8_t rxDecimation, uint8_t txInterpolation);
    static OpStatus LMS1_UpdateFPGAInterface(void* userData);

    enum class ePathLMS1_Tx : uint8_t { NONE, BAND1, BAND2 };

    struct TestData {
        TestData();
        uint32_t vctcxoMinCount{};
        uint32_t vctcxoMaxCount{};
        bool refClkPassed{};
        bool gnssPassed{};
        bool vctcxoPassed{};
        bool lmsChipPassed{};
        struct RFData {
            float frequency;
            float amplitude;
            bool passed;
        };
        RFData lnal[2]{};
        RFData lnaw[2]{};
        RFData lnah[2]{};
    };

    OpStatus ClkTest(OEMTestReporter& reporter, TestData& results);
    OpStatus VCTCXOTest(OEMTestReporter& reporter, TestData& results);
    OpStatus GNSSTest(OEMTestReporter& reporter, TestData& results);
    OpStatus LMS7002_Test(OEMTestReporter& reporter, TestData& results);
    OpStatus RunTestConfig(OEMTestReporter& reporter,
        TestData::RFData* results,
        const std::string& name,
        double LOFreq,
        int gain,
        int rxPath,
        double expectChA_dBFS,
        double expectChB_dBFS);
    OpStatus RFTest(OEMTestReporter& reporter, TestData& results);

    std::shared_ptr<ISPI> lms7002mPort;
    std::shared_ptr<ISPI> fpgaPort;
    std::shared_ptr<LimePCIe> mPort; ///< the device, its sample data is streamed through DMA channel mDMAChannel
    uint32_t mDMAChannel;
    uint32_t mDMAChannelCount; ///< read from the gateware, 0 if the device can't stream
    std::shared_ptr<ISerialPort> mSerialPort;
    std::unique_ptr<PPSDO> mPPSDO;
    std::shared_ptr<ITrimDAC> mTrimDAC;

    bool mConfigInProgress;
    uint32_t mSubDeviceIndex;
};

} // namespace lime

#endif // LIME_LIMESDR_XTRX_H

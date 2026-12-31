#ifndef LIME_LIMESDR_MICRO_H
#define LIME_LIMESDR_MICRO_H

#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/SDRDescriptor.h"
#include "protocols/LMS64CProtocol.h"

#include "boards/LMS7002M_SDRDevice.h"
#include "chips/EEPROM/EEPROM_I2C.h"
#include "chips/EEPROM/OEMDataStorage_M24xxxD.h"
#include "chips/ADF4002/ADF4002.h"

#include <cstdint>
#include <map>
#include <memory>
#include <vector>

#include "LA9310_TRX.h"

#include <vector>
#include <mutex>
#include <memory>

namespace lime {

class ITrimDAC;

class IComms;
class LimePCIe;
class RFStream;
class ISerialPort;
class ISPI;
class LMS64C_SPI;
class I2C_bus;
class LA9310;
class LA9310_I2C;
class LA9310_FW_Impl;
class GPS;
class PPSDO;
class RxAGC_LA9310;
class LimeSDR_Micro_NCO;
class LimeSDR_Micro_RFSOC;

class LIME_API LimeSDR_Micro : public LMS7002M_SDRDevice
{
  public:
    LimeSDR_Micro(std::shared_ptr<ISPI> spiRFsoc,
        std::shared_ptr<ISerialPort> control,
        std::shared_ptr<LA9310_PCIe> streamingPort,
        double refClk);
    ~LimeSDR_Micro();

    OpStatus Configure(const SDRConfig& config, uint8_t socIndex) override;
    const SDRDescriptor& GetDescriptor() const override;

    OpStatus Init() override;
    OpStatus SetFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double frequency) override;
    OpStatus Reset() override;
    OpStatus GetGPSLock(GPS::Status* status) override;

    double GetNCOFrequency(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double& phaseOffset) override;
    OpStatus SetNCOFrequency(
        uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t index, double frequency, double phaseOffset = -1.0) override;

    int GetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel) override;
    OpStatus SetNCOIndex(uint8_t moduleIndex, TRXDir trx, uint8_t channel, int16_t index, bool downconv) override;

    double GetNCOOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel) override;

    double GetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint32_t* rf_samplerate = nullptr) override;
    OpStatus SetSampleRate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double sampleRate, uint8_t oversample) override;

    OpStatus SetAntenna(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t path) override;

    OpStatus SetTestSignal(uint8_t moduleIndex,
        TRXDir direction,
        uint8_t channel,
        ChannelConfig::Direction::TestSignal signalConfiguration,
        int16_t dc_i = 0,
        int16_t dc_q = 0) override;
    ChannelConfig::Direction::TestSignal GetTestSignal(uint8_t moduleIndex, TRXDir direction, uint8_t channel) override;

    double GetClockFreq(uint8_t clk_id, uint8_t channel) override;
    OpStatus SetClockFreq(uint8_t clk_id, double freq, uint8_t channel) override;

    bool GetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel) override;
    OpStatus SetDCOffsetMode(uint8_t moduleIndex, TRXDir trx, uint8_t channel, bool isAutomatic) override;

    complex64f_t GetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel) override;
    OpStatus SetDCOffset(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& offset) override;

    complex64f_t GetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel) override;
    OpStatus SetIQBalance(uint8_t moduleIndex, TRXDir trx, uint8_t channel, const complex64f_t& balance) override;

    unsigned int ReadRegister(uint8_t moduleIndex, unsigned int address, bool useFPGA = false) override;
    OpStatus WriteRegister(uint8_t moduleIndex, unsigned int address, unsigned int value, bool useFPGA = false) override;

    OpStatus Calibrate(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double bandwidth) override;
    OpStatus AlignRxChannelsPhase(uint8_t moduleIndex) override;
    OpStatus ConfigureGFIR(
        uint8_t moduleIndex, TRXDir trx, uint8_t channel, ChannelConfig::Direction::GFIRFilter settings) override;

    std::vector<double> GetGFIRCoefficients(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID) override;
    OpStatus SetGFIRCoefficients(
        uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, std::vector<double> coefficients) override;
    OpStatus SetGFIR(uint8_t moduleIndex, TRXDir trx, uint8_t channel, uint8_t gfirID, bool enabled) override;

    uint64_t GetHardwareTimestamp(uint8_t moduleIndex) override;
    OpStatus SetHardwareTimestamp(uint8_t moduleIndex, const uint64_t now) override;

    OpStatus StreamSetup(const StreamConfig& config, uint8_t moduleIndex) override;
    void StreamStart(uint8_t moduleIndex) override;
    //void StreamStart(const std::vector<uint8_t>& moduleIndexes) override;
    void StreamStop(uint8_t moduleIndex) override;
    //void StreamStop(const std::vector<uint8_t>& moduleIndexes) override;
    void StreamDestroy(uint8_t moduleIndex) override;

    void StreamStatus(uint8_t moduleIndex, StreamStats* rx, StreamStats* tx) override;

    std::unique_ptr<lime::RFStream> StreamCreate(const StreamConfig& config, uint8_t moduleIndex) override;

    OpStatus SPI(uint32_t chipSelect, const uint32_t* MOSI, uint32_t* MISO, uint32_t count) override;

    OpStatus CustomParameterWrite(const std::vector<CustomParameterIO>& parameters) override;
    OpStatus CustomParameterRead(std::vector<CustomParameterIO>& parameters) override;

    void SetMessageLogCallback(LogCallbackType callback) override;

    OpStatus UploadMemory(eMemoryDevice device,
        uint8_t moduleIndex,
        const char* data,
        size_t length,
        UploadMemoryCallback callback,
        const UploadMemoryOptions& options = {}) override;
    OpStatus MemoryWrite(std::shared_ptr<DataStorage> storage, Region region, const void* data) override;
    OpStatus MemoryRead(std::shared_ptr<DataStorage> storage, Region region, void* data) override;

    OpStatus UploadTxWaveform(const StreamConfig& config, uint8_t moduleIndex, const void** samples, uint32_t count) override;

    OpStatus GPIORead(uint8_t* buffer, const size_t bufLength) override;
    OpStatus GPIOWrite(const uint8_t* buffer, const size_t bufLength) override;

    OpStatus I2CWrite(
        uint32_t bus, uint32_t soc, uint32_t offset, uint8_t offset_len, const uint8_t* data, uint32_t length) override;
    OpStatus I2CRead(uint32_t bus, uint32_t soc, uint32_t offset, uint8_t offset_len, uint8_t* data, uint32_t length) override;

    ICSR* getICSR() override;

    /// @brief The LA9310 does the data conversion, so the LMS7002M test signal generators do not reach the RF ports.
    /// Returns the VSPA Tx tone generator instead, which serves the only Tx pipeline (channel 0).
    IToneGenerator* GetToneGenerator(uint8_t moduleIndex, TRXDir trx, uint8_t channel, double* clockRate = nullptr) override;

    /// @brief The LMS7002M channels, with the VSPA IQ imbalance correctors and oversamplers in place of the LMS7002M
    /// ones, which are not in the data path.
    IRFSOC* GetRFSOC(uint8_t moduleIndex) override;

    virtual OpStatus OEMTest(OEMTestReporter* reporter) override;

    /// @brief Returns the OEM data storage in the EEPROM identification page.
    OEMDataStorage* GetOEMDataStorage() override;
    OpStatus ReadDeviceLog(std::string& log) override;

  public:
    struct TestData {
        TestData();
        struct RFData {
            float frequency;
            float amplitude;
            bool passed;
        };
        RFData lnal[2]{};
        RFData lnaw[2]{};
        RFData lnah[2]{};
        RFData band[2]{};
    };

    OpStatus RunRxTestConfig(OEMTestReporter& reporter,
        TestData::RFData* results,
        const std::string& name,
        int channelIndex,
        double LOFreq,
        int gain,
        int rxPath,
        double expectCh_dBFS);
    OpStatus RunTxTestConfig(OEMTestReporter& reporter,
        TestData::RFData* results,
        const std::string& name,
        int channelIndex,
        double LOFreq,
        int gain,
        int txPath,
        double expectedPeakval_dBFS);
    OpStatus RFTest(OEMTestReporter& reporter, TestData& results);
    OpStatus CalibrateRx(uint8_t channel);
    OpStatus CalibrateTx();
    /// @brief Calibrates the Rx analog DC with the LOs, gains and the transmitter as configured. With Rx and Tx on the same
    /// frequency (TDD) the Tx LO leakage is received as DC, which CalibrateRx() does not see: it turns the transmitter off
    /// and tunes its LO away. Has to follow both CalibrateRx() and CalibrateTx(), the Tx DC correction changes the leakage.
    void CalibrateRxDCWithTx(uint8_t channel);
    std::array<bool, 2> mRxDCCalibrated{}; ///< The Rx DC codes are from CalibrateRxDCWithTx()
    // SDRDescriptor mDeviceDescriptor;
    // LogCallbackType mCallback_logMessage;

    OpStatus LMSSetPath(TRXDir dir, uint8_t chan, uint8_t path);
    OpStatus LMS1_SetSampleRate(double f_Hz, uint8_t rxDecimation, uint8_t txInterpolation);
    static OpStatus LMS1_UpdateFPGAInterface(void* userData);
    /// @brief Loads the LMS7002M VCO CSW prediction models stored in the EEPROM into the host's LMS7002M driver, only
    /// on the first call after the device is opened or the models in the EEPROM were changed, so that opening the device
    /// does not read the EEPROM. Models without a valid record keep the built-in defaults.
    void LoadVCOCSWModels();
    /// @brief Computes the delays the VSPA firmware compensates in the timestamps from the current configuration (VSPA
    /// oversampling, converter rate, LMS7002M filters) and writes them into its channel configs. Call it while not
    /// streaming. No-op for firmware that does not compensate delays.
    void UpdateTimestampDelays();
    /// @brief Stops the Rx DC offset tracking (SetDCOffsetMode()) and the Rx AGC during Tx bursts when Rx and Tx are tuned to the same
    /// frequency (TDD), where the leakage of the own transmitter would bias the offset and lower the gain. No-op for firmware without them.
    void UpdateRxTxHold();
    /// @return Whether Rx and Tx have the same LO frequency.
    bool IsTDD();
    /// @brief Tells the M4 firmware and the host's model cache that the EEPROM region was written.
    void OnEEPROMWritten(uint32_t address, size_t length);

    enum class ePathLMS1_Tx : uint8_t { NONE, BAND1, BAND2 };

    std::shared_ptr<ISPI> lmsSPI;
    std::shared_ptr<ISPI> mADFComms; ///< the ADF4002 is on the LA9310 DSPI chip select 3, written by the M4
    std::unique_ptr<ADF4002> mADF;
    std::shared_ptr<ISerialPort> mSerialPort;
    std::shared_ptr<LA9310_PCIe> mStreamingPort;
    std::shared_ptr<LA9310_I2C> mI2C;
    EEPROM_I2C mEEPROM;
    /// OEM data in the M24xxx-D EEPROM identification page, 128 bytes that can be permanently write protected
    OEMDataStorage_M24xxxD mOEMDataStorage;

    std::shared_ptr<LA9310> la9310;
    std::shared_ptr<LA9310_FW_Impl> fw;
    std::shared_ptr<LA9310_IQStreamer> iqstreamer;
    std::shared_ptr<IToneGenerator> mTxToneGenerator;
    std::shared_ptr<GPS> gps;
    std::shared_ptr<PPSDO> ppsdo;
    std::shared_ptr<RxAGC_LA9310> rxAGC;
    std::shared_ptr<ITrimDAC> mTrimDAC;
    /// @return The VSPA NCO of an API channel, nullptr for an invalid channel. Both Tx channels share the only VSPA one.
    LimeSDR_Micro_NCO* GetNCO(TRXDir trx, uint8_t channel);
    void ResetNCOs();
    /// @brief SetLA9310SamplingRate() that keeps the NCO frequencies
    OpStatus SetConverterSampleRate(double sampleRate, uint32_t oversample);
    std::vector<std::unique_ptr<LimeSDR_Micro_NCO>> mRxNCOs; ///< by e_rx_channel
    std::vector<std::unique_ptr<LimeSDR_Micro_NCO>> mTxNCOs; ///< by e_tx_channel
    std::unique_ptr<LimeSDR_Micro_RFSOC> mRFSOC; ///< created on first GetRFSOC()

    bool mConfigInProgress;
    bool mVCOCSWModelsLoadAttempted{ false };
    /// The M4 firmware tunes the synthesizers (LIME_M4_SET_FREQUENCY_SX), cleared when the firmware doesn't support it
    bool mM4SetFrequencySX{ true };
};

} // namespace lime

#endif // LIME_LIMESDR_MICRO_H

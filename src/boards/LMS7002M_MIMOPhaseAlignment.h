#ifndef LIMESUITENG_LMS7002M_MIMOPHASEALIGNMENT_H
#define LIMESUITENG_LMS7002M_MIMOPHASEALIGNMENT_H

#include "limesuiteng/complex.h"
#include "limesuiteng/OpStatus.h"
#include "limesuiteng/types.h"

#include <cstdint>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace lime {

class SDRDevice;

/// @brief Calculates the phase difference (B - A) between two channels at a single DFT bin.
/// @param a The samples of the first channel.
/// @param b The samples of the second channel.
/// @param count The number of samples in each channel.
/// @param bin The DFT bin to evaluate (a tone at bin/count of the sample rate).
/// @return The phase difference in degrees, wrapped to [-180, 180].
double ChannelPhaseDifference(const complex16_t* a, const complex16_t* b, std::size_t count, double bin);

/// @brief Wraps the angle in degrees to [-180, 180].
double WrapDegrees(double degrees);

/// @brief The signal to noise ratio of a tone in a single DFT bin.
/// @param x The samples.
/// @param count The number of samples.
/// @param bin The DFT bin of the tone.
/// @return The power in the tone bin relative to the average power of the other bins, excluding DC, in dB.
double ToneSNR(const complex16_t* x, std::size_t count, double bin);

/// @brief The LMS7002M MIMO Rx channel alignment procedure from "LimeSDR-USB v1.4 - MIMO channel alignment"
/// (LimeSDR_channel_alignment.pdf), implemented on top of the generic SDRDevice API: LMS7002M register access
/// and a two channel Rx RFStream, so it works with any LMS7002M based board. Used by
/// LMS7002M_SDRDevice::AlignRxChannelsPhase(), the steps are public for the hardware tests.
///
/// It creates its own Rx streams, so the device must not be streaming while it runs.
///
/// The four known causes of a random Rx channel phase offset are:
///  - 2.1 one LML sample offset in RxTSP->LML, fixed by AlignRxTSP()
///  - 2.2 one TSP clock offset in AFE->RxTSP and 2.3 multiple CGEN clocks offset in the AFE, fixed by AlignRxRF()
///  - 2.4 180 degree offset of the Rx quadrature generators, fixed by AlignQuadrature()
class LMS7002M_MIMOPhaseAlignment
{
  public:
    /// @brief The result of the AlignRxRF() search.
    struct RxRFResult {
        bool found{ false }; ///< Whether the channels have been aligned.
        int attempts{ 0 }; ///< The number of CGEN resets it took.
        double expectedDifference{ 0 }; ///< The expected difference of the offsets at the two tone frequencies, degrees.
        double tolerance{ 0 }; ///< The allowed deviation from the expected difference, degrees.
        double offset1{ 0 }; ///< The channel phase offset with the tone at SampleRate/16, degrees.
        double offset2{ 0 }; ///< The channel phase offset with the tone at SampleRate/8, degrees.
    };

    /// @brief The result of the AlignQuadrature() search.
    struct QuadratureResult {
        bool found{ false }; ///< Whether the quadrature generators have been aligned.
        int attempts{ 0 }; ///< The number of measurements it took.
        int vcoToggles{ 0 }; ///< How many times RstRxIQGen() got stuck and the SXR VCO was power cycled instead.
        double offset{ 0 }; ///< The final channel phase offset, degrees.
        double toneSNR{ 0 }; ///< The weaker channel's test tone SNR in the last measurement, dB.
        bool noSignal{ false }; ///< The test tone was too weak on a channel to measure its phase.
    };

    /// @param device The device to align, its Rx channels 0 and 1 of the given module are used.
    /// @param moduleIndex The index of the LMS7002M chip on the device.
    LMS7002M_MIMOPhaseAlignment(SDRDevice* device, uint8_t moduleIndex);

    /// @brief Configures internal RF loopbacks with the same TxTSP DC test signal on both channels, resets the CGEN
    /// clocks into a random state and searches for the state in which the Rx channels are aligned (3.1).
    /// @param restoreValues Whether to restore the chip registers and LO frequencies when done.
    /// @param maxAttempts The maximum number of CGEN resets to try.
    RxRFResult AlignRxRF(bool restoreValues = true, int maxAttempts = 200);

    /// @brief Receives samples of both Rx channels and returns their phase difference (B - A) at the given tone
    /// frequency (3.2).
    /// @param toneFrequency The tone offset from the Rx LO, in Hz. It has to be an integer number of DFT bins.
    /// @return The phase difference in degrees, or nothing if the samples could not be received or the tone is weaker
    /// than minToneSNR on a channel (GetLastToneSNR() tells which).
    std::optional<double> GetPhaseOffset(double toneFrequency);

    /// @brief The weaker channel's tone SNR of the last GetPhaseOffset(), NaN if it did not receive samples.
    double GetLastToneSNR() const;

    /// @brief The minimal test tone SNR (dB per DFT bin) for its phase to be measured, at 20 dB the phase noise is a few
    /// degrees.
    static constexpr double minToneSNR = 20.0;

    /// @brief Aligns the RxTSP->LML samples of both channels using RxTSP NCO test signals (3.3).
    /// @param maxAttempts The maximum number of RxTSP resets to try.
    /// @return The number of RxTSP resets done until the channels matched, or nothing if they did not.
    std::optional<int> AlignRxTSP(int maxAttempts = 100);

    /// @brief Corrects the 180 degree flip between the Rx quadrature generators (3.4), on the Rx path in use.
    /// Only Tx A transmits. With LNAL and LNAW channel A receives it through the internal loopback (Tx Band2 -> LNAL,
    /// Tx Band1 -> LNAW) and channel B its leakage. LNAH has no internal loopback, both channels need leakage or an over
    /// the air signal. The channels are taken as aligned when they are within 90 degrees: only one of the two states
    /// is, so the result is reproducible, but how far it is from the generators being in phase depends on the leakage.
    /// RstRxIQGen() resets the generators, with the SXR VCO power cycled when that keeps giving the same state.
    /// @param restoreValues Whether to restore the chip registers and LO frequencies when done.
    /// @param maxAttempts The maximum number of Rx quadrature generator resets to try.
    /// @param reference The channels phase offset the aligned state is within 90 degrees of, 0 in the original
    /// procedure.
    QuadratureResult AlignQuadrature(bool restoreValues = true, int maxAttempts = 100, double reference = 0.0);

    /// @brief Resets the Rx quadrature generators of both channels (3.5).
    OpStatus RstRxIQGen();

    /// @brief Power cycles and tunes again the SXR VCO, which leaves the Rx quadrature generators in a random state.
    OpStatus ToggleSXRVCO();

    /// @brief Configures the RF loopback test configuration used by AlignRxRF().
    OpStatus ConfigureRxRFLoopback();

    /// @brief Configures the leakage based loopback test configuration used by AlignQuadrature() for the Rx path in
    /// use.
    OpStatus ConfigureQuadratureLoopback();
    /// @brief Configures the test configuration used by AlignQuadrature() for the given Rx path.
    /// @param pathRFE The SEL_PATH_RFE value: 1 - LNAH, 2 - LNAL, 3 - LNAW.
    OpStatus ConfigureQuadratureLoopback(uint8_t pathRFE);

    /// @brief Measures the channels phase offset in the AlignQuadrature() test configuration and restores the
    /// configuration. It does not change the Rx path, so it does not disturb the quadrature generators.
    std::optional<double> MeasureQuadratureOffset();

    /// @brief Measures the channels phase offset in the AlignRxRF() test configuration (SampleRate/16 tone) and
    /// restores the configuration. Switching to and from the LNAL loopback can flip the Rx quadrature generators, the
    /// offset is meaningful modulo 180 degrees.
    std::optional<double> MeasureRxRFOffset();

    /// @brief The Rx path of channel A (SEL_PATH_RFE): 0 - none, 1 - LNAH, 2 - LNAL, 3 - LNAW.
    uint8_t GetRxPathRFE();
    /// @brief Whether the Rx path has an internal loopback from the Tx: LNAL (Tx Band2) and LNAW (Tx Band1).
    static bool HasInternalLoopback(uint8_t pathRFE);

    static constexpr uint8_t pathLNAH = 1; ///< SEL_PATH_RFE of LNAH
    static constexpr uint8_t pathLNAL = 2; ///< SEL_PATH_RFE of LNAL
    static constexpr uint8_t pathLNAW = 3; ///< SEL_PATH_RFE of LNAW

    /// @brief Reads the samples of both Rx channels from a freshly started stream.
    /// @param a The channel A samples.
    /// @param b The channel B samples.
    /// @param count The number of samples to keep from each channel.
    OpStatus ReceiveSamples(std::vector<complex16_t>& a, std::vector<complex16_t>& b, std::size_t count);

    /// @brief Checks that the device can stream both Rx channels of the module at once, which the procedure needs.
    bool IsMIMOStreamSupported();

    /// @brief The Rx sample rate the procedure works at.
    double GetRxSampleRate() const;

    /// @brief The Rx LO frequency used for the loopback measurements.
    static constexpr double loopbackFrequency = 450e6;
    /// @brief The number of samples used by GetPhaseOffset().
    static constexpr std::size_t phaseSamplesCount = 4096;

  private:
    /// @brief Backup of the LMS7002M registers this procedure changes, so they can be restored the way
    /// LMS7002M::RestoreRegisterMap() does it: only the changed registers are written back.
    struct RegisterBackup {
        std::map<std::pair<uint8_t, uint16_t>, uint16_t> values; ///< (channel, address) -> value
        uint16_t reg0020{ 0 };
        double rxLO{ 0 };
        double txLO{ 0 };
    };
    RegisterBackup Backup();
    OpStatus Restore(const RegisterBackup& backup);

    OpStatus Write(uint16_t address, uint16_t value);
    uint16_t Read(uint16_t address);
    /// @brief Selects which channel registers the SPI accesses go to (MAC: 1 - A, 2 - B, 3 - both).
    OpStatus SelectChannel(uint8_t mac);
    /// @brief Sets the LO frequency, unless it already is at it.
    OpStatus SetLO(TRXDir dir, double frequency);

    SDRDevice* device;
    uint8_t moduleIndex;
    double lastToneSNR{ 0 };
};

} // namespace lime

#endif // LIMESUITENG_LMS7002M_MIMOPHASEALIGNMENT_H

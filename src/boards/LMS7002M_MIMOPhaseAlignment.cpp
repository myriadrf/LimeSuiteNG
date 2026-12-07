#include "LMS7002M_MIMOPhaseAlignment.h"

#include "limesuiteng/RFStream.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/StreamConfig.h"
#include "limesuiteng/StreamMeta.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <limits>

namespace lime {

namespace {

constexpr double pi = 3.14159265358979323846;

/// The LMS7002M registers the alignment procedure writes, they get restored afterwards. The SX registers are not here,
/// the LO frequencies are restored through SetFrequency() instead.
constexpr std::array<uint16_t, 2> sharedRegisters{ 0x0082, 0x0086 };
constexpr std::array<uint16_t, 16> channelRegisters{
    0x0100, 0x0101, 0x0103, 0x0105, 0x0108, 0x010C, 0x010D, 0x0113, 0x0118, 0x0119, 0x0124, 0x0200, 0x0208, 0x0400, 0x0404, 0x040C
};

/// MAC values of the 0x0020 register
constexpr uint8_t macA = 1;
constexpr uint8_t macB = 2;
constexpr uint8_t macAB = 3;

} // namespace

double WrapDegrees(double degrees)
{
    degrees = std::fmod(degrees, 360.0);
    if (degrees < -180.0)
        degrees += 360.0;
    if (degrees > 180.0)
        degrees -= 360.0;
    return degrees;
}

double ChannelPhaseDifference(const complex16_t* a, const complex16_t* b, std::size_t count, double bin)
{
    // single DFT bin of both channels
    std::complex<double> xA(0, 0);
    std::complex<double> xB(0, 0);
    for (std::size_t n = 0; n < count; ++n)
    {
        const std::complex<double> mult = std::polar(1.0, -2.0 * pi * bin * static_cast<double>(n) / static_cast<double>(count));
        xA += std::complex<double>(a[n].real(), a[n].imag()) * mult;
        xB += std::complex<double>(b[n].real(), b[n].imag()) * mult;
    }
    const double phaseA = std::arg(xA) * 180.0 / pi;
    const double phaseB = std::arg(xB) * 180.0 / pi;
    return WrapDegrees(phaseB - phaseA);
}

double ToneSNR(const complex16_t* x, std::size_t count, double bin)
{
    // tone and DC bins, the rest of the energy is noise and spurs (Parseval)
    std::complex<double> tone(0, 0);
    std::complex<double> dc(0, 0);
    double energy = 0;
    for (std::size_t n = 0; n < count; ++n)
    {
        const std::complex<double> sample(x[n].real(), x[n].imag());
        tone += sample * std::polar(1.0, -2.0 * pi * bin * static_cast<double>(n) / static_cast<double>(count));
        dc += sample;
        energy += std::norm(sample);
    }
    const double toneBin = std::norm(tone);
    const double noiseBin =
        std::max(count * energy - toneBin - std::norm(dc), 0.0) / static_cast<double>(std::max<std::size_t>(count - 2, 1));
    if (toneBin <= 0)
        return -std::numeric_limits<double>::infinity();
    if (noiseBin <= 0)
        return std::numeric_limits<double>::infinity();
    return 10 * std::log10(toneBin / noiseBin);
}

LMS7002M_MIMOPhaseAlignment::LMS7002M_MIMOPhaseAlignment(SDRDevice* device, uint8_t moduleIndex)
    : device(device)
    , moduleIndex(moduleIndex)
{
}

double LMS7002M_MIMOPhaseAlignment::GetRxSampleRate() const
{
    return device->GetSampleRate(moduleIndex, TRXDir::Rx, 0);
}

OpStatus LMS7002M_MIMOPhaseAlignment::Write(uint16_t address, uint16_t value)
{
    return device->WriteRegister(moduleIndex, address, value);
}

uint16_t LMS7002M_MIMOPhaseAlignment::Read(uint16_t address)
{
    return device->ReadRegister(moduleIndex, address);
}

OpStatus LMS7002M_MIMOPhaseAlignment::SetLO(TRXDir dir, double frequency)
{
    // Tuning the SXR can flip the Rx quadrature generators, so it is not retuned to the frequency it already has
    if (std::abs(device->GetFrequency(moduleIndex, dir, 0) - frequency) < 1.0)
        return OpStatus::Success;
    return device->SetFrequency(moduleIndex, dir, 0, frequency);
}

OpStatus LMS7002M_MIMOPhaseAlignment::SelectChannel(uint8_t mac)
{
    return Write(0x0020, (Read(0x0020) & ~0x0003) | mac);
}

LMS7002M_MIMOPhaseAlignment::RegisterBackup LMS7002M_MIMOPhaseAlignment::Backup()
{
    RegisterBackup backup;
    backup.reg0020 = Read(0x0020);
    backup.rxLO = device->GetFrequency(moduleIndex, TRXDir::Rx, 0);
    backup.txLO = device->GetFrequency(moduleIndex, TRXDir::Tx, 0);
    for (uint16_t address : sharedRegisters)
        backup.values[{ 0, address }] = Read(address);
    for (uint8_t ch = 0; ch < 2; ++ch)
    {
        SelectChannel(ch == 0 ? macA : macB);
        for (uint16_t address : channelRegisters)
            backup.values[{ ch, address }] = Read(address);
    }
    Write(0x0020, backup.reg0020);
    return backup;
}

OpStatus LMS7002M_MIMOPhaseAlignment::Restore(const RegisterBackup& backup)
{
    OpStatus status = OpStatus::Success;
    auto check = [&status](OpStatus s) {
        if (status == OpStatus::Success)
            status = s;
    };
    for (uint8_t ch = 0; ch < 2; ++ch)
    {
        check(SelectChannel(ch == 0 ? macA : macB));
        for (uint16_t address : channelRegisters)
        {
            const uint16_t value = backup.values.at({ ch, address });
            if (Read(address) != value)
                check(Write(address, value));
        }
    }
    for (uint16_t address : sharedRegisters)
    {
        const uint16_t value = backup.values.at({ 0, address });
        if (Read(address) != value)
            check(Write(address, value));
    }
    check(Write(0x0020, backup.reg0020));
    check(SetLO(TRXDir::Rx, backup.rxLO));
    check(SetLO(TRXDir::Tx, backup.txLO));
    return status;
}

bool LMS7002M_MIMOPhaseAlignment::IsMIMOStreamSupported()
{
    StreamConfig config;
    config.channels[TRXDir::Rx] = { 0, 1 };
    config.format = DataFormat::I16;
    config.linkFormat = DataFormat::I16;
    return device->StreamCreate(config, moduleIndex) != nullptr;
}

OpStatus LMS7002M_MIMOPhaseAlignment::ReceiveSamples(std::vector<complex16_t>& a, std::vector<complex16_t>& b, std::size_t count)
{
    // A new stream starts with empty buffers, so no old samples are received. The first samples are still skipped,
    // the hardware path can take a moment to settle after the stream enable.
    constexpr std::size_t samplesToSkip = 4096;
    const std::size_t total = samplesToSkip + count;

    StreamConfig config;
    config.channels[TRXDir::Rx] = { 0, 1 };
    config.format = DataFormat::I16;
    config.linkFormat = DataFormat::I16;

    std::unique_ptr<RFStream> stream = device->StreamCreate(config, moduleIndex);
    if (!stream)
        return OpStatus::Error;

    std::vector<complex16_t> bufferA(total);
    std::vector<complex16_t> bufferB(total);
    OpStatus status = stream->Start();
    if (status != OpStatus::Success)
        return status;

    std::size_t received = 0;
    while (received < total)
    {
        complex16_t* const dest[2] = { bufferA.data() + received, bufferB.data() + received };
        StreamRxMeta meta{};
        const uint32_t got = stream->Receive(dest, total - received, &meta);
        if (got == 0)
        {
            status = OpStatus::Timeout;
            break;
        }
        received += got;
    }
    stream->Stop();
    if (status != OpStatus::Success)
        return status;

    a.assign(bufferA.end() - count, bufferA.end());
    b.assign(bufferB.end() - count, bufferB.end());
    return OpStatus::Success;
}

std::optional<double> LMS7002M_MIMOPhaseAlignment::GetPhaseOffset(double toneFrequency)
{
    lastToneSNR = std::numeric_limits<double>::quiet_NaN();
    std::vector<complex16_t> a;
    std::vector<complex16_t> b;
    if (ReceiveSamples(a, b, phaseSamplesCount) != OpStatus::Success)
        return std::nullopt;

    const double bin = toneFrequency / GetRxSampleRate() * phaseSamplesCount;
    lastToneSNR = std::min(ToneSNR(a.data(), phaseSamplesCount, bin), ToneSNR(b.data(), phaseSamplesCount, bin));
    if (lastToneSNR < minToneSNR)
        return std::nullopt;
    return ChannelPhaseDifference(a.data(), b.data(), phaseSamplesCount, bin);
}

double LMS7002M_MIMOPhaseAlignment::GetLastToneSNR() const
{
    return lastToneSNR;
}

std::optional<int> LMS7002M_MIMOPhaseAlignment::AlignRxTSP(int maxAttempts)
{
    // backup values
    const uint16_t reg20 = Read(0x0020);
    SelectChannel(macA);
    const std::array<uint16_t, 2> regsA{ Read(0x0400), Read(0x040C) };
    SelectChannel(macB);
    const std::array<uint16_t, 2> regsB{ Read(0x0400), Read(0x040C) };

    // both channels RxTSP generate the same NCO test signal
    Write(0x0020, 0xFFFF);
    Write(0x0400, 0x8085);
    Write(0x040C, 0x01FF);

    std::optional<int> result;
    std::vector<complex16_t> a;
    std::vector<complex16_t> b;
    for (int i = 0; i < maxAttempts; ++i)
    {
        // reset RxTSP and LML Rx FIFO of both channels at the same time
        Write(0x0020, 0x55FE);
        Write(0x0020, 0xFFFD);
        if (ReceiveSamples(a, b, 512) != OpStatus::Success)
            break;
        // a constant signal (no samples or a dead RxTSP) would match without telling anything
        const bool isTone = std::any_of(a.begin(), a.end(), [&a](const complex16_t& x) { return x != a.front(); });
        if (isTone && a == b)
        {
            result = i + 1;
            break;
        }
    }

    // restore values
    Write(0x0020, 0xFFFD);
    Write(0x0400, regsA[0]);
    Write(0x040C, regsA[1]);
    Write(0x0020, 0xFFFE);
    Write(0x0400, regsB[0]);
    Write(0x040C, regsB[1]);
    Write(0x0020, reg20);
    return result;
}

OpStatus LMS7002M_MIMOPhaseAlignment::ConfigureRxRFLoopback()
{
    // The original procedure also resets RFE, RBB, TBB and TRF to their defaults first. The default values are not
    // accessible through SDRDevice, these sections are left as Configure() set them instead.
    constexpr std::array<std::pair<uint16_t, uint16_t>, 15> registers{ {
        { 0x0020, 0xFFFF },
        { 0x010C, 0x88C5 },
        { 0x010D, 0x0117 },
        { 0x0113, 0x024A },
        { 0x0118, 0x418C },
        { 0x0100, 0x4039 },
        { 0x0101, 0x7801 },
        { 0x0103, 0x0612 },
        { 0x0108, 0x318C },
        { 0x0082, 0x8001 },
        { 0x0200, 0x008D },
        { 0x0208, 0x01FB },
        { 0x0400, 0x8081 },
        { 0x040C, 0x01FF },
        { 0x0404, 0x0006 },
    } };
    for (const auto& [address, value] : registers)
    {
        OpStatus status = Write(address, value);
        if (status != OpStatus::Success)
            return status;
    }

    // same DC test signal on both TxTSP, the chip driver works on one channel at a time (MAC = A)
    Write(0x0020, 0xFFFD);
    ChannelConfig::Direction::TestSignal dc{ true, true };
    for (uint8_t ch = 0; ch < 2; ++ch)
    {
        OpStatus status = device->SetTestSignal(moduleIndex, TRXDir::Tx, ch, dc, 0x3FFF, 0x3FFF);
        if (status != OpStatus::Success)
            return status;
    }
    return SetLO(TRXDir::Rx, loopbackFrequency);
}

LMS7002M_MIMOPhaseAlignment::RxRFResult LMS7002M_MIMOPhaseAlignment::AlignRxRF(bool restoreValues, int maxAttempts)
{
    RxRFResult result;
    const RegisterBackup backup = Backup();

    if (ConfigureRxRFLoopback() != OpStatus::Success)
    {
        if (restoreValues)
            Restore(backup);
        return result;
    }

    const double srate = GetRxSampleRate();
    // Expected difference between the offsets at the two frequencies (degrees per MHz of the sample rate) and its
    // tolerance (degrees), for each RxTSP decimation (HBD_OVR_RXTSP)
    constexpr std::array<double, 5> offsets{ 1.15 / 60.0, 1.1 / 40.0, 0.55 / 20.0, 0.2 / 10.0, 0.18 / 5.0 };
    constexpr std::array<double, 5> tolerance{ 0.9, 0.45, 0.25, 0.14, 0.06 };
    int dec = device->GetParameter(moduleIndex, 0, 0x0403, 14, 12); // HBD_OVR_RXTSP
    if (dec > 4)
        dec = 0;
    result.expectedDifference = offsets.at(dec) * srate / 1e6;
    result.tolerance = tolerance.at(dec);

    for (int i = 0; i < maxAttempts; ++i)
    {
        result.attempts = i + 1;
        // bring the CGEN clocks offsets to a random state
        device->SetParameter(moduleIndex, 0, 0x0086, 4, 4, 1); // PD_FDIV_O_CGEN
        device->SetParameter(moduleIndex, 0, 0x0086, 4, 4, 0);
        AlignRxTSP();
        SelectChannel(macA);

        device->SetFrequency(moduleIndex, TRXDir::Tx, 0, loopbackFrequency + srate / 16.0);
        const std::optional<double> offset1 = GetPhaseOffset(srate / 16.0);
        if (!offset1)
            break;
        device->SetFrequency(moduleIndex, TRXDir::Tx, 0, loopbackFrequency + srate / 8.0);
        const std::optional<double> offset2 = GetPhaseOffset(srate / 8.0);
        if (!offset2)
            break;

        result.offset1 = *offset1;
        result.offset2 = *offset2;
        const double diff = WrapDegrees(*offset1 - *offset2);
        if (std::abs(diff - result.expectedDifference) < result.tolerance)
        {
            result.found = true;
            break;
        }
    }

    if (restoreValues)
        Restore(backup);
    return result;
}

uint8_t LMS7002M_MIMOPhaseAlignment::GetRxPathRFE()
{
    const uint16_t reg20 = Read(0x0020);
    SelectChannel(macA);
    const uint8_t path = (Read(0x010D) >> 7) & 0x3; // SEL_PATH_RFE
    Write(0x0020, reg20);
    return path;
}

bool LMS7002M_MIMOPhaseAlignment::HasInternalLoopback(uint8_t pathRFE)
{
    return pathRFE == pathLNAL || pathRFE == pathLNAW;
}

OpStatus LMS7002M_MIMOPhaseAlignment::ConfigureQuadratureLoopback()
{
    return ConfigureQuadratureLoopback(GetRxPathRFE());
}

OpStatus LMS7002M_MIMOPhaseAlignment::ConfigureQuadratureLoopback(uint8_t pathRFE)
{
    // Tx A transmits a DC test signal, Tx B is disabled, so Rx B receives it only through leakage
    constexpr std::array<std::pair<uint16_t, uint16_t>, 12> registers{ {
        { 0x0020, 0xFFFF },
        { 0x0113, 0x0046 },
        { 0x0118, 0x418C },
        { 0x0100, 0x4039 },
        { 0x0101, 0x7801 },
        { 0x0108, 0x318C },
        { 0x0082, 0x8001 },
        { 0x0200, 0x008D },
        { 0x0208, 0x01FB },
        { 0x0400, 0x8081 },
        { 0x040C, 0x01FF },
        { 0x0404, 0x0006 },
    } };
    for (const auto& [address, value] : registers)
    {
        OpStatus status = Write(address, value);
        if (status != OpStatus::Success)
            return status;
    }
    // LNAH has no internal loopback, the TXPAD loopback is not needed and Tx A transmits at full power, for an over the
    // air loopback
    if (!HasInternalLoopback(pathRFE))
        Write(0x0101, 0x7800);

    Write(0x0020, 0xFFFD);
    ChannelConfig::Direction::TestSignal dc{ true, true };
    for (uint8_t ch = 0; ch < 2; ++ch)
    {
        OpStatus status = device->SetTestSignal(moduleIndex, TRXDir::Tx, ch, dc, 0x3FFF, 0x3FFF);
        if (status != OpStatus::Success)
            return status;
    }

    // The Rx path stays the one in use, changing it can flip the quadrature generators. Only LNAL and LNAW have an
    // internal loopback: Tx Band2 -> loopback 2 -> LNAL, Tx Band1 -> loopback 1 -> LNAW.
    auto selectRfePath = [this, pathRFE]() {
        switch (pathRFE)
        {
        case pathLNAL:
            Write(0x010D, 0x0117);
            Write(0x010C, 0x88C5); // loopback 2 on, LNA off
            break;
        case pathLNAW:
            Write(0x010D, 0x018F);
            Write(0x010C, 0x88A5); // loopback 1 on, LNA off
            break;
        default:
            // LNAH: the LNA on and both loopbacks off and shorted, the signal comes through leakage or over the air.
            // EN_DCOFF_RXFE_RFE and EN_NEXTRX_RFE (the LO daisy chain to RXFE2) are kept.
            Write(0x010D, (Read(0x010D) & 0x0041) | (pathLNAH << 7) | 0x001E);
            Write(0x010C, 0x8865);
            break;
        }
    };

    // channel B: Tx disabled, higher Rx gain
    Write(0x0020, 0xFFFE);
    Write(0x0105, 0x0006);
    Write(0x0100, 0x4038);
    Write(0x0113, 0x007F);
    Write(0x0119, 0x529B);
    selectRfePath();
    // channel A, with LNAH the Tx band stays as it is configured, it selects which antenna transmits
    Write(0x0020, 0xFFFD);
    if (pathRFE == pathLNAL)
        Write(0x0103, 0x0612);
    else if (pathRFE == pathLNAW)
        Write(0x0103, 0x0A12);
    selectRfePath();
    Write(0x0119, 0x5293);
    return OpStatus::Success;
}

LMS7002M_MIMOPhaseAlignment::QuadratureResult LMS7002M_MIMOPhaseAlignment::AlignQuadrature(
    bool restoreValues, int maxAttempts, double reference)
{
    QuadratureResult result;
    const RegisterBackup backup = Backup();
    const uint8_t pathRFE = GetRxPathRFE();

    if (ConfigureQuadratureLoopback(pathRFE) != OpStatus::Success)
    {
        if (restoreValues)
            Restore(backup);
        return result;
    }

    const double srate = GetRxSampleRate();
    const double freq = device->GetFrequency(moduleIndex, TRXDir::Rx, 0);
    SetLO(TRXDir::Tx, freq + srate / 16.0);

    // Only one of the two quadrature states is within 90 degrees, so the state found is the same every time, even when
    // the leakage that channel B receives makes it not the one with the quadrature generators in phase.
    // Depending on the LO divider and the path RstRxIQGen() can end in the same state every time, if that is not
    // the wanted one, power cycling the SXR VCO brings the generators to a random state instead.
    auto sameQuadrature = [](double a, double b) { return std::abs(WrapDegrees(a - b)) <= 90.0; };
    constexpr int maxStuck = 3;
    int stuck = 0;
    std::optional<double> previous;
    for (int i = 0; i < maxAttempts; ++i)
    {
        result.attempts = i + 1;
        const std::optional<double> offset = GetPhaseOffset(srate / 16.0);
        result.toneSNR = lastToneSNR;
        if (!offset)
        {
            result.noSignal = !std::isnan(lastToneSNR);
            break;
        }
        result.offset = *offset;
        if (sameQuadrature(*offset, reference))
        {
            result.found = true;
            break;
        }
        stuck = previous && sameQuadrature(*previous, *offset) ? stuck + 1 : 0;
        previous = offset;
        if (stuck >= maxStuck)
        {
            ++result.vcoToggles;
            stuck = 0;
            previous.reset();
            ToggleSXRVCO();
        }
        else
            RstRxIQGen();
    }

    if (restoreValues)
        Restore(backup);
    return result;
}

OpStatus LMS7002M_MIMOPhaseAlignment::ToggleSXRVCO()
{
    const uint16_t reg20 = Read(0x0020);
    SelectChannel(macA); // SXR
    const uint16_t reg11C = Read(0x011C);
    OpStatus status = Write(0x011C, reg11C | 0x2); // PD_VCO
    if (status == OpStatus::Success)
        status = Write(0x011C, reg11C);
    // tune it again, even though the frequency did not change
    if (status == OpStatus::Success)
        status = device->SetFrequency(moduleIndex, TRXDir::Rx, 0, device->GetFrequency(moduleIndex, TRXDir::Rx, 0));
    Write(0x0020, reg20);
    return status;
}

std::optional<double> LMS7002M_MIMOPhaseAlignment::MeasureQuadratureOffset()
{
    const RegisterBackup backup = Backup();
    std::optional<double> offset;
    if (ConfigureQuadratureLoopback() == OpStatus::Success)
    {
        const double srate = GetRxSampleRate();
        if (SetLO(TRXDir::Tx, device->GetFrequency(moduleIndex, TRXDir::Rx, 0) + srate / 16.0) == OpStatus::Success)
            offset = GetPhaseOffset(srate / 16.0);
    }
    Restore(backup);
    return offset;
}

std::optional<double> LMS7002M_MIMOPhaseAlignment::MeasureRxRFOffset()
{
    const RegisterBackup backup = Backup();
    std::optional<double> offset;
    if (ConfigureRxRFLoopback() == OpStatus::Success)
    {
        const double srate = GetRxSampleRate();
        if (SetLO(TRXDir::Tx, loopbackFrequency + srate / 16.0) == OpStatus::Success)
            offset = GetPhaseOffset(srate / 16.0);
    }
    Restore(backup);
    return offset;
}

OpStatus LMS7002M_MIMOPhaseAlignment::RstRxIQGen()
{
    const uint16_t reg20 = Read(0x0020);
    const uint16_t reg10C = Read(0x010C);
    Write(0x0020, 0xFFFD);
    const uint16_t reg11C = Read(0x011C);

    const std::array<std::pair<uint16_t, uint16_t>, 9> sequence{ {
        { 0x0020, 0xFFFD }, // SXR
        { 0x011C, reg11C | 0x10 }, // PD_FDIV: cut the LO from the quadrature generators
        { 0x0020, 0xFFFF }, // MAC 3 - both channels
        { 0x0124, 0x001F }, // direct control of power downs
        { 0x010C, reg10C | 0x8 }, // PD_QGEN_RFE
        { 0x010C, reg10C }, // restore value
        { 0x0020, 0xFFFD }, // SXR
        { 0x011C, reg11C }, // restore value
        { 0x0020, reg20 }, // restore value
    } };
    for (const auto& [address, value] : sequence)
    {
        OpStatus status = Write(address, value);
        if (status != OpStatus::Success)
            return status;
    }
    return OpStatus::Success;
}

} // namespace lime

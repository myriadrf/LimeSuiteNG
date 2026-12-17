#include "fftviewer_frFFTviewer.h"
#include <wx/timer.h>
#include <wx/msgdlg.h>
#include <wx/filedlg.h>
#include <vector>
#include "OpenGLGraph.h"
#include "limesuiteng/SDRDevice.h"
#include "limesuiteng/SDRDescriptor.h"
#include "limesuiteng/StreamConfig.h"
#include <algorithm>
#include <array>

using namespace std;
using namespace lime;
using namespace std::literals::string_literals;

void fftviewer_frFFTviewer::Update()
{
}

bool fftviewer_frFFTviewer::Initialize(SDRDevice* pDataPort)
{
    StopStreaming();
    device = pDataPort;

    if (!device)
    {
        btnStartStop->Disable();
        return true;
    }
    btnStartStop->Enable();

    cmbRFSOC->Clear();
    const SDRDescriptor& desc = device->GetDescriptor();

    if (desc.rfSOC.size() == 0)
        return false;

    for (size_t i = 0; i < desc.rfSOC.size(); ++i)
    {
        cmbRFSOC->Append(desc.rfSOC[i].name);
    }

    uint8_t channelCount = desc.rfSOC.at(0).channelCount;
    if (channelCount <= 1)
    {
        cmbMode->Clear();
        cmbMode->Append("SISO Ch.A");
        cmbMode->SetSelection(0);

        cmbChannelVisibility->Clear();
        cmbChannelVisibility->Append("A");
        cmbChannelVisibility->SetSelection(0);
    }
    else
    {
        std::vector<wxString> modeChoices;
        for (int i = 0; i < 16; ++i)
            modeChoices.push_back(wxString::Format("%04X", i));

        cmbMode->Set(modeChoices.size(), modeChoices.data());
        cmbMode->SetSelection(1);
        cmbMode->GetContainingSizer()->Layout(); // update the width of the box

        cmbChannelVisibility->Set(modeChoices.size(), modeChoices.data());
        cmbChannelVisibility->SetSelection(0xF);
        cmbChannelVisibility->GetContainingSizer()->Layout(); // update the width of the box
    }

    cmbRFSOC->SetSelection(0);
    SetNyquistFrequency();

    sbStreamConfig->Layout();

    wxCommandEvent evt;
    //show only A channel at startup
    evt.SetInt(0x1);
    OnChannelVisibilityChange(evt);
    return true;
}

fftviewer_frFFTviewer::fftviewer_frFFTviewer(wxWindow* parent, wxWindowID id)
    : frFFTviewer(parent, id)
    , device(nullptr)
    , mGUIupdater(new wxTimer(this, wxID_ANY))
    , sampleRate(0)
{
    spinAvgCount->SetValue(50);
#ifndef __unix__
    SetIcon(wxIcon(_("aaaaAPPicon")));
#endif
    SetSize(1000, 700);
    mFFTpanel->settings.useVBO = true;

    for (int i = 0; i < cMaxChCount; ++i)
    {
        mTimeDomainPanel->AddSerie(new cDataSerie());
        mTimeDomainPanel->AddSerie(new cDataSerie());
        mConstellationPanel->AddSerie(new cDataSerie());
        mFFTpanel->AddSerie(new cDataSerie());
    }

    mFFTpanel->series[0]->color = 0xFF0000FF;
    mFFTpanel->series[1]->color = 0x0000FFFF;
    mFFTpanel->series[2]->color = 0x000000FF;
    mFFTpanel->series[3]->color = 0x00FFFFFF;
    mFFTpanel->SetDrawingMode(GLG_LINE);
    mFFTpanel->settings.gridXlines = 15;
    mFFTpanel->SetInitialDisplayArea(-16000000, 16000000, -115, 0);

    mFFTpanel->settings.title = "FFT"s;
    mFFTpanel->settings.titleXaxis = "Frequency(MHz)"s;
    mFFTpanel->settings.titleYaxis = "Amplitude(dBFS)"s;
    mFFTpanel->settings.xUnits = ""s;
    mFFTpanel->settings.gridXprec = 3;
    //mFFTpanel->settings.yUnits = "dB"s;
    mFFTpanel->settings.markersEnabled = true;

    mFFTpanel->settings.marginLeft = 40;
    mFFTpanel->settings.staticGrid = true;

    mTimeDomainPanel->settings.useVBO = true;

    mTimeDomainPanel->SetInitialDisplayArea(0, 1024, -1, 1);
    mTimeDomainPanel->settings.title = "IQ samples"s;
    mTimeDomainPanel->series[0]->color = 0x000000FF;
    mTimeDomainPanel->series[1]->color = 0x0000FFFF;
    mTimeDomainPanel->series[2]->color = 0x00FF00FF;
    mTimeDomainPanel->series[3]->color = 0x00FFFFFF;
    mTimeDomainPanel->series[4]->color = 0xFF0000FF;
    mTimeDomainPanel->series[5]->color = 0xFF00FFFF;
    mTimeDomainPanel->series[6]->color = 0xFF0FF0FF;
    mTimeDomainPanel->series[7]->color = 0xF0F0F0FF;
    mTimeDomainPanel->settings.marginLeft = 48;
    mConstellationPanel->settings.useVBO = true;
    mConstellationPanel->series[0]->color = 0xFF0000FF;
    mConstellationPanel->series[1]->color = 0x0000FFFF;
    mConstellationPanel->series[2]->color = 0x00FF00FF;
    mConstellationPanel->series[3]->color = 0x00FFFFFF;
    mConstellationPanel->SetInitialDisplayArea(-1, 1, -1, 1);
    mConstellationPanel->SetDrawingMode(GLG_POINTS);
    mConstellationPanel->settings.title = "I versus Q"s;
    mConstellationPanel->settings.titleXaxis = "I"s;
    mConstellationPanel->settings.titleYaxis = "Q"s;
    mConstellationPanel->settings.gridXlines = 8;
    mConstellationPanel->settings.gridYlines = 8;
    mConstellationPanel->settings.marginLeft = 48;

    Connect(wxEVT_TIMER, wxTimerEventHandler(fftviewer_frFFTviewer::OnTimer), nullptr, this);

    wxCommandEvent evt;
    //show only A channel at startup
    evt.SetInt(1);
    OnChannelVisibilityChange(evt);
}

fftviewer_frFFTviewer::~fftviewer_frFFTviewer()
{
    Disconnect(wxEVT_TIMER, wxTimerEventHandler(fftviewer_frFFTviewer::OnTimer), nullptr, this);

    StopStreaming();

    if (mGUIupdater != nullptr)
    {
        delete mGUIupdater;
    }
}

bool fftviewer_frFFTviewer::Show(bool show)
{
    if (!show && streaming)
    {
        StopStreaming();
    }

    return frFFTviewer::Show(show);
}

void fftviewer_frFFTviewer::OnbtnStartStop(wxCommandEvent& event)
{
    if (!streaming)
    {
        SetNyquistFrequency();
        StartStreaming();
    }
    else
        StopStreaming();
}

void fftviewer_frFFTviewer::StartStreaming()
{
    if (!device)
    {
        wxMessageBox(_("FFTviewer: Connection not initialized"), _("ERROR"));
        return;
    }
    if (streaming)
        return;

    // Multi channel devices list every channel mask, so the selection index is the mask.
    // Single channel devices list only "SISO Ch.A", at index 0.
    const uint8_t channelsMask = cmbMode->GetCount() > 1 ? cmbMode->GetSelection() : 0x1;
    if (channelsMask == 0)
    {
        wxMessageBox(_("FFTviewer: no channels selected"), _("ERROR"));
        return;
    }
    const int chipIndex = cmbRFSOC->GetSelection();
    if (chipIndex < 0)
        return;

    TRXProcessor::Config config;
    config.chipIndex = chipIndex;
    config.channels.clear();
    for (uint8_t i = 0; i < 8; ++i)
        if (channelsMask & (1 << i))
            config.channels.push_back(i);
    config.linkFormat = cmbFmt->GetSelection() == 1 ? DataFormat::I16 : DataFormat::I12;
    double nyquistMHz = 0;
    txtNyquistFreqMHz->GetValue().ToDouble(&nyquistMHz);
    config.sampleRate = nyquistMHz > 0 ? 2e6 * nyquistMHz : 0;
    config.fftSize = spinFFTsize->GetValue();
    if (chkEnTx->GetValue())
    {
        // retransmit the received samples
        config.txSource = TRXProcessor::TxSource::Repeater;
        config.repeaterDelay = chkEnSync->GetValue() ? 1020 * 128 : -1;
    }

    if (chkCaptureToFile->GetValue())
    {
        wxFileDialog dlg(
            this, _("Save samples file"), "", "", "SigMF recording (*.sigmf-data)|*.sigmf-data", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
        if (dlg.ShowModal() == wxID_OK)
        {
            config.recordFilename = dlg.GetPath().ToStdString();
            config.recordSamples = spinCaptureCount->GetValue();
        }
    }

    processor.SetWindowFunction(static_cast<FFT::WindowFunctionType>(cmbWindowFunc->GetSelection()));
    processor.SetAverageCount(spinAvgCount->GetValue());
    ApplyProcessingSettings();
    if (processor.Start(device, config) != OpStatus::Success)
    {
        wxMessageBox(wxString::Format(_("FFTviewer: failed to start streaming: %s"), processor.GetStatus().error), _("ERROR"));
        return;
    }
    sampleRate = processor.GetConfig().sampleRate;
    spectrum = TRXProcessor::Spectrum{};

    const uint32_t fftSize = config.fftSize;
    const std::vector<double> axis = TRXProcessor::FrequencyAxis(fftSize, sampleRate);
    fftFreqAxis.assign(axis.begin(), axis.end());
    timeXAxis.resize(fftSize);
    for (uint32_t i = 0; i < fftSize; ++i)
        timeXAxis[i] = i;

    for (int i = 0; i < cMaxChCount; ++i)
    {
        mTimeDomainPanel->series[2 * i]->AssignValues(nullptr, nullptr, 0);
        mTimeDomainPanel->series[2 * i + 1]->AssignValues(nullptr, nullptr, 0);
        mConstellationPanel->series[i]->AssignValues(nullptr, nullptr, 0);
        mFFTpanel->series[i]->AssignValues(nullptr, nullptr, 0);
    }

    streaming = true;
    txtNyquistFreqMHz->Disable();
    spinFFTsize->Disable();
    sbStreamConfig->GetStaticBox()->Disable();
    chkCaptureToFile->Disable();
    spinCaptureCount->Disable();
    btnStartStop->SetLabel(_("STOP"));
    lastStatsUpdate = std::chrono::steady_clock::now();
    mGUIupdater->StartOnce(cPlotInterval);
}

void fftviewer_frFFTviewer::StopStreaming()
{
    mGUIupdater->Stop();
    processor.Stop();
    streaming = false;
    sbStreamConfig->GetStaticBox()->Enable();
    txtNyquistFreqMHz->Enable();
    spinFFTsize->Enable();
    chkCaptureToFile->Enable();
    spinCaptureCount->Enable();
    cmbChannelVisibility->Enable();
    btnStartStop->SetLabel(_("START"));
}

void fftviewer_frFFTviewer::ApplyProcessingSettings()
{
    processor.SetSwapIQ(chkSwapIQ->IsChecked());
    processor.SetRealOnly(chkRealFFT->IsChecked());
    processor.SetSpectrumEnabled(!chkFreezeFFT->IsChecked());
}

void fftviewer_frFFTviewer::OnTimer(wxTimerEvent& event)
{
    if (!streaming)
        return;

    const auto updateStart = std::chrono::steady_clock::now();
    ApplyProcessingSettings();
    if (processor.GetSpectrum(spectrum))
        UpdatePlots();

    const auto now = std::chrono::steady_clock::now();
    if (now - lastStatsUpdate >= std::chrono::milliseconds(500))
    {
        lastStatsUpdate = now;
        UpdateStats();
    }

    if (!processor.IsRunning())
    {
        // stopped on its own: a limit was reached or it failed
        StopStreaming();
        const std::string error = processor.GetStatus().error;
        if (!error.empty())
            wxMessageBox(wxString::Format(_("FFTviewer: %s"), error), _("ERROR"));
        return;
    }

    // Drawing can take longer than the interval (software OpenGL, a remote X display): a periodic timer would then
    // be due again as soon as it returns and starve the event loop, the rest of the GUI would stop responding.
    // Rearm it once the update is done, so the plots take at most a quarter of the GUI thread's time.
    const int updateMs = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - updateStart).count());
    mGUIupdater->StartOnce(std::max(cPlotInterval, 3 * updateMs));
}

void fftviewer_frFFTviewer::UpdateStats()
{
    const TRXProcessor::Status status = processor.GetStatus();

    const float rxFilled = status.rx.FIFO.totalCount ? 100.0 * status.rx.FIFO.ratio() : 0;
    gaugeRxBuffer->SetValue(static_cast<int>(rxFilled));
    lblRxDataRate->SetLabel(printDataRate(status.rx.dataRate_Bps));

    const float txFilled = status.tx.FIFO.totalCount ? 100.0 * status.tx.FIFO.ratio() : 0;
    gaugeTxBuffer->SetValue(static_cast<int>(txFilled));
    lblTxDataRate->SetLabel(printDataRate(status.tx.dataRate_Bps));
}

void fftviewer_frFFTviewer::UpdatePlots()
{
    const uint32_t fftSize = spectrum.fftSize;
    if (fftSize == 0 || fftFreqAxis.size() != fftSize)
        return;
    const std::size_t channelCount = spectrum.channels.size();

    if (chkEnPwr->GetValue())
    {
        // measure on the first visible channel
        std::size_t channel = 0;
        for (std::size_t i = 0; i < channelCount; ++i)
        {
            if (spectrum.channels[i] < cMaxChCount && mFFTpanel->series[spectrum.channels[i]]->visible)
            {
                channel = i;
                break;
            }
        }
        double cFreq[2] = { 0, 0 };
        txtCenterOffset1->GetValue().ToDouble(&cFreq[0]);
        txtCenterOffset2->GetValue().ToDouble(&cFreq[1]);
        double bw[2] = { 1, 1 };
        txtBW1->GetValue().ToDouble(&bw[0]);
        txtBW2->GetValue().ToDouble(&bw[1]);

        const float pwr1 = TRXProcessor::ChannelPower(spectrum, channel, cFreq[0] * 1e6, bw[0] * 1e6);
        const float pwr2 = TRXProcessor::ChannelPower(spectrum, channel, cFreq[1] * 1e6, bw[1] * 1e6);
        lblPower1->SetLabel(wxString::Format("%.3f", pwr1));
        lblPower2->SetLabel(wxString::Format("%.3f", pwr2));
        lbldBc->SetLabel(wxString::Format("%.3f", pwr2 - pwr1));
    }

    const bool updateTime = !chkFreezeTimeDomain->IsChecked();
    const bool updateConstellation = !chkFreezeConstellation->IsChecked();
    const bool updateFFT = !chkFreezeFFT->IsChecked();

    for (std::size_t i = 0; i < channelCount; ++i)
    {
        const uint8_t dest = spectrum.channels[i];
        if (dest >= cMaxChCount)
            continue;

        if (updateTime || updateConstellation)
        {
            const std::vector<complex32f_t>& samples = spectrum.samples[i];
            samplesI[dest].resize(samples.size());
            samplesQ[dest].resize(samples.size());
            for (std::size_t s = 0; s < samples.size(); ++s)
            {
                samplesI[dest][s] = samples[s].real();
                samplesQ[dest][s] = samples[s].imag();
            }
        }
        if (updateTime)
        {
            const unsigned count = std::min(samplesI[dest].size(), timeXAxis.size());
            mTimeDomainPanel->series[2 * dest]->AssignValues(timeXAxis.data(), samplesI[dest].data(), count);
            mTimeDomainPanel->series[2 * dest + 1]->AssignValues(timeXAxis.data(), samplesQ[dest].data(), count);
        }
        if (updateConstellation)
            mConstellationPanel->series[dest]->AssignValues(samplesI[dest].data(), samplesQ[dest].data(), samplesQ[dest].size());
        if (updateFFT)
        {
            fftBins[dest] = spectrum.bins[i];
            mFFTpanel->series[dest]->AssignValues(fftFreqAxis.data(), fftBins[dest].data(), fftSize);
        }
    }

    if (updateTime)
    {
        mTimeDomainPanel->Draw(); // draws and swaps now, a Refresh() would only draw it again
    }
    if (updateConstellation)
    {
        mConstellationPanel->Draw(); // draws and swaps now, a Refresh() would only draw it again
    }
    if (updateFFT)
    {
        mFFTpanel->Draw(); // draws and swaps now, a Refresh() would only draw it again
    }
}

wxString fftviewer_frFFTviewer::printDataRate(float dataRate)
{
    if (dataRate > 1000000)
        return wxString::Format(_("%.3f MB/s"), dataRate / 1000000.0);
    else if (dataRate > 1000)
        return wxString::Format(_("%.3f KB/s"), dataRate / 1000.0);
    else
        return wxString::Format(_("%.0f B/s"), dataRate);
}

void fftviewer_frFFTviewer::SetNyquistFrequency()
{
    double freqHz = 20e6;
    int index = cmbRFSOC->GetSelection();
    if (index < 0)
        return;
    if (device)
        freqHz = device->GetSampleRate(index, TRXDir::Rx, 0);
    if (freqHz <= 0)
        return;
    sampleRate = freqHz;
    txtNyquistFreqMHz->SetValue(wxString::Format(_("%2.5f"), freqHz / 2e6));
    mFFTpanel->SetInitialDisplayArea(-freqHz / 2, freqHz / 2, -115, 0);
}

void fftviewer_frFFTviewer::OnStreamChange(wxCommandEvent& event)
{
    // SetNyquistFrequency();

    // int tmp = cmbChannelVisibility->GetSelection();
    // cmbChannelVisibility->Clear();
    // cmbChannelVisibility->Append(_T("A"));
    // cmbChannelVisibility->Append(_T("B"));
    // if (cmbMode->GetSelection() == 2)
    //     cmbChannelVisibility->Append(_T("A&B"));
    // else if (tmp > 1)
    //     tmp = 0;
    // cmbChannelVisibility->SetSelection(tmp);
}

void fftviewer_frFFTviewer::OnFmtChange(wxCommandEvent& event)
{
    int val = event.GetInt();
    int max = 1.0; //val == 1 ? 32800 : 2050;
    if (val != cmbFmt->GetSelection())
        cmbFmt->SetSelection(val);
    mTimeDomainPanel->SetInitialDisplayArea(0, 1024, -max, max);
    mConstellationPanel->SetInitialDisplayArea(-max, max, -max, max);
}

void fftviewer_frFFTviewer::OnEnPwr(wxCommandEvent& event)
{
    bool en = event.GetInt();
    txtCenterOffset1->Enable(en);
    txtCenterOffset2->Enable(en);
    txtBW1->Enable(en);
    txtBW2->Enable(en);
}

void fftviewer_frFFTviewer::OnChannelVisibilityChange(wxCommandEvent& event)
{
    bool visibilities[cMaxChCount];

    // Multi channel devices list every channel mask, so the selection index is the mask.
    // Single channel devices list only "A", at index 0.
    const int visibilityMask = cmbChannelVisibility->GetCount() > 1 ? cmbChannelVisibility->GetSelection() : 0x1;
    for (int i = 0; i < cMaxChCount; ++i)
        visibilities[i] = visibilityMask & (1 << i);

    for (int i = 0; i < cMaxChCount; ++i)
    {
        mTimeDomainPanel->series[2 * i]->visible = visibilities[i];
        mTimeDomainPanel->series[2 * i + 1]->visible = visibilities[i];
        mConstellationPanel->series[i]->visible = visibilities[i];
        mFFTpanel->series[i]->visible = visibilities[i];
    }
}

void fftviewer_frFFTviewer::OnAvgChange(wxSpinEvent& event)
{
    processor.SetAverageCount(spinAvgCount->GetValue());
}

void fftviewer_frFFTviewer::OnAvgChangeEnter(wxCommandEvent& event)
{
    processor.SetAverageCount(spinAvgCount->GetValue());
}

void fftviewer_frFFTviewer::OnWindowFunctionChange(wxCommandEvent& event)
{
    processor.SetWindowFunction(static_cast<lime::FFT::WindowFunctionType>(cmbWindowFunc->GetSelection()));
}

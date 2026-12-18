#include "lms7002_pnlCalibrations_view.h"

#include <cmath>

#include <wx/busyinfo.h>
#include <wx/checkbox.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/wupdlock.h>

#include "events.h"
#include "numericSlider.h"
#include "limesuiteng/LMS7002M.h"
#include "limesuiteng/Logger.h"

using namespace lime;

namespace {
constexpr int margin = 5;
constexpr uint8_t phaseCorrectorBits = 12;
constexpr uint8_t txDCCorrectorBits = 8;

wxString PhaseAngle(int phaseCorrector)
{
    return wxString::Format("%.3f", std::atan(phaseCorrector / 2048.0) * 180 / M_PI);
}
} // namespace

lms7002_pnlCalibrations_view::lms7002_pnlCalibrations_view(
    wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 3, margin, margin);
    mainSizer->AddGrowableCol(0);
    mainSizer->AddGrowableCol(1);

    // Adds the gain and phase correctors of one direction, returns the phase angle text
    const auto addIQCorrectors =
        [this](wxStaticBoxSizer* sizer, LMS7002MCSR gainI, LMS7002MCSR gainQ, LMS7002MCSR phase) -> wxStaticText* {
        wxWindow* box = sizer->GetStaticBox();
        wxStaticBoxSizer* gainSizer = new wxStaticBoxSizer(wxVERTICAL, box, "Gain Corrector");
        wxFlexGridSizer* gainGrid = new wxFlexGridSizer(0, 2, 0, margin);
        gainGrid->AddGrowableCol(1);
        AddSlider(gainSizer->GetStaticBox(), gainGrid, gainI, "I:");
        AddSlider(gainSizer->GetStaticBox(), gainGrid, gainQ, "Q:");
        gainSizer->Add(gainGrid, 0, wxEXPAND, 0);
        sizer->Add(gainSizer, 0, wxEXPAND | wxALL, margin);

        wxStaticBoxSizer* phaseSizer = new wxStaticBoxSizer(wxVERTICAL, box, "Phase Corr");
        wxBoxSizer* phaseSliderSizer = new wxBoxSizer(wxVERTICAL);
        const int phaseLimit = 1 << (phaseCorrectorBits - 1);
        AddSlider(phaseSizer->GetStaticBox(),
            phaseSliderSizer,
            phase,
            wxEmptyString,
            -phaseLimit,
            phaseLimit - 1,
            TwosComplement(phaseCorrectorBits));
        phaseSizer->Add(phaseSliderSizer, 0, wxEXPAND | wxALL, margin);
        wxBoxSizer* angleSizer = new wxBoxSizer(wxHORIZONTAL);
        AddLabel(phaseSizer->GetStaticBox(), angleSizer, "Alpha (Deg):");
        wxStaticText* angle = AddLabel(phaseSizer->GetStaticBox(), angleSizer, "0");
        phaseSizer->Add(angleSizer, 0, wxALL, margin);
        sizer->Add(phaseSizer, 0, wxEXPAND | wxALL, margin);
        return angle;
    };

    wxStaticBoxSizer* rxSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Receiver");
    wxWindow* rxBox = rxSizer->GetStaticBox();
    txtRxPhaseAlpha = addIQCorrectors(rxSizer, LMS7002MCSR::GCORRI_RXTSP, LMS7002MCSR::GCORRQ_RXTSP, LMS7002MCSR::IQCORR_RXTSP);
    wxStaticBoxSizer* rxDCSizer = new wxStaticBoxSizer(wxVERTICAL, rxBox, "DC");
    wxWindow* rxDCBox = rxDCSizer->GetStaticBox();
    wxFlexGridSizer* rxDCGrid = new wxFlexGridSizer(0, 2, 0, margin);
    rxDCGrid->AddGrowableCol(1);
    AddSlider(rxDCBox, rxDCGrid, LMS7002MCSR::DCOFFI_RFE, "Offset I:", -63, 63, SignMagnitude(6));
    AddSlider(rxDCBox, rxDCGrid, LMS7002MCSR::DCOFFQ_RFE, "Offset Q:", -63, 63, SignMagnitude(6));
    rxDCSizer->Add(rxDCGrid, 0, wxEXPAND, 0);
    AddCheckBox(rxDCBox, rxDCSizer, LMS7002MCSR::EN_DCOFF_RXFE_RFE, "Enable DC offset");
    mMaskRevision1Controls.push_back(AddCheckBox(rxDCBox, rxDCSizer, LMS7002MCSR::DCMODE, "Automatic DC calibration mode"));
    rxSizer->Add(rxDCSizer, 0, wxEXPAND | wxALL, margin);
    AddButton(rxBox, rxSizer, "Calibrate RX", &lms7002_pnlCalibrations_view::OnCalibrateRx);
    mainSizer->Add(rxSizer, 1, wxLEFT | wxEXPAND, margin);

    wxStaticBoxSizer* txSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Transmitter");
    wxWindow* txBox = txSizer->GetStaticBox();
    txtTxPhaseAlpha = addIQCorrectors(txSizer, LMS7002MCSR::GCORRI_TXTSP, LMS7002MCSR::GCORRQ_TXTSP, LMS7002MCSR::IQCORR_TXTSP);
    wxStaticBoxSizer* txDCSizer = new wxStaticBoxSizer(wxVERTICAL, txBox, "DC Corrector");
    wxFlexGridSizer* txDCGrid = new wxFlexGridSizer(0, 2, 0, margin);
    txDCGrid->AddGrowableCol(1);
    const int dcLimit = 1 << (txDCCorrectorBits - 1);
    AddSlider(txDCSizer->GetStaticBox(),
        txDCGrid,
        LMS7002MCSR::DCCORRI_TXTSP,
        "I:",
        -dcLimit,
        dcLimit - 1,
        TwosComplement(txDCCorrectorBits));
    AddSlider(txDCSizer->GetStaticBox(),
        txDCGrid,
        LMS7002MCSR::DCCORRQ_TXTSP,
        "Q:",
        -dcLimit,
        dcLimit - 1,
        TwosComplement(txDCCorrectorBits));
    txDCSizer->Add(txDCGrid, 0, wxEXPAND, 0);
    txSizer->Add(txDCSizer, 0, wxEXPAND | wxALL, margin);
    AddButton(txBox, txSizer, "Calibrate TX", &lms7002_pnlCalibrations_view::OnCalibrateTx);
    mainSizer->Add(txSizer, 1, wxEXPAND, margin);

    wxStaticBoxSizer* fullSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Full calibration");
    wxWindow* fullBox = fullSizer->GetStaticBox();
    AddButton(fullBox, fullSizer, "Calibrate All", &lms7002_pnlCalibrations_view::OnCalibrateAll);
    wxFlexGridSizer* settingsGrid = new wxFlexGridSizer(0, 2, 0, 0);
    AddLabel(fullBox, settingsGrid, "CGEN Ref. Clk (MHz):");
    lblCGENrefClk = AddLabel(fullBox, settingsGrid, "???");
    AddLabel(fullBox, settingsGrid, "Calibration bandwidth (MHz):");
    txtCalibrationBW = new wxTextCtrl(fullBox, wxID_ANY, "5");
    txtCalibrationBW->SetMinSize(wxSize(50, -1));
    settingsGrid->Add(txtCalibrationBW, 0, wxEXPAND, margin);
    fullSizer->Add(settingsGrid, 0, wxRIGHT, margin);
    mainSizer->Add(fullSizer, 1, wxRIGHT, margin);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlCalibrations_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    ILMS7002MTab::UpdateGUI();
    UpdatePhaseAngles();
    lblCGENrefClk->SetLabel(wxString::Format("%.3f", chip->GetReferenceClk_SX(TRXDir::Rx) / 1e6));
}

void lms7002_pnlCalibrations_view::OnParameterWritten(LMS7002MCSR param)
{
    if (param == LMS7002MCSR::IQCORR_RXTSP || param == LMS7002MCSR::IQCORR_TXTSP)
        UpdatePhaseAngles();
}

void lms7002_pnlCalibrations_view::UpdatePhaseAngles()
{
    const ValueMapping phaseCorrector = TwosComplement(phaseCorrectorBits);
    txtRxPhaseAlpha->SetLabel(PhaseAngle(phaseCorrector.toControl(ReadParam(LMS7002MCSR::IQCORR_RXTSP))));
    txtTxPhaseAlpha->SetLabel(PhaseAngle(phaseCorrector.toControl(ReadParam(LMS7002MCSR::IQCORR_TXTSP))));
}

void lms7002_pnlCalibrations_view::OnCalibrateRx(wxCommandEvent& event)
{
    Calibrate(true, false);
}

void lms7002_pnlCalibrations_view::OnCalibrateTx(wxCommandEvent& event)
{
    Calibrate(false, true);
}

void lms7002_pnlCalibrations_view::OnCalibrateAll(wxCommandEvent& event)
{
    Calibrate(true, true);
}

void lms7002_pnlCalibrations_view::Calibrate(bool rx, bool tx)
{
    double bandwidthMHz = 0;
    txtCalibrationBW->GetValue().ToDouble(&bandwidthMHz);

    // Tx first, the Rx calibration of a full calibration uses the calibrated Tx
    for (const bool calibrateRx : { false, true })
    {
        if (calibrateRx ? !rx : !tx)
            continue;
        const wxString name = calibrateRx ? "Rx" : "Tx";
        OpStatus status;
        {
#ifdef NDEBUG
            wxBusyInfo wait(calibrateRx ? _("Please wait, calibrating receiver...") : _("Please wait, calibrating transmitter..."));
#endif
            status = calibrateRx ? chip->CalibrateRx(bandwidthMHz * 1e6) : chip->CalibrateTx(bandwidthMHz * 1e6);
        }
        if (status != OpStatus::Success)
        {
            wxMessageBox(wxString::Format(_("%s calibration failed: %s"), name, lime::GetLastErrorMessageCString()));
            UpdateGUI();
            return;
        }
        wxCommandEvent logMessage(LOG_MESSAGE);
        logMessage.SetInt(static_cast<int>(lime::LogLevel::Info));
        logMessage.SetString(name + _(" Calibrated"));
        wxPostEvent(this, logMessage);
    }
    wxMessageBox(_("Calibration Finished"), _("Info"), wxOK, this);
    UpdateGUI();
}

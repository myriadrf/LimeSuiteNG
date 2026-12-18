#include "dlgTempCalibrate.h"

#include <wx/button.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>

#include "chips/LMS8001/LMS8001.h"

lms8_dlgTempCalibrate::lms8_dlgTempCalibrate(wxWindow* parent, lime::LMS8001* chip)
    : wxDialog(parent, wxID_ANY, "Temp. Calibrate")
    , chip(chip)
{
    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);

    wxFlexGridSizer* valuesSizer = new wxFlexGridSizer(0, 2, 0, 0);
    valuesSizer->AddGrowableCol(1);
    auto addLabel = [&](const wxString& text) { valuesSizer->Add(new wxStaticText(this, wxID_ANY, text), 0, wxALL, 4); };

    addLabel("Value:");
    txtCode = new wxTextCtrl(this, wxID_ANY, "113");
    valuesSizer->Add(txtCode, 0, wxALL, 0);
    addLabel(wxT("Temperature  [°C]:"));
    txtTemperature = new wxTextCtrl(this, wxID_ANY, "25.5");
    valuesSizer->Add(txtTemperature, 0, wxALL, 0);
    addLabel("Coeff. T0:");
    txtOffset = new wxStaticText(this, wxID_ANY, "?");
    valuesSizer->Add(txtOffset, 0, wxALL, 4);
    mainSizer->Add(valuesSizer, 1, wxEXPAND);

    wxBoxSizer* buttonSizer = new wxBoxSizer(wxHORIZONTAL);
    wxButton* btnCalibrate = new wxButton(this, wxID_ANY, "Calibrate");
    btnCalibrate->Bind(wxEVT_BUTTON, &lms8_dlgTempCalibrate::OnCalibrate, this);
    buttonSizer->Add(btnCalibrate, 0, wxALL, 5);
    wxButton* btnReset = new wxButton(this, wxID_ANY, "Reset");
    btnReset->Bind(wxEVT_BUTTON, &lms8_dlgTempCalibrate::OnReset, this);
    buttonSizer->Add(btnReset, 0, wxALL, 5);
    mainSizer->Add(buttonSizer, 0, wxALIGN_CENTER_HORIZONTAL);

    SetSizerAndFit(mainSizer);
    Centre(wxBOTH);
    UpdateOffset();
}

void lms8_dlgTempCalibrate::UpdateOffset()
{
    txtOffset->SetLabel(wxString::Format("%.2f", chip->GetTemperatureSensorOffset()));
}

void lms8_dlgTempCalibrate::OnCalibrate(wxCommandEvent& event)
{
    double code;
    double temperature;
    if (!txtCode->GetValue().ToDouble(&code) || !txtTemperature->GetValue().ToDouble(&temperature))
    {
        wxMessageBox("Value and temperature should be numbers", "Error");
        return;
    }
    chip->CalibrateTemperatureSensor(code, temperature);
    UpdateOffset();
}

void lms8_dlgTempCalibrate::OnReset(wxCommandEvent& event)
{
    chip->ResetTemperatureSensorCalibration();
    UpdateOffset();
}

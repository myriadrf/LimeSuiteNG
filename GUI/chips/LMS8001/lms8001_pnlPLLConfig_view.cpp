#include "lms8001_pnlPLLConfig_view.h"

#include <wx/checkbox.h>
#include <wx/combobox.h>
#include <wx/msgdlg.h>
#include <wx/notebook.h>
#include <wx/sizer.h>
#include <wx/spinctrl.h>
#include <wx/statbox.h>

#include "chips/LMS8001/LMS8001.h"
#include "limesuiteng/ToString.h"

using namespace lime;

lms8001_pnlPLLConfig_view::lms8001_pnlPLLConfig_view(
    wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS8001Tab(parent, id, pos, size, style)
{
    wxBoxSizer* mainSizer = new wxBoxSizer(wxHORIZONTAL);

    // Column 1: VCO regulator, clock buffer, manual calibration, status
    wxBoxSizer* column1 = new wxBoxSizer(wxVERTICAL);

    wxStaticBoxSizer* vcoLdoSizer = new wxStaticBoxSizer(wxVERTICAL, this, "VCO LDO");
    wxWindow* vcoLdoBox = vcoLdoSizer->GetStaticBox();
    AddCheckBox(vcoLdoBox, vcoLdoSizer, EN_VCOBIAS, "EN_VCOBIAS");
    AddCheckBox(vcoLdoBox, vcoLdoSizer, BYP_VCOREG, "BYP_VCOREG");
    AddCheckBox(vcoLdoBox, vcoLdoSizer, CURLIM_VCOREG, "CURLIM_VCOREG");
    AddCheckBox(vcoLdoBox, vcoLdoSizer, SPDUP_VCOREG, "SPDUP_VCOREG");
    wxArrayString vcoLdoVoltages;
    for (int i = 0; i < 256; ++i)
        vcoLdoVoltages.push_back(wxString::Format("%.3f V", 1.8 * (257 - i) / (265 - i)));
    AddComboBox(vcoLdoBox, vcoLdoSizer, VDIV_VCOREG, vcoLdoVoltages, "VCO LDO Voltage");
    column1->Add(vcoLdoSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* clockBufferSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Clock Buffer");
    wxWindow* clockBufferBox = clockBufferSizer->GetStaticBox();
    AddCheckBox(clockBufferBox, clockBufferSizer, PLL_XBUF_SLFBEN, "PLL_XBUF_SLFBEN");
    AddCheckBox(clockBufferBox, clockBufferSizer, PLL_XBUF_BYPEN, "PLL_XBUF_BYPEN");
    AddCheckBox(clockBufferBox, clockBufferSizer, PLL_XBUF_EN, "PLL_XBUF_EN");
    column1->Add(clockBufferSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* manualCalSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Manual Calibration");
    wxWindow* manualCalBox = manualCalSizer->GetStaticBox();
    AddSpinCtrl(manualCalBox, manualCalSizer, VCO_FREQ_MAN, "Cap. bank value");
    AddSpinCtrl(manualCalBox, manualCalSizer, VCO_SEL_MAN, "VCO Core");
    wxFlexGridSizer* comparatorGrid = new wxFlexGridSizer(2, 3, 0, 8);
    for (const char* label : { "LOW", "EQ", "HIGH" })
        AddLabel(manualCalBox, comparatorGrid, label, wxALIGN_CENTER_HORIZONTAL, 0);
    for (const LMS8Parameter* param : { &FREQ_LOW, &FREQ_EQUAL, &FREQ_HIGH })
        AddCheckBox(manualCalBox, comparatorGrid, *param, wxEmptyString)->Disable();
    manualCalSizer->Add(comparatorGrid, 0, wxALL, 2);
    AddCheckBox(manualCalBox, manualCalSizer, CTUNE_STEP_DONE, "CTUNE_STEP_DONE")->Disable();
    AddCheckBox(manualCalBox, manualCalSizer, CTUNE_START, "CTUNE_START");
    AddCheckBox(manualCalBox, manualCalSizer, CTUNE_EN, "CTUNE_EN");
    column1->Add(manualCalSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* statusSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Status");
    wxWindow* statusBox = statusSizer->GetStaticBox();
    AddLabel(statusBox, statusSizer, "VCO voltage");
    wxBoxSizer* vtuneSizer = new wxBoxSizer(wxHORIZONTAL);
    AddCheckBox(statusBox, vtuneSizer, VTUNE_HIGH, "High")->Disable();
    AddCheckBox(statusBox, vtuneSizer, VTUNE_LOW, "Low")->Disable();
    statusSizer->Add(vtuneSizer);
    AddCheckBox(statusBox, statusSizer, PLL_LOCK, "PLL Lock")->Disable();
    column1->Add(statusSizer, 0, wxEXPAND | wxALL, 2);
    mainSizer->Add(column1, 0, wxEXPAND);

    // Column 2: automatic VCO calibration
    wxStaticBoxSizer* autoCalSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Auto Calibration");
    wxWindow* autoCalBox = autoCalSizer->GetStaticBox();
    AddCheckBox(autoCalBox, autoCalSizer, FCAL_START, "FCAL_START");
    AddCheckBox(autoCalBox, autoCalSizer, VCO_SEL_FINAL_VAL, "VCO_SEL_FINAL_VAL")->Disable();
    AddSpinCtrl(autoCalBox, autoCalSizer, VCO_SEL_FINAL, "VCO Core")->Disable();
    AddCheckBox(autoCalBox, autoCalSizer, FREQ_FINAL_VAL, "FREQ_FINAL_VAL")->Disable();
    AddSpinCtrl(autoCalBox, autoCalSizer, FREQ_FINAL, "Cap. bank value")->Disable();
    AddCheckBox(autoCalBox, autoCalSizer, VCO_SEL_FORCE, "VCO_SEL_FORCE");
    AddSpinCtrl(autoCalBox, autoCalSizer, VCO_SEL_INIT, "VCO Core Initial");
    AddSpinCtrl(autoCalBox, autoCalSizer, FREQ_INIT_POS, "Cap. bank search start bit");
    AddSpinCtrl(autoCalBox, autoCalSizer, FREQ_INIT, "Cap. bank initial value");
    AddSpinCtrl(autoCalBox, autoCalSizer, FREQ_SETTLING_N, "VCO settling time");
    AddSpinCtrl(autoCalBox, autoCalSizer, VTUNE_WAIT_N, "VCO initial settling time");
    AddSpinCtrl(autoCalBox, autoCalSizer, VCO_SEL_FREQ_MAX, "Max. cap. bank in VCO sel.");
    AddSpinCtrl(autoCalBox, autoCalSizer, VCO_SEL_FREQ_MIN, "Min. cap. bank in VCO sel.");
    mainSizer->Add(autoCalSizer, 0, wxEXPAND | wxALL, 2);

    // Column 3: PLL profile selection and configuration
    wxBoxSizer* column3 = new wxBoxSizer(wxVERTICAL);

    wxStaticBoxSizer* profileSelectSizer = new wxStaticBoxSizer(wxVERTICAL, this, "PLL Profile Select");
    wxWindow* profileSelectBox = profileSelectSizer->GetStaticBox();
    wxStaticBoxSizer* simpleSelectSizer = new wxStaticBoxSizer(wxHORIZONTAL, profileSelectBox, "Simple");
    chkSimpleProfileSelection = new wxCheckBox(simpleSelectSizer->GetStaticBox(), wxID_ANY, "Select Profile");
    chkSimpleProfileSelection->Bind(wxEVT_CHECKBOX, &lms8001_pnlPLLConfig_view::OnSimpleProfileSelection, this);
    simpleSelectSizer->Add(chkSimpleProfileSelection, 0, wxALL | wxALIGN_CENTER_VERTICAL, 3);
    cmbProfile = AddComboBox(simpleSelectSizer->GetStaticBox(),
        simpleSelectSizer,
        PLL_CFG_INT_SEL,
        MakeChoices({ "0", "1", "2", "3", "4", "5", "6", "7" }));
    cmbProfile->Disable();
    profileSelectSizer->Add(simpleSelectSizer, 0, wxEXPAND | wxALL, 2);
    mProfileMux = AddMuxControl(profileSelectBox, profileSelectSizer, "Multiplexer", "PLL_CFG", 3);
    column3->Add(profileSelectSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* configSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Configuration");
    wxWindow* configBox = configSizer->GetStaticBox();
    AddRadioBox(configBox, configSizer, PLL_RSTN, "PLL Reset", MakeChoices({ "On", "Off" }), 2);
    AddComboBox(
        configBox, configSizer, CTUNE_RES, MakeChoices({ "10 MHz", "5 MHz", "2.5 MHz", "1.25 MHz" }), "Automatic freq. cal. res.");
    AddCheckBox(configBox, configSizer, PLL_CALIBRATION_MODE, "PLL_CALIBRATION_MODE");
    AddCheckBox(configBox, configSizer, PLL_CALIBRATION_EN, "PLL_CALIBRATION_EN");
    AddCheckBox(configBox, configSizer, PLL_FLOCK_INTERNAL, "PLL_FLOCK_INTERNAL");
    AddCheckBox(configBox, configSizer, PLL_FLOCK_INTVAL, "PLL_FLOCK_INTVAL");
    column3->Add(configSizer, 0, wxEXPAND | wxALL, 2);
    mainSizer->Add(column3, 0, wxEXPAND);

    // Column 4: LO distribution and built-in self test
    wxBoxSizer* column4 = new wxBoxSizer(wxVERTICAL);

    wxStaticBoxSizer* loDistSizer = new wxStaticBoxSizer(wxVERTICAL, this, "LO Distribution Config.");
    wxWindow* loDistBox = loDistSizer->GetStaticBox();
    AddCheckBox(loDistBox, loDistSizer, SEL_BIAS_CORE, "SEL_BIAS_CORE");
    AddSpinCtrl(loDistBox, loDistSizer, PLL_LODIST_ICT_CORE, "Core bias current control");
    AddSpinCtrl(loDistBox, loDistSizer, PLL_LODIST_ICT_BUF, "Buffer bias current control");
    wxStaticBoxSizer* driveStrengthSizer = new wxStaticBoxSizer(wxVERTICAL, loDistBox, "Drive-strength");
    wxFlexGridSizer* driveStrengthGrid = new wxFlexGridSizer(0, 2, 0, 0);
    for (int output = 0; output < LMS8001::LO_OUTPUT_COUNT; ++output)
    {
        AddComboBox(driveStrengthSizer->GetStaticBox(),
            driveStrengthGrid,
            Param("PLL_ICT_OUT" + std::to_string(output)),
            MakeChoices({ "0", "1", "2", "3" }),
            wxString::Format("Channel %c", 'A' + output));
    }
    driveStrengthSizer->Add(driveStrengthGrid);
    loDistSizer->Add(driveStrengthSizer, 0, wxEXPAND | wxALL, 2);
    column4->Add(loDistSizer, 0, wxEXPAND | wxALL, 2);

    wxStaticBoxSizer* bistSizer = new wxStaticBoxSizer(wxVERTICAL, this, "BIST");
    wxWindow* bistBox = bistSizer->GetStaticBox();
    AddSpinCtrl(bistBox, bistSizer, BSIGL, "Signature")->Disable();
    AddCheckBox(bistBox, bistSizer, BSTATE, "BSTATE")->Disable();
    AddCheckBox(bistBox, bistSizer, EN_SDM_TSTO, "EN_SDM_TSTO");
    AddCheckBox(bistBox, bistSizer, BEN, "BEN");
    AddCheckBox(bistBox, bistSizer, BSTART, "BSTART");
    AddSpinCtrl(bistBox, bistSizer, BSIGH, "Output")->Disable();
    column4->Add(bistSizer, 0, wxEXPAND | wxALL, 2);
    mainSizer->Add(column4, 0, wxEXPAND);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms8001_pnlPLLConfig_view::OnSimpleProfileSelection(wxCommandEvent& event)
{
    const bool simple = chkSimpleProfileSelection->GetValue();
    cmbProfile->Enable(simple);
    mProfileMux.notebook->Enable(!simple);
    for (wxCheckBox* bit : mProfileMux.internalBits)
        bit->Enable(!simple);

    if (simple && chip)
    {
        OpStatus status = chip->ResetPLLProfileSelection();
        if (status != OpStatus::Success)
            wxMessageBox(wxString::Format("PLL profile selection: %s", wxString(ToString(status))), "Warning");
    }
    UpdateGUI();
}

#ifndef __lms8001_pnlPLLProfiles_view__
#define __lms8001_pnlPLLProfiles_view__

#include "ILMS8001Tab.h"

#include "chips/LMS8001/LMS8001.h"

class lms8001_pnlPLLProfiles_view : public ILMS8001Tab
{
  public:
    lms8001_pnlPLLProfiles_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);

    void UpdateGUI() override;

  protected:
    void OnParameterWritten(const lime::LMS8Parameter& param) override;
    void OnSwitchProfile(wxCommandEvent& event);
    void OnFeedForwardDebug(wxCommandEvent& event);
    void OnRefClockChange(wxCommandEvent& event);
    void OnTune(wxCommandEvent& event);
    void OnSmartTune(wxCommandEvent& event);

    /// @brief Updates the values calculated from the parameters: frequencies, current and phase lists
    void UpdateDerivedValues();

    wxSizer* CreateProfileStatus();
    wxSizer* CreateProfileConfiguration(wxWindow* parent);
    wxSizer* CreateTuning();

    wxRadioBox* rgrProfile;
    wxStaticText* txtPLLFrequency;

    // Lists of currents that depend on ICT_CP
    wxComboBox* cmbPulse;
    wxComboBox* cmbOffset;
    wxComboBox* cmbFastLockPulse;
    wxComboBox* cmbFastLockOffset;
    wxStaticText* txtFastLockTime;

    wxCheckBox* chkFeedForwardDebug;
    wxCheckBox* chkFeedForwardDivSel;
    wxComboBox* cmbFeedForwardCoreModulus;

    struct LOOutputControls {
        wxCheckBox* divideBy1;
        wxComboBox* phase;
        wxStaticText* frequency;
    };
    LOOutputControls mLOOutputs[lime::LMS8001::LO_OUTPUT_COUNT];

    wxTextCtrl* txtRefClock;
    wxTextCtrl* txtVCOFrequency;
    wxTextCtrl* txtLOFrequency;
    wxCheckBox* chkGenerateIQ;
    wxTextCtrl* txtLoopBW;
    wxTextCtrl* txtPhaseMargin;
    wxTextCtrl* txtBWEF;
};

#endif // __lms8001_pnlPLLProfiles_view__

#ifndef __lms7002_pnlSX_view__
#define __lms7002_pnlSX_view__

#include "ILMS7002MTab.h"
#include "limesuiteng/types.h"

class lms7002_pnlSX_view : public ILMS7002MTab
{
  public:
    lms7002_pnlSX_view(wxWindow* parent, wxWindowID id, lime::TRXDir direction);
    void UpdateGUI() override;

  protected:
    void OnParameterWritten(lime::LMS7002MCSR param) override;
    void OnReadComparators(wxCommandEvent& event);
    void OnChangeRefClk(wxCommandEvent& event);
    void OnCalculate(wxCommandEvent& event);
    void OnTune(wxCommandEvent& event);
    void OnFractionalChange(wxSpinEvent& event);
    /// @brief Shows the PLL output frequency and retunes the VCO or checks the comparators after a PLL parameter change
    void OnPLLChanged();
    void ReadComparators();

    const lime::TRXDir direction;
    wxTextCtrl* txtFrequency;
    wxCheckBox* chkEnableRefSpurCancellation;
    wxTextCtrl* txtRefSpurBW;
    wxSpinCtrl* spinFRAC_SDM;
    wxCheckBox* chkAutoRetune;
    wxStaticText* lblRealOutFrequency;
    wxStaticText* lblRefClk_MHz;
    wxStaticText* lblVCO_CMPHO;
    wxStaticText* lblVCO_CMPLO;
};

#endif // __lms7002_pnlSX_view__

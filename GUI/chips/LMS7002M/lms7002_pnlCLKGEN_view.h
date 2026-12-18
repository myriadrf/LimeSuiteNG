#ifndef __lms7002_pnlCLKGEN_view__
#define __lms7002_pnlCLKGEN_view__

#include "ILMS7002MTab.h"

class lms7002_pnlCLKGEN_view : public ILMS7002MTab
{
  public:
    lms7002_pnlCLKGEN_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnParameterWritten(lime::LMS7002MCSR param) override;
    void OnCalculate(wxCommandEvent& event);
    void OnTune(wxCommandEvent& event);
    void OnReadComparators(wxCommandEvent& event);
    void OnReadCoarseComparator(wxCommandEvent& event);
    void OnFractionalChange(wxSpinEvent& event);
    /// @brief Shows the PLL output frequency and retunes the VCO or checks the comparators after a PLL parameter change
    void OnPLLChanged();
    void ReadComparators();
    void UpdateInterfaceFrequencies();
    void UpdateCLKL();

    wxTextCtrl* txtFrequency;
    wxTextCtrl* txtFrequencyCLKL;
    wxComboBox* cmbCLKH_OV_CLKL_CGEN;
    wxStaticText* lblRxTSPfreq;
    wxStaticText* lblTxTSPfreq;
    wxStaticText* lblRefClk_MHz;
    wxStaticText* lblRealOutFrequency;
    wxSpinCtrl* spinFRAC_SDM_CGEN;
    wxCheckBox* chkAutoRetune;
    wxStaticText* lblVCO_CMPHO_CGEN;
    wxStaticText* lblVCO_CMPLO_CGEN;
    wxStaticText* lblCOARSE_STEPDONE_CGEN;
    wxStaticText* lblCOARSEPLL_COMPO_CGEN;
};

#endif // __lms7002_pnlCLKGEN_view__

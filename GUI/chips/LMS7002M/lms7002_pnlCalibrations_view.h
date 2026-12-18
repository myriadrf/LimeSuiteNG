#ifndef __lms7002_pnlCalibrations_view__
#define __lms7002_pnlCalibrations_view__

#include "ILMS7002MTab.h"

class lms7002_pnlCalibrations_view : public ILMS7002MTab
{
  public:
    lms7002_pnlCalibrations_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnParameterWritten(lime::LMS7002MCSR param) override;
    void OnCalibrateRx(wxCommandEvent& event);
    void OnCalibrateTx(wxCommandEvent& event);
    void OnCalibrateAll(wxCommandEvent& event);
    void Calibrate(bool rx, bool tx);
    void UpdatePhaseAngles();

    wxStaticText* txtRxPhaseAlpha;
    wxStaticText* txtTxPhaseAlpha;
    wxStaticText* lblCGENrefClk;
    wxTextCtrl* txtCalibrationBW;
};

#endif // __lms7002_pnlCalibrations_view__

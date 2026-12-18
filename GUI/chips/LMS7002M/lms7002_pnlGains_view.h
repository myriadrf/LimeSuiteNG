#ifndef __lms7002_pnlGains_view__
#define __lms7002_pnlGains_view__

#include "ILMS7002MTab.h"

class lms7002_pnlGains_view : public ILMS7002MTab
{
  public:
    lms7002_pnlGains_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnParameterWritten(lime::LMS7002MCSR param) override;
    void EnableGainControls();

    wxCheckBox* chkTRX_GAIN_SRC;
    std::vector<wxWindow*> mGainControls;
};

#endif // __lms7002_pnlGains_view__

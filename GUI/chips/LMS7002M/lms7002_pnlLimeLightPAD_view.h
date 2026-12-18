#ifndef __lms7002_pnlLimeLightPAD_view__
#define __lms7002_pnlLimeLightPAD_view__

#include "ILMS7002MTab.h"

class lms7002_pnlLimeLightPAD_view : public ILMS7002MTab
{
  public:
    lms7002_pnlLimeLightPAD_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnReadVerRevMask(wxCommandEvent& event);

    std::vector<wxRadioBox*> mDriverStrengthBoxes;
    wxStaticText* lblVER;
    wxStaticText* lblREV;
    wxStaticText* lblMASK;
};

#endif // __lms7002_pnlLimeLightPAD_view__

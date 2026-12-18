#ifndef __lms7002_pnlTRF_view__
#define __lms7002_pnlTRF_view__

#include "ILMS7002MTab.h"

class lms7002_pnlTRF_view : public ILMS7002MTab
{
  public:
    lms7002_pnlTRF_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    wxCheckBox* chkEN_NEXTTX_TRF;
};

#endif // __lms7002_pnlTRF_view__

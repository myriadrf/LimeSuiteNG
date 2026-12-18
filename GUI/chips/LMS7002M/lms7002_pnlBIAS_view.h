#ifndef __lms7002_pnlBIAS_view__
#define __lms7002_pnlBIAS_view__

#include "ILMS7002MTab.h"

class lms7002_pnlBIAS_view : public ILMS7002MTab
{
  public:
    lms7002_pnlBIAS_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);

  protected:
    void OnCalibrateRP_BIAS(wxCommandEvent& event);
};

#endif // __lms7002_pnlBIAS_view__

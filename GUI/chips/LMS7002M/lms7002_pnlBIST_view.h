#ifndef __lms7002_pnlBIST_view__
#define __lms7002_pnlBIST_view__

#include "ILMS7002MTab.h"

class lms7002_pnlBIST_view : public ILMS7002MTab
{
  public:
    lms7002_pnlBIST_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);

  protected:
    void OnReadSignature(wxCommandEvent& event);

    wxStaticText* lblBSTATE;
    wxStaticText* lblBSIGT;
    wxStaticText* lblBSIGR;
    wxStaticText* lblBSIGC;
};

#endif // __lms7002_pnlBIST_view__

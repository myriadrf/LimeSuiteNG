#ifndef __lms7002_pnlXBUF_view__
#define __lms7002_pnlXBUF_view__

#include "ILMS7002MTab.h"

class lms7002_pnlXBUF_view : public ILMS7002MTab
{
  public:
    lms7002_pnlXBUF_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
};

#endif // __lms7002_pnlXBUF_view__

#ifndef __lms8001_pnlLDO_view__
#define __lms8001_pnlLDO_view__

#include "ILMS8001Tab.h"

class lms8001_pnlLDO_view : public ILMS8001Tab
{
  public:
    lms8001_pnlLDO_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
};

#endif // __lms8001_pnlLDO_view__

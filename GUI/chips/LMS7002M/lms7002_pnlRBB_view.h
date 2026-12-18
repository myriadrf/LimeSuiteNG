#ifndef __lms7002_pnlRBB_view__
#define __lms7002_pnlRBB_view__

#include "ILMS7002MTab.h"

class lms7002_pnlRBB_view : public ILMS7002MTab
{
  public:
    lms7002_pnlRBB_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnTuneFilter(wxCommandEvent& event);

    wxTextCtrl* txtBandwidthMHz;
};

#endif // __lms7002_pnlRBB_view__

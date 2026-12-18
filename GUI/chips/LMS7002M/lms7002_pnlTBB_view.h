#ifndef __lms7002_pnlTBB_view__
#define __lms7002_pnlTBB_view__

#include "ILMS7002MTab.h"

class lms7002_pnlTBB_view : public ILMS7002MTab
{
  public:
    lms7002_pnlTBB_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateGUI() override;

  protected:
    void OnTuneFilter(wxCommandEvent& event);
    void OnTuneTxGain(wxCommandEvent& event);

    wxTextCtrl* txtBandwidthMHz;
};

#endif // __lms7002_pnlTBB_view__

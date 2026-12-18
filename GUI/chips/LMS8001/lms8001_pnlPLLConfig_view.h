#ifndef __lms8001_pnlPLLConfig_view__
#define __lms8001_pnlPLLConfig_view__

#include "ILMS8001Tab.h"

class lms8001_pnlPLLConfig_view : public ILMS8001Tab
{
  public:
    lms8001_pnlPLLConfig_view(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);

  protected:
    void OnSimpleProfileSelection(wxCommandEvent& event);

    wxCheckBox* chkSimpleProfileSelection;
    wxComboBox* cmbProfile;
    MuxControls mProfileMux;
};

#endif // __lms8001_pnlPLLConfig_view__

#ifndef __lms8001_mainPanel__
#define __lms8001_mainPanel__

#include "ISOCPanel.h"

#include <vector>

class wxNotebook;
class wxNotebookEvent;
class wxRadioBox;
class ILMS8001Tab;

namespace lime {
class LMS8001;
}

class lms8001_mainPanel : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);
    lms8001_mainPanel(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    bool Initialize(lime::LMS8001* pControl);
    bool Initialize(void* pControl) override;
    void UpdateGUI() override;

  protected:
    void OnNewProject(wxCommandEvent& event);
    void OnOpenProject(wxCommandEvent& event);
    void OnSaveProject(wxCommandEvent& event);
    void OnResetChip(wxCommandEvent& event);
    void OnRefresh(wxCommandEvent& event);
    void OnSwitchChannel(wxCommandEvent& event);
    void OnTabChanged(wxNotebookEvent& event);
    void ResetChip();

    lime::LMS8001* lmsControl;
    wxRadioBox* rgrChannel;
    wxNotebook* tabsNotebook;
    std::vector<ILMS8001Tab*> mTabs;
};

#endif // __lms8001_mainPanel__

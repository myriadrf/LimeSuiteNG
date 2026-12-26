#ifndef __lms7002_mainPanel__
#define __lms7002_mainPanel__

#include <functional>
#include <map>

#include "ISOCPanel.h"

class ILMS7002MTab;
class wxListBox;
class wxRadioButton;
class wxSimplebook;
class wxStaticText;

namespace lime {
class LMS7002M;
}

class lms7002_mainPanel : public ISOCPanel
{
  public:
    static ISOCPanel* Create(wxWindow* parent, wxWindowID id);

    lms7002_mainPanel(wxWindow* parent,
        wxWindowID id = wxID_ANY,
        const wxPoint& pos = wxDefaultPosition,
        const wxSize& size = wxDefaultSize,
        long style = wxTAB_TRAVERSAL);
    void UpdateVisiblePanel();
    void UpdateGUI() override;
    bool Initialize(lime::LMS7002M* socPtr);
    bool Initialize(void* socPtr) override;

  protected:
    void OnOpenProject(wxCommandEvent& event);
    void OnSaveProject(wxCommandEvent& event);
    void OnUploadAll(wxCommandEvent& event);
    void OnDownloadAll(wxCommandEvent& event);
    void OnResetChip(wxCommandEvent& event);
    void OnReadTemperature(wxCommandEvent& event);
    void OnChannelChange(wxCommandEvent& event);
    void OnBlockSelected(wxCommandEvent& event);
    void ShowCurrentBlock();

    using TabFactory = std::function<ILMS7002MTab*(wxWindow* parent)>;
    void AddTab(wxWindowID id, const wxString& title, TabFactory factory);
    ILMS7002MTab* GetTab(wxWindowID id);
    int ChannelOfTab(wxWindowID id) const;

    enum TabId {
        ID_TAB_CALIBRATIONS = 2048,
        ID_TAB_RFE,
        ID_TAB_RBB,
        ID_TAB_TRF,
        ID_TAB_TBB,
        ID_TAB_AFE,
        ID_TAB_BIAS,
        ID_TAB_LDO,
        ID_TAB_XBUF,
        ID_TAB_CLKGEN,
        ID_TAB_SXR,
        ID_TAB_SXT,
        ID_TAB_LIMELIGHT,
        ID_TAB_TXTSP,
        ID_TAB_RXTSP,
        ID_TAB_CDS,
        ID_TAB_BIST,
        ID_TAB_GAINS,
        ID_TAB_MCU,
        ID_TAB_R3
    };

    lime::LMS7002M* chip;
    /// The tabs built so far: a tab is built when its page is first shown, building all of them takes most of a second
    std::map<wxWindowID, ILMS7002MTab*> mTabs;
    /// Builds the tab of a page that has not been shown yet
    std::map<wxWindowID, TabFactory> mTabFactories;
    wxRadioButton* rbChannelA;
    wxRadioButton* rbChannelB;
    wxStaticText* txtTemperature;
    wxListBox* blocksList; ///< Selects the shown page of blocksBook, has the same order
    wxSimplebook* blocksBook;
};

#endif // __lms7002_mainPanel__

#include "LimeRFE_wxgui.h"

#include "SOC_GUIFactory.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/ToString.h"

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/choice.h>
#include <wx/filedlg.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/tglbtn.h>

#include <algorithm>
#include <cmath>
#include <initializer_list>

using namespace lime;

static bool limerfe_gui_isRegistered = RegisterToFactory<SOC_GUIFactory, &LimeRFE_wxgui::Create>(LimeRFE::DeviceTreeClass);

namespace {

constexpr const char* title = "LimeRFE";
/// @brief The channel group names, in LimeRFE::ChannelGroup order.
wxArrayString GroupNames(unsigned count = 3)
{
    const char* names[]{ "Wideband", "HAM", "Cellular" };
    wxArrayString items;
    for (unsigned i = 0; i < count && i < 3; ++i)
        items.Add(names[i]);
    return items;
}
constexpr std::array<uint8_t, 4> gpioPins{ 0, 1, 4, 5 };

wxChoice* NewChoice(wxWindow* parent, const wxArrayString& items, int selection = 0)
{
    wxChoice* choice = new wxChoice(parent, wxID_ANY, wxDefaultPosition, wxDefaultSize, items);
    choice->SetSelection(selection);
    return choice;
}

// wxWidgets 3.0's wxArrayString has no std::initializer_list constructor
wxChoice* NewChoice(wxWindow* parent, std::initializer_list<const char*> names, int selection = 0)
{
    wxArrayString items;
    for (const char* name : names)
        items.Add(name);
    return NewChoice(parent, items, selection);
}

wxTextCtrl* AddReadOnly(wxWindow* parent, wxSizer* sizer, const wxString& label, int width = 90)
{
    sizer->Add(new wxStaticText(parent, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
    wxTextCtrl* ctrl = new wxTextCtrl(parent, wxID_ANY, wxEmptyString, wxDefaultPosition, wxSize(width, -1), wxTE_READONLY);
    sizer->Add(ctrl, 0, wxEXPAND);
    return ctrl;
}

wxString PortName(LimeRFE::Port port)
{
    switch (port)
    {
    case LimeRFE::Port::TXRX:
        return "J3 - TX/RX";
    case LimeRFE::Port::TX:
        return "J4 - TX";
    case LimeRFE::Port::TXRX_30MHz:
        return "J5 - 30 MHz TX/RX";
    default:
        return "Default";
    }
}

wxString ModeName(LimeRFE::Mode mode)
{
    switch (mode)
    {
    case LimeRFE::Mode::RX:
        return "RX";
    case LimeRFE::Mode::TX:
        return "TX";
    case LimeRFE::Mode::TXRX:
        return "TX + RX";
    case LimeRFE::Mode::None:
        return "None";
    default:
        return "Unknown";
    }
}

/// @brief Cellular FDD bands only work in mode TXRX.
bool IsFixedTXRX(LimeRFE::Channel rxChannel)
{
    return LimeRFE::IsCellular(rxChannel) && rxChannel != LimeRFE::Channel::CELL_BAND38;
}

/// @brief Sets a flag for the scope, so the refresh timer skips its turns meanwhile.
struct BusyGuard {
    explicit BusyGuard(bool& b)
        : busy(b)
    {
        busy = true;
    }
    ~BusyGuard() { busy = false; }
    bool& busy;
};

} // namespace

ISOCPanel* LimeRFE_wxgui::Create(wxWindow* parent, wxWindowID id)
{
    return new LimeRFE_wxgui(parent, id);
}

LimeRFE_wxgui::LimeRFE_wxgui(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
    , board(nullptr)
    , mBusy(false)
    , mApplied(false)
    , refreshTimer(this)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 1, 5, 5);

    // Board level buttons
    wxBoxSizer* top = new wxBoxSizer(wxHORIZONTAL);
    auto addButton = [&](const wxString& label, void (LimeRFE_wxgui::*handler)(wxCommandEvent&), const wxString& tip) {
        wxButton* btn = new wxButton(this, wxID_ANY, label);
        btn->SetToolTip(tip);
        btn->Bind(wxEVT_BUTTON, handler, this);
        top->Add(btn, 0, wxALL, 2);
    };
    addButton("Read", &LimeRFE_wxgui::OnRead, "Read the board's configuration into the controls (Board->GUI)");
    addButton("Reset", &LimeRFE_wxgui::OnReset, "Reset the board to its default configuration");
    addButton("Open...", &LimeRFE_wxgui::OnLoadConfig, "Load a configuration (LimeSuite .ini file) and apply it");
    addButton("Save...", &LimeRFE_wxgui::OnSaveConfig, "Save the board's configuration and the power meter calibration");
    lblInfo = new wxStaticText(this, wxID_ANY, "Not connected");
    top->Add(lblInfo, 0, wxALIGN_CENTER_VERTICAL | wxALL, 5);
    mainSizer->Add(top);

    wxBoxSizer* columns = new wxBoxSizer(wxHORIZONTAL);
    wxBoxSizer* left = new wxBoxSizer(wxVERTICAL);
    left->Add(CreateConfigurationBox(this), 0, wxEXPAND | wxALL, 2);
    left->Add(CreateModeBox(this), 0, wxEXPAND | wxALL, 2);
    columns->Add(left);
    wxBoxSizer* right = new wxBoxSizer(wxVERTICAL);
    right->Add(CreatePowerMeterBox(this), 0, wxEXPAND | wxALL, 2);
    right->Add(CreateMiscBox(this), 0, wxEXPAND | wxALL, 2);
    columns->Add(right);
    mainSizer->Add(columns);

    Bind(wxEVT_TIMER, &LimeRFE_wxgui::OnTimer, this, refreshTimer.GetId());

    LimeRFE::BoardState defaults;
    StateToGUI(defaults);
    ShowMode(LimeRFE::Mode::None);
    UpdateForm();

    SetSizer(mainSizer);
    mainSizer->Fit(this);
    mainSizer->SetSizeHints(this);
}

LimeRFE_wxgui::~LimeRFE_wxgui()
{
    refreshTimer.Stop();
}

wxWindow* LimeRFE_wxgui::CreateConfigurationBox(wxWindow* parent)
{
    wxPanel* panel = new wxPanel(parent, wxID_ANY);
    wxStaticBoxSizer* box = new wxStaticBoxSizer(wxVERTICAL, panel, "Configuration");
    wxWindow* p = box->GetStaticBox();

    wxFlexGridSizer* grid = new wxFlexGridSizer(0, 4, 3, 5);
    grid->AddSpacer(1);
    grid->Add(new wxStaticText(p, wxID_ANY, "Type"));
    grid->Add(new wxStaticText(p, wxID_ANY, "Channel"));
    grid->Add(new wxStaticText(p, wxID_ANY, "Port"));
    auto addPath = [&](const wxString& label, PathControls& path) {
        grid->Add(new wxStaticText(p, wxID_ANY, label), 0, wxALIGN_CENTER_VERTICAL);
        path.group = NewChoice(p, GroupNames());
        path.group->Bind(wxEVT_CHOICE, &LimeRFE_wxgui::OnGroupChanged, this);
        grid->Add(path.group, 0, wxEXPAND);
        path.channel = new wxChoice(p, wxID_ANY, wxDefaultPosition, wxSize(190, -1));
        path.channel->Bind(wxEVT_CHOICE, &LimeRFE_wxgui::OnControlChanged, this);
        grid->Add(path.channel, 0, wxEXPAND);
        path.port = new wxChoice(p, wxID_ANY, wxDefaultPosition, wxSize(175, -1));
        path.port->Bind(wxEVT_CHOICE, &LimeRFE_wxgui::OnControlChanged, this);
        grid->Add(path.port, 0, wxEXPAND);
    };
    addPath("RX", rx);
    addPath("TX", tx);
    box->Add(grid, 0, wxALL, 5);

    chkTXSameAsRX = new wxCheckBox(p, wxID_ANY, "TX channel same as RX");
    chkTXSameAsRX->SetValue(true);
    chkTXSameAsRX->SetToolTip("Cellular channels always use the same channel for RX and TX");
    chkTXSameAsRX->Bind(wxEVT_CHECKBOX, &LimeRFE_wxgui::OnControlChanged, this);
    box->Add(chkTXSameAsRX, 0, wxALL, 2);

    wxBoxSizer* rxOptions = new wxBoxSizer(wxHORIZONTAL);
    chkNotch = new wxCheckBox(p, wxID_ANY, "RX notch filter");
    chkNotch->SetToolTip("Only in the RX path of the wideband 1 - 1000 MHz channel and the HAM channels up to 435 MHz");
    chkNotch->Bind(wxEVT_CHECKBOX, &LimeRFE_wxgui::OnControlChanged, this);
    rxOptions->Add(chkNotch, 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    rxOptions->Add(new wxStaticText(p, wxID_ANY, "RX attenuation:"), 0, wxALIGN_CENTER_VERTICAL | wxLEFT, 10);
    wxArrayString attenuations;
    for (int i = 0; i <= LimeRFE::AttenuationMaxCode; ++i)
        attenuations.Add(wxString::Format("%g dB", i * LimeRFE::AttenuationStep_dB));
    cmbAttenuation = NewChoice(p, attenuations);
    cmbAttenuation->Bind(wxEVT_CHOICE, &LimeRFE_wxgui::OnControlChanged, this);
    rxOptions->Add(cmbAttenuation, 0, wxALL, 2);
    box->Add(rxOptions);

    wxBoxSizer* swr = new wxBoxSizer(wxHORIZONTAL);
    chkSWREnable = new wxCheckBox(p, wxID_ANY, "SWR/power meter");
    chkSWREnable->Bind(wxEVT_CHECKBOX, &LimeRFE_wxgui::OnControlChanged, this);
    swr->Add(chkSWREnable, 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    swr->Add(new wxStaticText(p, wxID_ANY, "source:"), 0, wxALIGN_CENTER_VERTICAL | wxLEFT, 10);
    cmbSWRSource = NewChoice(p, { "External (J17, J18)", "Cellular" });
    cmbSWRSource->SetToolTip("External: forward signal on J18, reflected on J17 from an external coupler. "
                             "Cellular: the cellular TX amplifier outputs' internal coupler (power only)");
    cmbSWRSource->Bind(wxEVT_CHOICE, &LimeRFE_wxgui::OnControlChanged, this);
    swr->Add(cmbSWRSource, 0, wxALL, 2);
    box->Add(swr);

    btnConfigure = new wxButton(p, wxID_ANY, "Configure");
    btnConfigure->SetToolTip("Write the configuration to the board. It starts in mode RX (cellular FDD bands: TX + RX)");
    btnConfigure->Bind(wxEVT_BUTTON, &LimeRFE_wxgui::OnConfigure, this);
    box->Add(btnConfigure, 0, wxALL, 2);

    panel->SetSizerAndFit(box);
    return panel;
}

wxWindow* LimeRFE_wxgui::CreateModeBox(wxWindow* parent)
{
    wxPanel* panel = new wxPanel(parent, wxID_ANY);
    wxStaticBoxSizer* box = new wxStaticBoxSizer(wxHORIZONTAL, panel, "Mode");
    wxWindow* p = box->GetStaticBox();
    tglRX = new wxToggleButton(p, wxID_ANY, "RX");
    tglRX->Bind(wxEVT_TOGGLEBUTTON, &LimeRFE_wxgui::OnModeToggled, this);
    box->Add(tglRX, 0, wxALL, 2);
    tglTX = new wxToggleButton(p, wxID_ANY, "TX");
    tglTX->Bind(wxEVT_TOGGLEBUTTON, &LimeRFE_wxgui::OnModeToggled, this);
    box->Add(tglTX, 0, wxALL, 2);
    box->Add(new wxStaticText(p, wxID_ANY, "Active:"), 0, wxALIGN_CENTER_VERTICAL | wxLEFT, 10);
    lblMode = new wxStaticText(p, wxID_ANY, "None", wxDefaultPosition, wxSize(80, -1));
    box->Add(lblMode, 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    box->GetStaticBox()->SetToolTip("Enabled once the configuration above is on the board. Cellular FDD bands are always TX + RX, "
                                    "and RX and TX can't both be on when they use the same port");
    panel->SetSizerAndFit(box);
    return panel;
}

wxWindow* LimeRFE_wxgui::CreatePowerMeterBox(wxWindow* parent)
{
    wxPanel* panel = new wxPanel(parent, wxID_ANY);
    pnlPowerMeter = panel;
    wxStaticBoxSizer* box = new wxStaticBoxSizer(wxVERTICAL, panel, "Power meter");
    wxWindow* p = box->GetStaticBox();

    wxBoxSizer* top = new wxBoxSizer(wxHORIZONTAL);
    wxButton* btnRead = new wxButton(p, wxID_ANY, "Read");
    btnRead->Bind(wxEVT_BUTTON, &LimeRFE_wxgui::OnPowerMeterRead, this);
    top->Add(btnRead, 0, wxALL, 2);
    top->Add(new wxStaticText(p, wxID_ANY, "Auto refresh:"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    cmbRefreshRate = NewChoice(p, { "Off", "0.5 s", "1 s" });
    cmbRefreshRate->Bind(wxEVT_CHOICE, &LimeRFE_wxgui::OnAutoRefresh, this);
    top->Add(cmbRefreshRate, 0, wxALL, 2);
    box->Add(top);

    wxFlexGridSizer* grid = new wxFlexGridSizer(0, 4, 3, 5);
    txtPower_dBm = AddReadOnly(p, grid, "Power [dBm]");
    txtPowerADC = AddReadOnly(p, grid, "ADC1");
    txtPower_W = AddReadOnly(p, grid, "Power [W]");
    txtReflectionADC = AddReadOnly(p, grid, "ADC2");
    txtReturnLoss = AddReadOnly(p, grid, "Return loss [dB]");
    txtGamma = AddReadOnly(p, grid, "Gamma");
    txtSWR = AddReadOnly(p, grid, "SWR");
    txtTemperature = AddReadOnly(p, grid, "MCU temp. [C]");
    box->Add(grid, 0, wxALL, 5);

    wxStaticBoxSizer* calBox = new wxStaticBoxSizer(wxVERTICAL, p, "Calibration");
    wxWindow* cp = calBox->GetStaticBox();
    wxFlexGridSizer* cal = new wxFlexGridSizer(0, 5, 3, 5);
    cal->Add(new wxStaticText(cp, wxID_ANY, "Measured power [dBm]"), 0, wxALIGN_CENTER_VERTICAL);
    txtCalPower = new wxTextCtrl(cp, wxID_ANY, "0", wxDefaultPosition, wxSize(60, -1));
    cal->Add(txtCalPower);
    cal->Add(new wxStaticText(cp, wxID_ANY, "Return loss [dB]"), 0, wxALIGN_CENTER_VERTICAL);
    txtCalReturnLoss = new wxTextCtrl(cp, wxID_ANY, "0", wxDefaultPosition, wxSize(60, -1));
    txtCalReturnLoss->SetToolTip("External coupler only");
    cal->Add(txtCalReturnLoss);
    wxButton* btnCalibrate = new wxButton(cp, wxID_ANY, "Calibrate");
    btnCalibrate->SetToolTip("Correct the readings so that they show the externally measured values. "
                             "Saved into the .ini file with the configuration");
    btnCalibrate->Bind(wxEVT_BUTTON, &LimeRFE_wxgui::OnCalibrate, this);
    cal->Add(btnCalibrate);
    calBox->Add(cal, 0, wxALL, 2);
    lblCalibration = new wxStaticText(cp, wxID_ANY, wxEmptyString);
    calBox->Add(lblCalibration, 0, wxALL, 2);
    box->Add(calBox, 0, wxEXPAND | wxALL, 2);

    panel->SetSizerAndFit(box);
    return panel;
}

wxWindow* LimeRFE_wxgui::CreateMiscBox(wxWindow* parent)
{
    wxPanel* panel = new wxPanel(parent, wxID_ANY);
    wxStaticBoxSizer* box = new wxStaticBoxSizer(wxVERTICAL, panel, "Fan and GPIO");
    wxWindow* p = box->GetStaticBox();

    chkFan = new wxCheckBox(p, wxID_ANY, "Fan");
    chkFan->SetToolTip("The board does not report the fan state: this shows the last one set here");
    chkFan->Bind(wxEVT_CHECKBOX, &LimeRFE_wxgui::OnFan, this);
    box->Add(chkFan, 0, wxALL, 2);

    wxBoxSizer* gpio = new wxBoxSizer(wxHORIZONTAL);
    gpio->Add(new wxStaticText(p, wxID_ANY, "GPIO"), 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    wxArrayString pins;
    for (uint8_t pin : gpioPins)
        pins.Add(wxString::Format("%i", pin));
    cmbGPIOPin = NewChoice(p, pins);
    cmbGPIOPin->SetToolTip("The HW 1v0 firmware numbers its GPIOs 4 and 5, the HW 1v31 firmware 0 and 1 "
                           "(GPIO1 being the band 38 TX enable input)");
    gpio->Add(cmbGPIOPin, 0, wxALL, 2);
    cmbGPIODirection = NewChoice(p, { "Output", "Input" }, 1);
    gpio->Add(cmbGPIODirection, 0, wxALL, 2);
    wxButton* btnDirection = new wxButton(p, wxID_ANY, "Set direction");
    btnDirection->Bind(wxEVT_BUTTON, &LimeRFE_wxgui::OnGPIODirection, this);
    gpio->Add(btnDirection, 0, wxALL, 2);
    chkGPIOValue = new wxCheckBox(p, wxID_ANY, "High");
    gpio->Add(chkGPIOValue, 0, wxALIGN_CENTER_VERTICAL | wxALL, 2);
    wxButton* btnSet = new wxButton(p, wxID_ANY, "Set");
    btnSet->Bind(wxEVT_BUTTON, &LimeRFE_wxgui::OnGPIOSet, this);
    gpio->Add(btnSet, 0, wxALL, 2);
    wxButton* btnGet = new wxButton(p, wxID_ANY, "Get");
    btnGet->Bind(wxEVT_BUTTON, &LimeRFE_wxgui::OnGPIOGet, this);
    gpio->Add(btnGet, 0, wxALL, 2);
    box->Add(gpio);

    panel->SetSizerAndFit(box);
    return panel;
}

bool LimeRFE_wxgui::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<LimeRFE*>(soc));
}

bool LimeRFE_wxgui::Initialize(LimeRFE* pBoard)
{
    StopAutoRefresh();
    board = pBoard;
    mApplied = false;
    if (!board)
        return false;

    LimeRFE::BoardInfo info;
    if (board->GetInfo(info) == OpStatus::Success)
        lblInfo->SetLabel(wxString::Format("firmware: %i  hardware: 0x%02X  link: %s",
            info.firmwareVersion,
            info.hardwareVersion,
            board->GetLink() == ILimeRFE_Comms::Link::Serial ? "USB" : "I2C"));
    else
        lblInfo->SetLabel("no answer from the board");
    ReadBoardState();
    ShowCalibration();
    return true;
}

void LimeRFE_wxgui::UpdateGUI()
{
    ReadBoardState();
}

bool LimeRFE_wxgui::Check(OpStatus status, const wxString& what)
{
    if (status == OpStatus::Success)
        return true;
    wxString message = what + ": " + wxString(ToString(status));
    const std::string& details = lime::GetLastErrorMessage();
    if (!details.empty())
        message += "\n" + wxString(details);
    wxMessageBox(message, title, wxICON_ERROR, this);
    return false;
}

/*******************************************************************************
 * Configuration
 ******************************************************************************/

void LimeRFE_wxgui::FillChannels(PathControls& path, LimeRFE::ChannelGroup group, LimeRFE::Channel select)
{
    path.channels.clear();
    path.channel->Clear();
    for (const LimeRFE::ChannelInfo& c : LimeRFE::GetChannels())
    {
        if (LimeRFE::GetChannelGroup(c.id) != group)
            continue;
        path.channels.push_back(c.id);
        path.channel->Append(wxString(std::string(c.name)));
    }
    auto it = std::find(path.channels.begin(), path.channels.end(), select);
    path.channel->SetSelection(it != path.channels.end() ? it - path.channels.begin() : 0);
}

void LimeRFE_wxgui::FillPorts(PathControls& path, bool isTX, LimeRFE::Port select)
{
    path.ports = LimeRFE::GetPorts(SelectedChannel(path), isTX);
    path.port->Clear();
    for (LimeRFE::Port port : path.ports)
        path.port->Append(PortName(port));
    auto it = std::find(path.ports.begin(), path.ports.end(), select);
    path.port->SetSelection(it != path.ports.end() ? it - path.ports.begin() : 0);
}

LimeRFE::Channel LimeRFE_wxgui::SelectedChannel(const PathControls& path) const
{
    const int index = path.channel->GetSelection();
    if (index < 0 || index >= static_cast<int>(path.channels.size()))
        return LimeRFE::Channel::WB_1000;
    return path.channels.at(index);
}

LimeRFE::Port LimeRFE_wxgui::SelectedPort(const PathControls& path) const
{
    const int index = path.port->GetSelection();
    if (index < 0 || index >= static_cast<int>(path.ports.size()))
        return LimeRFE::Port::TXRX;
    return path.ports.at(index);
}

LimeRFE::BoardState LimeRFE_wxgui::GUIToState() const
{
    LimeRFE::BoardState state;
    state.rxChannel = SelectedChannel(rx);
    state.txChannel = chkTXSameAsRX->GetValue() ? state.rxChannel : SelectedChannel(tx);
    state.rxPort = SelectedPort(rx);
    state.txPort = SelectedPort(tx);
    state.mode = mAppliedState.mode;
    state.notch = chkNotch->GetValue() && LimeRFE::HasNotch(state.rxChannel);
    state.attenuation = cmbAttenuation->GetSelection();
    state.swrEnable = chkSWREnable->GetValue();
    state.swrSource = static_cast<LimeRFE::SWRSource>(cmbSWRSource->GetSelection());
    return state;
}

void LimeRFE_wxgui::StateToGUI(const LimeRFE::BoardState& state)
{
    // A board without a configuration reports no channel
    const LimeRFE::Channel rxChannel = LimeRFE::FindChannel(state.rxChannel) ? state.rxChannel : LimeRFE::Channel::WB_1000;
    const LimeRFE::Channel txChannel = LimeRFE::FindChannel(state.txChannel) ? state.txChannel : rxChannel;

    rx.group->SetSelection(static_cast<int>(LimeRFE::GetChannelGroup(rxChannel)));
    FillChannels(rx, LimeRFE::GetChannelGroup(rxChannel), rxChannel);
    chkTXSameAsRX->SetValue(txChannel == rxChannel);
    tx.group->Set(GroupNames());
    tx.group->SetSelection(static_cast<int>(LimeRFE::GetChannelGroup(txChannel)));
    FillChannels(tx, LimeRFE::GetChannelGroup(txChannel), txChannel);
    FillPorts(rx, false, state.rxPort);
    FillPorts(tx, true, state.txPort);
    chkNotch->SetValue(state.notch);
    cmbAttenuation->SetSelection(std::min<int>(state.attenuation, LimeRFE::AttenuationMaxCode));
    chkSWREnable->SetValue(state.swrEnable);
    cmbSWRSource->SetSelection(static_cast<int>(state.swrSource));
}

void LimeRFE_wxgui::UpdateForm()
{
    const LimeRFE::Channel rxChannel = SelectedChannel(rx);
    const bool rxCellular = LimeRFE::IsCellular(rxChannel);

    // Cellular channels: TX the same as RX. Otherwise TX can't be cellular.
    if (rxCellular)
        chkTXSameAsRX->SetValue(true);
    chkTXSameAsRX->Enable(!rxCellular);
    const unsigned txGroups = rxCellular ? 3 : 2;
    if (tx.group->GetCount() != txGroups)
    {
        const int selection = tx.group->GetSelection();
        tx.group->Set(GroupNames(txGroups));
        tx.group->SetSelection(selection < static_cast<int>(txGroups) ? selection : 0);
        if (selection >= static_cast<int>(txGroups))
            FillChannels(tx, LimeRFE::ChannelGroup::Wideband, LimeRFE::Channel::WB_1000);
    }
    const bool sameAsRX = chkTXSameAsRX->GetValue();
    if (sameAsRX && SelectedChannel(tx) != rxChannel)
    {
        tx.group->SetSelection(rx.group->GetSelection());
        FillChannels(tx, LimeRFE::GetChannelGroup(rxChannel), rxChannel);
    }
    tx.group->Enable(!sameAsRX);
    tx.channel->Enable(!sameAsRX);

    FillPorts(rx, false, SelectedPort(rx));
    FillPorts(tx, true, SelectedPort(tx));

    const bool notch = LimeRFE::HasNotch(rxChannel);
    if (!notch)
        chkNotch->SetValue(false);
    chkNotch->Enable(notch);
    cmbSWRSource->Enable(chkSWREnable->GetValue());

    // The mode can be changed once the form shows the board's configuration
    const bool onBoard = mApplied && GUIToState() == mAppliedState;
    btnConfigure->SetLabel(onBoard ? "Configure" : "Configure *");
    const bool modeEnabled = onBoard && !IsFixedTXRX(mAppliedState.rxChannel);
    tglRX->Enable(modeEnabled);
    tglTX->Enable(modeEnabled);

    const bool meter = mApplied && mAppliedState.swrEnable;
    pnlPowerMeter->Enable(meter);
    if (!meter)
        StopAutoRefresh();
    const bool reflection = mAppliedState.swrSource == LimeRFE::SWRSource::External;
    for (wxWindow* w : { txtReflectionADC, txtReturnLoss, txtGamma, txtSWR, txtCalReturnLoss })
        w->Enable(meter && reflection);

    Layout();
}

void LimeRFE_wxgui::ShowMode(LimeRFE::Mode mode)
{
    tglRX->SetValue(mode == LimeRFE::Mode::RX || mode == LimeRFE::Mode::TXRX);
    tglTX->SetValue(mode == LimeRFE::Mode::TX || mode == LimeRFE::Mode::TXRX);
    lblMode->SetLabel(ModeName(mode));
}

void LimeRFE_wxgui::ReadBoardState()
{
    if (!board)
        return;
    LimeRFE::BoardState state;
    if (!Check(board->GetState(state), "Reading the configuration"))
        return;
    mAppliedState = state;
    mApplied = true;
    StateToGUI(state);
    ShowMode(state.mode);
    UpdateForm();
}

void LimeRFE_wxgui::OnGroupChanged(wxCommandEvent& event)
{
    PathControls& path = event.GetEventObject() == tx.group ? tx : rx;
    const auto group = static_cast<LimeRFE::ChannelGroup>(path.group->GetSelection());
    FillChannels(path, group, LimeRFE::Channel::NotSelected);
    UpdateForm();
}

void LimeRFE_wxgui::OnControlChanged(wxCommandEvent& event)
{
    UpdateForm();
}

void LimeRFE_wxgui::OnConfigure(wxCommandEvent& event)
{
    if (!board)
        return;
    LimeRFE::BoardState state = GUIToState();
    state.mode = IsFixedTXRX(state.rxChannel) ? LimeRFE::Mode::TXRX : LimeRFE::Mode::RX;
    if (!Check(board->Configure(state), "Configuring the board"))
        return;
    mAppliedState = state;
    mApplied = true;
    ShowMode(state.mode);
    UpdateForm();
}

void LimeRFE_wxgui::OnRead(wxCommandEvent& event)
{
    ReadBoardState();
}

void LimeRFE_wxgui::OnReset(wxCommandEvent& event)
{
    if (board && Check(board->Reset(), "Resetting the board"))
        ReadBoardState();
}

void LimeRFE_wxgui::OnLoadConfig(wxCommandEvent& event)
{
    if (!board)
        return;
    wxFileDialog dlg(
        this, "Open LimeRFE configuration", "", "", "Config files (*.ini)|*.ini|All files|*", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dlg.ShowModal() != wxID_OK)
        return;
    if (Check(board->LoadConfig(dlg.GetPath().ToStdString()), "Loading the configuration"))
    {
        ReadBoardState();
        ShowCalibration();
    }
}

void LimeRFE_wxgui::OnSaveConfig(wxCommandEvent& event)
{
    if (!board)
        return;
    wxFileDialog dlg(this, "Save LimeRFE configuration", "", "", "Config files (*.ini)|*.ini", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
    if (dlg.ShowModal() != wxID_OK)
        return;
    Check(board->SaveConfig(dlg.GetPath().ToStdString()), "Saving the configuration");
}

/*******************************************************************************
 * Mode
 ******************************************************************************/

void LimeRFE_wxgui::OnModeToggled(wxCommandEvent& event)
{
    if (!board || !mApplied)
        return;
    bool rxOn = tglRX->GetValue();
    bool txOn = tglTX->GetValue();
    // One port can't receive and transmit at once: the other direction is switched off
    if (rxOn && txOn && mAppliedState.rxPort == mAppliedState.txPort)
    {
        if (event.GetEventObject() == tglRX)
            txOn = false;
        else
            rxOn = false;
    }
    // Band 38 is always in RX or TX
    if (mAppliedState.rxChannel == LimeRFE::Channel::CELL_BAND38 && !rxOn && !txOn)
    {
        ShowMode(mAppliedState.mode);
        return;
    }

    LimeRFE::Mode mode = LimeRFE::Mode::None;
    if (rxOn && txOn)
        mode = LimeRFE::Mode::TXRX;
    else if (rxOn)
        mode = LimeRFE::Mode::RX;
    else if (txOn)
        mode = LimeRFE::Mode::TX;
    if (Check(board->SetMode(mode), "Changing the mode"))
        mAppliedState.mode = mode;
    ShowMode(mAppliedState.mode);
}

/*******************************************************************************
 * Power meter
 ******************************************************************************/

void LimeRFE_wxgui::StopAutoRefresh()
{
    refreshTimer.Stop();
    cmbRefreshRate->SetSelection(0);
}

void LimeRFE_wxgui::UpdatePowerMeter()
{
    if (!board || mBusy)
        return;
    BusyGuard guard(mBusy);

    LimeRFE::PowerMeasurement m;
    OpStatus status = board->ReadPowerMeter(mAppliedState.swrSource, m);
    double temperature = 0;
    if (status == OpStatus::Success)
        status = board->ReadTemperature(temperature);
    if (status != OpStatus::Success)
    {
        StopAutoRefresh();
        Check(status, "Reading the power meter");
        return;
    }

    txtPowerADC->SetValue(wxString::Format("%u", m.powerADC));
    txtReflectionADC->SetValue(wxString::Format("%u", m.reflectionADC));
    txtPower_dBm->SetValue(wxString::Format("%.2f", m.power_dBm));
    txtPower_W->SetValue(wxString::Format("%.3g", m.power_W));
    if (m.hasReflection)
    {
        txtReturnLoss->SetValue(wxString::Format("%.2f", m.returnLoss_dB));
        txtGamma->SetValue(wxString::Format("%.3f", m.gamma));
        txtSWR->SetValue(std::isinf(m.swr) ? wxString("inf") : wxString::Format("%.2f", m.swr));
    }
    else
    {
        txtReturnLoss->Clear();
        txtGamma->Clear();
        txtSWR->Clear();
    }
    txtTemperature->SetValue(wxString::Format("%.0f", temperature));
}

void LimeRFE_wxgui::OnPowerMeterRead(wxCommandEvent& event)
{
    UpdatePowerMeter();
}

void LimeRFE_wxgui::OnAutoRefresh(wxCommandEvent& event)
{
    switch (cmbRefreshRate->GetSelection())
    {
    case 1:
        refreshTimer.Start(500);
        break;
    case 2:
        refreshTimer.Start(1000);
        break;
    default:
        refreshTimer.Stop();
    }
}

void LimeRFE_wxgui::OnTimer(wxTimerEvent& event)
{
    // Only while the panel is on screen
    if (!IsShownOnScreen())
        return;
    UpdatePowerMeter();
}

void LimeRFE_wxgui::OnCalibrate(wxCommandEvent& event)
{
    if (!board)
        return;
    const bool external = mAppliedState.swrSource == LimeRFE::SWRSource::External;
    double power = 0;
    double returnLoss = 0;
    if (!txtCalPower->GetValue().ToDouble(&power) || (external && !txtCalReturnLoss->GetValue().ToDouble(&returnLoss)))
    {
        wxMessageBox(
            external ? "Enter the measured power and return loss" : "Enter the measured power", title, wxICON_WARNING, this);
        return;
    }
    if (!Check(board->CalibratePowerMeter(mAppliedState.swrSource, power, returnLoss), "Calibrating the power meter"))
        return;
    ShowCalibration();
    UpdatePowerMeter();
}

void LimeRFE_wxgui::ShowCalibration()
{
    if (!board)
        return;
    const LimeRFE::PowerMeterCalibration& c = board->GetPowerMeterCalibration();
    lblCalibration->SetLabel(wxString::Format("Corrections: power %.2f dB, cellular power %.2f dB, return loss %.2f dB",
        c.power_dB,
        c.cellularPower_dB,
        c.returnLoss_dB));
    Layout();
}

/*******************************************************************************
 * Fan, GPIO
 ******************************************************************************/

void LimeRFE_wxgui::OnFan(wxCommandEvent& event)
{
    if (board && !Check(board->SetFan(chkFan->GetValue()), "Switching the fan"))
        chkFan->SetValue(!chkFan->GetValue());
}

uint8_t LimeRFE_wxgui::SelectedGPIOPin() const
{
    return gpioPins.at(cmbGPIOPin->GetSelection());
}

void LimeRFE_wxgui::OnGPIODirection(wxCommandEvent& event)
{
    if (!board)
        return;
    Check(board->ConfigureGPIO(SelectedGPIOPin(), static_cast<LimeRFE::GPIODirection>(cmbGPIODirection->GetSelection())),
        "Configuring the GPIO");
}

void LimeRFE_wxgui::OnGPIOSet(wxCommandEvent& event)
{
    if (board)
        Check(board->SetGPIO(SelectedGPIOPin(), chkGPIOValue->GetValue()), "Setting the GPIO");
}

void LimeRFE_wxgui::OnGPIOGet(wxCommandEvent& event)
{
    if (!board)
        return;
    bool value = false;
    if (Check(board->GetGPIO(SelectedGPIOPin(), value), "Reading the GPIO"))
        chkGPIOValue->SetValue(value);
}

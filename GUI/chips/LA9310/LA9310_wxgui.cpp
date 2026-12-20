#include "LA9310_wxgui.h"
#include "limesuiteng/Logger.h"

#include "SOC_GUIFactory.h"

#include "chips/LA9310/LA9310.h"
#include "chips/LA9310/PHYTimer.h"
#include "chips/LA9310/firmware/IQStreamer.h"
#include "chips/LA9310/firmware/LA9310_FW_Impl.h"

#include "widgets/DCCorrectorPanel.h"
#include "widgets/QECPanel.h"
#include "widgets/ToneGeneratorPanel.h"

#include <wx/button.h>
#include <wx/sizer.h>

#include <algorithm>
#include <iterator>
#include <vector>
using namespace lime;

static bool isRegistered = RegisterToFactory<SOC_GUIFactory, &LA9310_wxgui::Create>("LA9310");

ISOCPanel* LA9310_wxgui::Create(wxWindow* parent, wxWindowID id)
{
    return new LA9310_wxgui(parent, id);
}

LA9310_wxgui::LA9310_wxgui(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ISOCPanel(parent, id, pos, size, style)
{
    wxFlexGridSizer* fgSizer246;
    fgSizer246 = new wxFlexGridSizer(0, 1, 0, 0);
    fgSizer246->SetFlexibleDirection(wxVERTICAL);
    fgSizer246->SetNonFlexibleGrowMode(wxFLEX_GROWMODE_SPECIFIED);

    // QEC panels are added in Initialize(), the channel count comes from the VSPA firmware
    qecSizer = new wxFlexGridSizer(0, 4, 0, 0);
    fgSizer246->Add(qecSizer);

    wxButton* btnReadQEC = new wxButton(this, wxID_ANY, "Read QEC");
    btnReadQEC->SetToolTip("Read the QEC corrections of all channels back from the VSPA");
    btnReadQEC->Bind(wxEVT_BUTTON, [this](wxCommandEvent&) { ReadQEC(); });
    fgSizer246->Add(btnReadQEC);

    txtonepanel = std::make_unique<ToneGeneratorPanel>(this, wxID_ANY, "Tx Tone");
    fgSizer246->Add(txtonepanel.get());

    chkDAC_IQ = new wxCheckBox(this, wxID_ANY, "DAC_IQ (tx_dma_allowed)");
    chkDAC_IQ->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onPhytimer), nullptr, this);
    fgSizer246->Add(chkDAC_IQ);
    timer_map[chkDAC_IQ] = 11;

    chkPA_EN = new wxCheckBox(this, wxID_ANY, "PA_EN/GPIO_12");
    chkPA_EN->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onPhytimer), nullptr, this);
    fgSizer246->Add(chkPA_EN);
    timer_map[chkPA_EN] = 20;

    chkLNA1_EN = new wxCheckBox(this, wxID_ANY, "LNA1_EN/GPIO_11");
    chkLNA1_EN->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onPhytimer), nullptr, this);
    fgSizer246->Add(chkLNA1_EN);
    timer_map[chkLNA1_EN] = 19;

    chkTXRX1 = new wxCheckBox(this, wxID_ANY, "TXRX1/GPIO_08 (Tx RF switch)");
    chkTXRX1->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onPhytimer), nullptr, this);
    fgSizer246->Add(chkTXRX1);
    timer_map[chkTXRX1] = 15;

    chkTXRX0 = new wxCheckBox(this, wxID_ANY, "TXRX0/GPIO_07");
    chkTXRX0->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onPhytimer), nullptr, this);
    fgSizer246->Add(chkTXRX0);
    timer_map[chkTXRX0] = 16;

    chkAXIQLoopback = new wxCheckBox(this, wxID_ANY, "AXIQ loopback");
    chkAXIQLoopback->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onLoopback), nullptr, this);
    fgSizer246->Add(chkAXIQLoopback);

    chkPPSDO = new wxCheckBox(this, wxID_ANY, "PPSDO (discipline XO DAC to PPS)");
    chkPPSDO->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(LA9310_wxgui::onPPSDO), nullptr, this);
    fgSizer246->Add(chkPPSDO);

    wxFlexGridSizer* tddsizer;
    tddsizer = new wxFlexGridSizer(0, 5, 0, 0);
    tddsizer->SetFlexibleDirection(wxVERTICAL);
    tddsizer->SetNonFlexibleGrowMode(wxFLEX_GROWMODE_SPECIFIED);

    SetSizer(fgSizer246);
    Layout();
    fgSizer246->Fit(this);
}

LA9310_wxgui::~LA9310_wxgui()
{
}

bool LA9310_wxgui::Initialize(lime::LA9310_IQStreamer* soc)
{
    if (!soc)
        return false;

    iqstreamer = soc;
    for (auto ctrl : timer_map)
    {
        ctrl.first->SetValue(iqstreamer->fw->phytimer.GetTimerControl(ctrl.second).GetTriggerValue());
    }

    BuildQECPanels();
    txtonepanel->Initialize(soc->GetTxToneGenerator(0));
    return true;
}

void LA9310_wxgui::BuildQECPanels()
{
    qecSizer->Clear(false);
    rxqecpanels.clear();
    txqecpanels.clear();

    // e_rx_channel/e_tx_channel order. Older firmware reports no channels and has only the first of each direction,
    // whose QEC reports NotSupported.
    static const char* const rxNames[] = { "RO0", "RO1", "RX0", "RX1" };
    static const char* const txNames[] = { "TX0" };
    const auto build = [this](TRXDir dir, const auto& names, std::vector<std::unique_ptr<QECPanel>>& panels) {
        const uint32_t count = std::clamp<uint32_t>(iqstreamer->GetChannelCount(dir), 1, std::size(names));
        for (uint32_t ch = 0; ch < count; ++ch)
        {
            const wxString title = wxString::Format("%s QEC %s", dir == TRXDir::Rx ? "Rx" : "Tx", names[ch]);
            auto panel = std::make_unique<QECPanel>(this, wxID_ANY, title);
            panel->Initialize(dir == TRXDir::Rx ? iqstreamer->GetRxQEC(ch) : iqstreamer->GetTxQEC(ch));
            qecSizer->Add(panel.get());
            panels.push_back(std::move(panel));
        }
    };
    build(TRXDir::Rx, rxNames, rxqecpanels);
    build(TRXDir::Tx, txNames, txqecpanels);

    Layout();
    GetSizer()->Fit(this);
    if (GetParent())
        GetParent()->Layout();
}

bool LA9310_wxgui::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<lime::LA9310_IQStreamer*>(soc));
}

void LA9310_wxgui::ReadQEC()
{
    for (auto& panel : rxqecpanels)
        panel->UpdateGUI();
    for (auto& panel : txqecpanels)
        panel->UpdateGUI();
}

void LA9310_wxgui::UpdateGUI()
{
    ReadQEC();
}

void LA9310_wxgui::onPhytimer(wxCommandEvent& event)
{
    const uint16_t timer_id = timer_map.at(reinterpret_cast<wxCheckBox*>(event.GetEventObject()));
    iqstreamer->fw->phytimer.GetTimerControl(timer_id).TriggerDirectly(
        event.IsChecked() ? PHYTimerControl::TriggerLogic::ForceOne : PHYTimerControl::TriggerLogic::ForceZero);
}

void LA9310_wxgui::onLoopback(wxCommandEvent& event)
{
    iqstreamer->fw->DigitalLoopback(event.IsChecked());
}

void LA9310_wxgui::onPPSDO(wxCommandEvent& event)
{
    if (iqstreamer->fw->EnablePPSDO(event.IsChecked()) != OpStatus::Success)
        chkPPSDO->SetValue(!event.IsChecked());
}

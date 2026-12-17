#include "pnlGPIO_Interface.h"
#include "limesuiteng/Logger.h"
#include "limesuiteng/SDRDescriptor.h"
#include "protocols/LMSBoards.h"

#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/checkbox.h>
#include <wx/statbox.h>
#include <wx/button.h>
#include <wx/filedlg.h>
#include <wx/wupdlock.h>

#include "limesuiteng/SDRDevice.h"

#include "SOC_GUIFactory.h"
#include "boards/GPIO.h"

using namespace lime;
using namespace std;

static bool isRegistered = RegisterToFactory<SOC_GUIFactory, &pnlGPIO_Interface::Create>("GPIO");

ISOCPanel* pnlGPIO_Interface::Create(wxWindow* parent, wxWindowID id)
{
    return new pnlGPIO_Interface(parent, id);
}

pnlGPIO_Interface::pnlGPIO_Interface(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, int style)
    : ISOCPanel(parent, id, pos, size, style)
    , control(nullptr)
{
#ifdef WIN32
    SetBackgroundColour(wxSystemSettings::GetColour(wxSYS_COLOUR_BTNFACE));
#endif
}

bool pnlGPIO_Interface::Initialize(void* soc)
{
    return Initialize(reinterpret_cast<lime::GPIO_Interface*>(soc));
}

bool pnlGPIO_Interface::Initialize(lime::GPIO_Interface* pControl)
{
    control = pControl;
    if (!control)
        return false;

    auto gpioSizer = new wxFlexGridSizer(0, 4, 0, 0);
    auto groupSizer = new wxStaticBoxSizer(new wxStaticBox(this, wxID_ANY, wxT("GPIO Control")), wxVERTICAL);
    auto headerSizer = new wxBoxSizer(wxHORIZONTAL);
    auto btnLoad = new wxButton(this, wxID_REFRESH, wxT("Load"));
    btnLoad->Bind(wxEVT_BUTTON, &pnlGPIO_Interface::OnLoad, this);
    headerSizer->Add(btnLoad, 0, wxRIGHT, 5);

    auto btnSave = new wxButton(this, wxID_REFRESH, wxT("Save"));
    btnSave->Bind(wxEVT_BUTTON, &pnlGPIO_Interface::OnSave, this);
    headerSizer->Add(btnSave, 0, wxRIGHT, 5);

    auto refreshButton = new wxButton(this, wxID_REFRESH, wxT("Refresh"));
    refreshButton->Bind(wxEVT_BUTTON, &pnlGPIO_Interface::OnRefresh, this);
    headerSizer->AddStretchSpacer(1);
    headerSizer->Add(refreshButton, 0, wxRIGHT, 5);
    groupSizer->Add(headerSizer, 0, wxEXPAND | wxALL, 5);
    groupSizer->Add(gpioSizer, 1, wxEXPAND | wxALIGN_LEFT | wxALIGN_TOP, 5);

    auto pins = control->GetPins();

    std::vector<GPIO_Group> groups = control->GetGrouping();
    if (groups.empty())
    {
        for (auto& pin : pins)
        {
            wxCheckBox* inputBox = new wxCheckBox(this, wxNewId(), pin.name);
            inputBox->Connect(
                wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(pnlGPIO_Interface::GPIOValueChangeHandler), nullptr, this);
            gpioSizer->Add(inputBox);
            checkboxGPIOmap[inputBox] = pin.id;
        }
    }
    else
    {
        std::set<uint8_t> grouped_ids;
        for (const GPIO_Group& g : groups)
        {
            wxStaticBoxSizer* box = new wxStaticBoxSizer(new wxStaticBox(this, wxID_ANY, g.title), wxVERTICAL);

            for (const auto id : g.gpio_pins)
            {
                for (size_t i = 0; i < pins.size(); ++i)
                {
                    if (pins[i].id == id)
                    {
                        wxCheckBox* inputBox = new wxCheckBox(this, wxNewId(), pins.at(i).name);
                        inputBox->Connect(wxEVT_COMMAND_CHECKBOX_CLICKED,
                            wxCommandEventHandler(pnlGPIO_Interface::GPIOValueChangeHandler),
                            nullptr,
                            this);
                        box->Add(inputBox);
                        checkboxGPIOmap[inputBox] = id;
                        grouped_ids.insert(id);
                        break;
                    }
                }
            }
            gpioSizer->Add(box);
        }
        wxStaticBoxSizer* ungroupedbox = new wxStaticBoxSizer(new wxStaticBox(this, wxID_ANY, "Ungrouped"), wxVERTICAL);
        auto ungroupedSizer = new wxFlexGridSizer(0, 4, 0, 0);
        ungroupedbox->Add(ungroupedSizer);
        for (auto& pin : pins)
        {
            if (grouped_ids.find(pin.id) != grouped_ids.end())
                continue;

            wxCheckBox* inputBox = new wxCheckBox(this, wxNewId(), pin.name);
            inputBox->Connect(
                wxEVT_COMMAND_CHECKBOX_CLICKED, wxCommandEventHandler(pnlGPIO_Interface::GPIOValueChangeHandler), nullptr, this);
            ungroupedSizer->Add(inputBox);
            checkboxGPIOmap[inputBox] = pin.id;
        }
        groupSizer->Add(ungroupedbox);
    }

    SetSizer(groupSizer);
    groupSizer->Fit(this);
    groupSizer->SetSizeHints(this);
    Layout();

    UpdateGUI();
    return true;
}

pnlGPIO_Interface::~pnlGPIO_Interface()
{
}

void pnlGPIO_Interface::UpdateGUI()
{
    wxWindowUpdateLocker noUpdates(this);
    assert(control);
    OpStatus status = control->ReadAll();
    if (status != OpStatus::Success)
        lime::error("Failed to read GPIO."s);

    for (auto& element : checkboxGPIOmap)
    {
        int value = control->GetValue(element.second);
        element.first->SetValue(value);
    }
}

void pnlGPIO_Interface::OnRefresh(wxCommandEvent& event)
{
    UpdateGUI();
    event.Skip();
}

void pnlGPIO_Interface::OnSave(wxCommandEvent& event)
{
    wxFileDialog dlg(this, _("Open file"), "", "", "Configuratio (*.ini)|*.ini", wxFD_SAVE | wxFD_OVERWRITE_PROMPT);
    if (dlg.ShowModal() == wxID_CANCEL)
        return;

    control->SaveFile(dlg.GetPath().ToStdString());
    event.Skip();
}

void pnlGPIO_Interface::OnLoad(wxCommandEvent& event)
{
    wxFileDialog dlg(this, _("Open file"), "", "", "Configuratio (*.ini)|*.ini", wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dlg.ShowModal() == wxID_CANCEL)
        return;

    control->LoadFile(dlg.GetPath().ToStdString());
    UpdateGUI();
    event.Skip();
}

void pnlGPIO_Interface::GPIOValueChangeHandler(wxCommandEvent& event)
{
    assert(control != nullptr);
    try
    {
        wxCheckBox* inputBox = reinterpret_cast<wxCheckBox*>(event.GetEventObject());
        uint32_t pinid = checkboxGPIOmap.at(inputBox);
        const int value = event.GetInt();
        control->SetValue(pinid, value);
        OpStatus status = control->WriteAll();
        if (status != OpStatus::Success)
            lime::error("Failed to write GPIO."s);
    } catch (std::exception& e)
    {
        lime::error("Control element(ID = "s + std::to_string(event.GetId()) + ") don't have assigned GPIO."s);
        return;
    }
}

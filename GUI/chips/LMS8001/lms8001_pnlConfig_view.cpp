#include "lms8001_pnlConfig_view.h"

#include <wx/button.h>
#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>

#include "chips/LMS8001/LMS8001.h"
#include "dlgTempCalibrate.h"
#include "limesuiteng/ToString.h"

using namespace lime;

lms8001_pnlConfig_view::lms8001_pnlConfig_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS8001Tab(parent, id, pos, size, style)
{
    constexpr int GPIO_COUNT = 9;
    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);

    // GPIO: a column of check boxes per pad control, with an optional legend of the values below
    wxStaticBoxSizer* gpioSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "GPIO");
    wxWindow* gpioBox = gpioSizer->GetStaticBox();
    auto addGpioColumn = [&](const wxString& title, const std::string& paramPrefix, const wxString& legend) {
        wxStaticBoxSizer* columnSizer = new wxStaticBoxSizer(wxVERTICAL, gpioBox, title);
        for (int gpio = 0; gpio < GPIO_COUNT; ++gpio)
        {
            AddCheckBox(columnSizer->GetStaticBox(),
                columnSizer,
                Param(paramPrefix + std::to_string(gpio)),
                wxString::Format("GPIO %i", gpio));
        }
        if (!legend.empty())
            AddLabel(columnSizer->GetStaticBox(), columnSizer, legend);
        gpioSizer->Add(columnSizer, 1, wxEXPAND | wxALL, 2);
    };

    addGpioColumn("Value OUT", "GPIO_OUT_SPI_", wxEmptyString);

    const wxArrayString gpioSources = MakeChoices({ "from SPI", "PLL_LOCK", "VTUNE_LOW", "VTUNE_HIGH", "Fast lock active" });
    wxStaticBoxSizer* sourceSizer = new wxStaticBoxSizer(wxVERTICAL, gpioBox, "Source select");
    wxFlexGridSizer* sourceGrid = new wxFlexGridSizer(0, 2, 0, 0);
    for (int gpio = 0; gpio < GPIO_COUNT; ++gpio)
    {
        AddComboBox(sourceSizer->GetStaticBox(),
            sourceGrid,
            Param("GPIO" + std::to_string(gpio) + "_SEL"),
            gpioSources,
            wxString::Format("GPIO %i", gpio));
    }
    sourceSizer->Add(sourceGrid, 0, wxEXPAND);
    gpioSizer->Add(sourceSizer, 0, wxEXPAND | wxALL, 2);

    addGpioColumn("Value IN", "GPIO_IN_", wxEmptyString);
    addGpioColumn("Pull-up", "GPIO_PE_", wxEmptyString);
    addGpioColumn("Driver strength", "GPIO_DS_", "0 - 4 mA\n1 - 8 mA");
    addGpioColumn("Input/Output", "GPIO_InO_", "0 - Out\n1 - In");
    mainSizer->Add(gpioSizer, 0, wxEXPAND | wxALL, 2);

    wxFlexGridSizer* bottomSizer = new wxFlexGridSizer(0, 3, 0, 0);
    bottomSizer->AddGrowableCol(2);

    // SPI pads and mode
    wxStaticBoxSizer* spiSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "SPI");
    wxWindow* spiBox = spiSizer->GetStaticBox();
    const wxArrayString driverStrengths = MakeChoices({ "4 mA", "8 mA" });
    wxStaticBoxSizer* spiStrengthSizer = new wxStaticBoxSizer(wxVERTICAL, spiBox, "Driver strength");
    AddRadioBox(spiStrengthSizer->GetStaticBox(), spiStrengthSizer, SPI_SDIO_DS, "SDIO pad", driverStrengths);
    AddRadioBox(spiStrengthSizer->GetStaticBox(), spiStrengthSizer, SPI_SDO_DS, "SDO pad", driverStrengths);
    spiSizer->Add(spiStrengthSizer, 0, wxEXPAND | wxALL, 2);

    wxBoxSizer* spiRightSizer = new wxBoxSizer(wxVERTICAL);
    wxStaticBoxSizer* spiPullUpSizer = new wxStaticBoxSizer(wxVERTICAL, spiBox, "Pull-up");
    AddCheckBox(spiPullUpSizer->GetStaticBox(), spiPullUpSizer, SPI_SDIO_PE, "SDIO pad");
    AddCheckBox(spiPullUpSizer->GetStaticBox(), spiPullUpSizer, SPI_SDO_PE, "SDO pad");
    AddCheckBox(spiPullUpSizer->GetStaticBox(), spiPullUpSizer, SPI_SCLK_PE, "SCLK pad");
    AddCheckBox(spiPullUpSizer->GetStaticBox(), spiPullUpSizer, SPI_SEN_PE, "SEN pad");
    spiRightSizer->Add(spiPullUpSizer, 0, wxEXPAND | wxALL, 2);
    AddRadioBox(spiBox, spiRightSizer, SPIMODE, "SPI Mode", MakeChoices({ "3 wire", "4 wire" }), 2);
    spiSizer->Add(spiRightSizer, 0, wxEXPAND);
    bottomSizer->Add(spiSizer, 0, wxEXPAND | wxALL, 2);

    // Temperature sensor
    wxStaticBoxSizer* tempSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Temp. Sensor");
    wxWindow* tempBox = tempSizer->GetStaticBox();
    wxStaticBoxSizer* tempControlSizer = new wxStaticBoxSizer(wxHORIZONTAL, tempBox, "Control");
    AddCheckBox(tempControlSizer->GetStaticBox(), tempControlSizer, TEMP_SENS_EN, "Enable");
    AddCheckBox(tempControlSizer->GetStaticBox(), tempControlSizer, TEMP_SENS_CLKEN, "Clock enable");
    AddCheckBox(tempControlSizer->GetStaticBox(), tempControlSizer, TEMP_START_CONV, "Start");
    tempSizer->Add(tempControlSizer, 0, wxEXPAND | wxALL, 2);

    wxBoxSizer* tempReadSizer = new wxBoxSizer(wxHORIZONTAL);
    wxFlexGridSizer* tempValueGrid = new wxFlexGridSizer(0, 2, 0, 0);
    txtTemperatureCode = AddValueText(tempBox, tempValueGrid, TEMP_READ, "Value:");
    AddLabel(tempBox, tempValueGrid, wxT("T [°C]:"));
    txtTemperature = new wxStaticText(tempBox, wxID_ANY, "?");
    tempValueGrid->Add(txtTemperature, 0, wxALL, 2);
    tempReadSizer->Add(tempValueGrid, 1, wxEXPAND);

    wxBoxSizer* tempButtonSizer = new wxBoxSizer(wxVERTICAL);
    wxButton* btnMeasure = new wxButton(tempBox, wxID_ANY, "Measure");
    btnMeasure->Bind(wxEVT_BUTTON, &lms8001_pnlConfig_view::OnMeasureTemperature, this);
    tempButtonSizer->Add(btnMeasure, 0, wxALL, 2);
    wxButton* btnCalibrate = new wxButton(tempBox, wxID_ANY, "Calibrate");
    btnCalibrate->Bind(wxEVT_BUTTON, &lms8001_pnlConfig_view::OnCalibrateTemperature, this);
    tempButtonSizer->Add(btnCalibrate, 0, wxALL, 2);
    tempReadSizer->Add(tempButtonSizer, 0);
    tempSizer->Add(tempReadSizer, 0, wxEXPAND | wxALL, 2);
    bottomSizer->Add(tempSizer, 0, wxEXPAND | wxALL, 2);

    // Chip info
    wxStaticBoxSizer* infoSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Chip Info");
    wxFlexGridSizer* infoGrid = new wxFlexGridSizer(0, 2, 0, 0);
    AddValueText(infoSizer->GetStaticBox(), infoGrid, VER, "Version:");
    AddValueText(infoSizer->GetStaticBox(), infoGrid, REV, "Revision:");
    AddValueText(infoSizer->GetStaticBox(), infoGrid, MASK, "Mask:");
    infoSizer->Add(infoGrid, 0, wxEXPAND);
    bottomSizer->Add(infoSizer, 1, wxEXPAND | wxALL, 2);

    mainSizer->Add(bottomSizer, 0, wxEXPAND);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms8001_pnlConfig_view::UpdateGUI()
{
    ILMS8001Tab::UpdateGUI();
    UpdateTemperature();
}

void lms8001_pnlConfig_view::UpdateTemperature()
{
    if (chip == nullptr)
        return;
    long code = 0;
    if (txtTemperatureCode->GetLabel().ToLong(&code))
        txtTemperature->SetLabel(wxString::Format("%.1f", chip->TemperatureFromCode(code)));
}

void lms8001_pnlConfig_view::OnMeasureTemperature(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    uint16_t code = 0;
    OpStatus status = chip->MeasureTemperatureCode(code);
    if (status != OpStatus::Success)
    {
        wxMessageBox(wxString::Format("Temperature measurement: %s", wxString(ToString(status))), "Warning");
        return;
    }
    txtTemperatureCode->SetLabel(wxString::Format("%i", code));
    UpdateTemperature();
}

void lms8001_pnlConfig_view::OnCalibrateTemperature(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    lms8_dlgTempCalibrate dialog(this, chip);
    dialog.ShowModal();
    UpdateTemperature();
}

#include "lms7002_pnlR3.h"

#include <algorithm>
#include <cstdlib>

#include <wx/msgdlg.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/wupdlock.h>

#include "numericSlider.h"
#include "chips/LMS7002M/LMS7002MCSR_Data.h"
#include "limesuiteng/LMS7002M.h"

using namespace lime;

namespace {
constexpr uint16_t analogDCWriteStrobe = 0x8000;
constexpr uint16_t analogDCReadStrobe = 0x4000;

wxString ParamName(LMS7002MCSR param)
{
    return GetRegister(param).name;
}
} // namespace

lms7002_pnlR3_view::lms7002_pnlR3_view(wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 1, 5, 5);

    wxStaticBoxSizer* dcCalibrationSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "DC calibration");
    wxWindow* dcBox = dcCalibrationSizer->GetStaticBox();

    wxBoxSizer* powerDownSizer = new wxBoxSizer(wxVERTICAL);
    for (LMS7002MCSR param : { LMS7002MCSR::PD_DCDAC_RXB,
             LMS7002MCSR::PD_DCDAC_RXA,
             LMS7002MCSR::PD_DCDAC_TXB,
             LMS7002MCSR::PD_DCDAC_TXA,
             LMS7002MCSR::PD_DCCMP_RXB,
             LMS7002MCSR::PD_DCCMP_RXA,
             LMS7002MCSR::PD_DCCMP_TXB,
             LMS7002MCSR::PD_DCCMP_TXA })
        AddCheckBox(dcBox, powerDownSizer, param, ParamName(param));
    dcCalibrationSizer->Add(powerDownSizer, 0, wxEXPAND, 5);

    struct DCChannel {
        const char* name;
        LMS7002MCSR value;
        LMS7002MCSR start;
        LMS7002MCSR comparatorInvert;
        LMS7002MCSR comparatorStatus;
        LMS7002MCSR calibrationStatus;
    };
    const DCChannel dcChannels[] = {
        { "RXBQ",
            LMS7002MCSR::DC_RXBQ,
            LMS7002MCSR::DCCAL_START_RXBQ,
            LMS7002MCSR::DCCAL_CMPCFG_RXBQ,
            LMS7002MCSR::DCCAL_CMPSTATUS_RXBQ,
            LMS7002MCSR::DCCAL_CALSTATUS_RXBQ },
        { "RXBI",
            LMS7002MCSR::DC_RXBI,
            LMS7002MCSR::DCCAL_START_RXBI,
            LMS7002MCSR::DCCAL_CMPCFG_RXBI,
            LMS7002MCSR::DCCAL_CMPSTATUS_RXBI,
            LMS7002MCSR::DCCAL_CALSTATUS_RXBI },
        { "RXAQ",
            LMS7002MCSR::DC_RXAQ,
            LMS7002MCSR::DCCAL_START_RXAQ,
            LMS7002MCSR::DCCAL_CMPCFG_RXAQ,
            LMS7002MCSR::DCCAL_CMPSTATUS_RXAQ,
            LMS7002MCSR::DCCAL_CALSTATUS_RXAQ },
        { "RXAI",
            LMS7002MCSR::DC_RXAI,
            LMS7002MCSR::DCCAL_START_RXAI,
            LMS7002MCSR::DCCAL_CMPCFG_RXAI,
            LMS7002MCSR::DCCAL_CMPSTATUS_RXAI,
            LMS7002MCSR::DCCAL_CALSTATUS_RXAI },
        { "TXBQ",
            LMS7002MCSR::DC_TXBQ,
            LMS7002MCSR::DCCAL_START_TXBQ,
            LMS7002MCSR::DCCAL_CMPCFG_TXBQ,
            LMS7002MCSR::DCCAL_CMPSTATUS_TXBQ,
            LMS7002MCSR::DCCAL_CALSTATUS_TXBQ },
        { "TXBI",
            LMS7002MCSR::DC_TXBI,
            LMS7002MCSR::DCCAL_START_TXBI,
            LMS7002MCSR::DCCAL_CMPCFG_TXBI,
            LMS7002MCSR::DCCAL_CMPSTATUS_TXBI,
            LMS7002MCSR::DCCAL_CALSTATUS_TXBI },
        { "TXAQ",
            LMS7002MCSR::DC_TXAQ,
            LMS7002MCSR::DCCAL_START_TXAQ,
            LMS7002MCSR::DCCAL_CMPCFG_TXAQ,
            LMS7002MCSR::DCCAL_CMPSTATUS_TXAQ,
            LMS7002MCSR::DCCAL_CALSTATUS_TXAQ },
        { "TXAI",
            LMS7002MCSR::DC_TXAI,
            LMS7002MCSR::DCCAL_START_TXAI,
            LMS7002MCSR::DCCAL_CMPCFG_TXAI,
            LMS7002MCSR::DCCAL_CMPSTATUS_TXAI,
            LMS7002MCSR::DCCAL_CALSTATUS_TXAI },
    };

    // The analog DC offsets: sign and magnitude, 6 bits of magnitude for Rx, 10 for Tx
    wxFlexGridSizer* dcValueGrid = new wxFlexGridSizer(0, 2, 0, 0);
    for (const DCChannel& channel : dcChannels)
    {
        AddButton(dcBox, dcValueGrid, "Read", &lms7002_pnlR3_view::OnRead);
        const LMS7002MCSR_Data::CSRegister& reg = GetRegister(channel.value);
        const uint8_t magnitudeBits = reg.msb - reg.lsb;
        const int limit = (1 << magnitudeBits) - 1;
        NumericSlider* slider =
            new NumericSlider(dcBox, wxID_ANY, wxEmptyString, wxDefaultPosition, wxDefaultSize, wxSP_ARROW_KEYS, -limit, limit, 0);
        slider->SetToolTip(wxString::Format("0x%.4X[%i:%i] %s", reg.address, reg.msb, reg.lsb, reg.name));
        slider->Bind(wxEVT_SPINCTRL, &lms7002_pnlR3_view::OnWriteAnalogDC, this);
        dcValueGrid->Add(slider, 1, wxEXPAND, 5);
        mAnalogDCControls.push_back({ slider, reg.address, magnitudeBits });
    }
    dcCalibrationSizer->Add(dcValueGrid, 0, 0, 5);

    wxFlexGridSizer* dcStatusGrid = new wxFlexGridSizer(0, 5, 0, 5);
    for (const char* title : { "Name:", "START:", "CMP invert:", "CMP:", "Status:" })
        AddLabel(dcBox, dcStatusGrid, title);
    for (const DCChannel& channel : dcChannels)
    {
        AddLabel(dcBox, dcStatusGrid, channel.name);
        AddCheckBox(dcBox, dcStatusGrid, channel.start, wxEmptyString);
        AddCheckBox(dcBox, dcStatusGrid, channel.comparatorInvert, wxEmptyString);
        AddValueText(dcBox, dcStatusGrid, channel.comparatorStatus, wxEmptyString);
        AddValueText(dcBox, dcStatusGrid, channel.calibrationStatus, wxEmptyString);
    }
    for (int i = 0; i < 4; ++i)
        dcStatusGrid->AddSpacer(0);
    AddButton(dcBox, dcStatusGrid, "Read", &lms7002_pnlR3_view::OnRead);
    dcCalibrationSizer->Add(dcStatusGrid, 0, wxLEFT, 5);

    wxFlexGridSizer* dcSettingsGrid = new wxFlexGridSizer(0, 2, 0, 5);
    for (LMS7002MCSR param : { LMS7002MCSR::DC_RXCDIV,
             LMS7002MCSR::DC_TXCDIV,
             LMS7002MCSR::HYSCMP_RXB,
             LMS7002MCSR::HYSCMP_RXA,
             LMS7002MCSR::HYSCMP_TXB,
             LMS7002MCSR::HYSCMP_TXA })
        AddSlider(dcBox, dcSettingsGrid, param, ParamName(param));
    dcCalibrationSizer->Add(dcSettingsGrid, 0, wxLEFT | wxEXPAND, 5);
    mainSizer->Add(dcCalibrationSizer, 1, wxEXPAND, 5);

    wxFlexGridSizer* rssiRow = new wxFlexGridSizer(0, 4, 0, 5);
    wxStaticBoxSizer* rssiSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "RSSI, PDET, TEMP");
    wxWindow* rssiBox = rssiSizer->GetStaticBox();
    wxFlexGridSizer* rssiGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddCheckBox(rssiBox, rssiGrid, LMS7002MCSR::RSSI_PD, "Power down modules");
    AddCheckBox(rssiBox, rssiGrid, LMS7002MCSR::RSSI_RSSIMODE, "Manual operation mode");
    AddSlider(rssiBox, rssiGrid, LMS7002MCSR::DAC_CLKDIV, "DAC_CLKDIV");
    AddSlider(rssiBox, rssiGrid, LMS7002MCSR::RSSI_BIAS, "Reference bias current to test ADC");
    AddSlider(rssiBox, rssiGrid, LMS7002MCSR::RSSI_HYSCMP, "HYSCMP");
    AddSlider(rssiBox, rssiGrid, LMS7002MCSR::RSSI_DAC_VAL, "DAC_VAL");
    AddValueText(rssiBox, rssiGrid, LMS7002MCSR::RSSI_PDET2_VAL, "PDET2_VAL");
    AddValueText(rssiBox, rssiGrid, LMS7002MCSR::RSSI_PDET1_VAL, "PDET1_VAL");
    AddValueText(rssiBox, rssiGrid, LMS7002MCSR::RSSI_RSSI2_VAL, "RSSI2_VAL");
    AddValueText(rssiBox, rssiGrid, LMS7002MCSR::RSSI_RSSI1_VAL, "RSSI1_VAL");
    AddValueText(rssiBox, rssiGrid, LMS7002MCSR::RSSI_TREF_VAL, "TREF_VAL");
    AddValueText(rssiBox, rssiGrid, LMS7002MCSR::RSSI_TVPTAT_VAL, "TVPTAT_VAL");
    rssiSizer->Add(rssiGrid);

    struct {
        LMS7002MCSR invert;
        LMS7002MCSR status;
    } const adcComparators[] = {
        { LMS7002MCSR::INTADC_CMPCFG_TEMPREF, LMS7002MCSR::INTADC_CMPSTATUS_TEMPREF },
        { LMS7002MCSR::INTADC_CMPCFG_TEMPVPTAT, LMS7002MCSR::INTADC_CMPSTATUS_TEMPVPTAT },
        { LMS7002MCSR::INTADC_CMPCFG_RSSI2, LMS7002MCSR::INTADC_CMPSTATUS_RSSI2 },
        { LMS7002MCSR::INTADC_CMPCFG_RSSI1, LMS7002MCSR::INTADC_CMPSTATUS_RSSI1 },
        { LMS7002MCSR::INTADC_CMPCFG_PDET2, LMS7002MCSR::INTADC_CMPSTATUS_PDET2 },
        { LMS7002MCSR::INTADC_CMPCFG_PDET1, LMS7002MCSR::INTADC_CMPSTATUS_PDET1 },
    };
    wxFlexGridSizer* comparatorGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddLabel(rssiBox, comparatorGrid, "Invert:");
    AddLabel(rssiBox, comparatorGrid, "CMP:");
    for (const auto& comparator : adcComparators)
    {
        AddCheckBox(rssiBox, comparatorGrid, comparator.invert, ParamName(comparator.invert));
        AddValueText(rssiBox, comparatorGrid, comparator.status, wxEmptyString);
    }
    comparatorGrid->AddSpacer(0);
    AddButton(rssiBox, comparatorGrid, "Read", &lms7002_pnlR3_view::OnRead);
    rssiSizer->Add(comparatorGrid, 0, wxLEFT, 5);
    rssiRow->Add(rssiSizer);

    wxStaticBoxSizer* rssiDCSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "RSSI DC Calibration");
    wxWindow* rssiDCBox = rssiDCSizer->GetStaticBox();
    wxFlexGridSizer* rssiDCGrid = new wxFlexGridSizer(0, 2, 0, 5);
    rssiDCGrid->AddSpacer(0);
    AddCheckBox(rssiDCBox, rssiDCGrid, LMS7002MCSR::RSSIDC_PD, "Power down modules");
    AddSlider(rssiDCBox, rssiDCGrid, LMS7002MCSR::RSSIDC_HYSCMP, "HYSCMP");
    AddSlider(rssiDCBox, rssiDCGrid, LMS7002MCSR::RSSIDC_DCO2, "DCO2");
    AddSlider(rssiDCBox, rssiDCGrid, LMS7002MCSR::RSSIDC_DCO1, "DCO1");
    AddComboBox(rssiDCBox,
        rssiDCGrid,
        LMS7002MCSR::RSSIDC_RSEL,
        MakeChoices(32,
            [](int i) {
                // 50 mV steps from 800 mV, then 21.5 mV steps, then 10 mV steps
                double millivolts = 800 - 50 * std::min(i, 4);
                if (i > 4)
                    millivolts -= 21.5 * (std::min(i, 12) - 4);
                if (i > 12)
                    millivolts -= 10 * (i - 12);
                return wxString::Format("%.1f mV", millivolts);
            }),
        "RSEL:");
    AddValueText(rssiDCBox, rssiDCGrid, LMS7002MCSR::RSSIDC_CMPSTATUS, "CMPSTATUS");
    AddButton(rssiDCBox, rssiDCGrid, "Calibrate Analog RSSI", &lms7002_pnlR3_view::OnCalibrateAnalogRSSI);
    rssiDCSizer->Add(rssiDCGrid);
    rssiRow->Add(rssiDCSizer);
    mainSizer->Add(rssiRow);

    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlR3_view::Initialize(LMS7002M* pControl)
{
    ILMS7002MTab::Initialize(pControl);
    if (pControl == nullptr)
        return;
    Enable(ReadParam(LMS7002MCSR::MASK));
}

void lms7002_pnlR3_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    ILMS7002MTab::UpdateGUI();
    for (const AnalogDCControl& control : mAnalogDCControls)
        control.slider->SetValue(ReadAnalogDC(control));
}

int lms7002_pnlR3_view::ReadAnalogDC(const AnalogDCControl& control)
{
    // the read strobe loads the value into the register
    chip->SPI_write(control.address, 0);
    chip->SPI_write(control.address, analogDCReadStrobe);
    const uint16_t value = chip->SPI_read(control.address, true);
    chip->SPI_write(control.address, value & ~(analogDCWriteStrobe | analogDCReadStrobe));
    const uint16_t signBit = 1 << control.magnitudeBits;
    const int magnitude = value & (signBit - 1);
    return value & signBit ? -magnitude : magnitude;
}

void lms7002_pnlR3_view::OnWriteAnalogDC(wxCommandEvent& event)
{
    if (chip == nullptr)
        return;
    for (const AnalogDCControl& control : mAnalogDCControls)
    {
        if (control.slider != event.GetEventObject())
            continue;
        const uint16_t signBit = 1 << control.magnitudeBits;
        const uint16_t magnitudeMask = signBit - 1;
        uint16_t value = chip->SPI_read(control.address, true) & ~(2 * signBit - 1);
        int offset = event.GetInt();
        if (offset < 0)
        {
            // negative values are written as an offset from the most negative value, like the chip calibrations do
            --offset;
            value |= signBit;
        }
        value |= std::abs(offset + signBit) & magnitudeMask;
        chip->SPI_write(control.address, value & ~analogDCWriteStrobe);
        chip->SPI_write(control.address, value | analogDCWriteStrobe);
        chip->SPI_write(control.address, value & ~analogDCWriteStrobe);
        return;
    }
}

void lms7002_pnlR3_view::OnRead(wxCommandEvent& event)
{
    UpdateGUI();
}

void lms7002_pnlR3_view::OnCalibrateAnalogRSSI(wxCommandEvent& event)
{
    if (chip->CalibrateAnalogRSSI_DC_Offset() != OpStatus::Success)
        wxMessageBox(_("Analog RSSI DC calibration failed."));
    UpdateGUI();
}

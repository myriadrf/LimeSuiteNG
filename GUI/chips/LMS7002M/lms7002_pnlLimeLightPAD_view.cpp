#include "lms7002_pnlLimeLightPAD_view.h"

#include <wx/checkbox.h>
#include <wx/notebook.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/wupdlock.h>

using namespace lime;

lms7002_pnlLimeLightPAD_view::lms7002_pnlLimeLightPAD_view(
    wxWindow* parent, wxWindowID id, const wxPoint& pos, const wxSize& size, long style)
    : ILMS7002MTab(parent, id, pos, size, style)
{
    wxNotebook* notebook = new wxNotebook(this, wxID_ANY);

    // Modes page
    wxPanel* modesPage = new wxPanel(notebook, wxID_ANY);
    wxFlexGridSizer* modesSizer = new wxFlexGridSizer(0, 3, 5, 5);

    wxFlexGridSizer* padSizer = new wxFlexGridSizer(0, 1, 5, 0);
    struct {
        LMS7002MCSR param;
        const char* label;
    } const pullUps[] = {
        { LMS7002MCSR::SDA_PE, "SDA pad" },
        { LMS7002MCSR::SCL_PE, "SCL pad" },
        { LMS7002MCSR::RX_CLK_PE, "RX_CLK pad" },
        { LMS7002MCSR::SDIO_PE, "SDIO pad" },
        { LMS7002MCSR::SDO_PE, "SDO pad" },
        { LMS7002MCSR::TX_CLK_PE, "TX_CLK pad" },
        { LMS7002MCSR::SEN_PE, "SEN pad" },
        { LMS7002MCSR::DIQ1_PE, "DIQ1 pad" },
        { LMS7002MCSR::TXNRX1_PE, "TXNRX1 pad" },
        { LMS7002MCSR::SCLK_PE, "CLK pad" },
        { LMS7002MCSR::DIQ2_PE, "DIQ2 pad" },
        { LMS7002MCSR::TXNRX2_PE, "TXNRX2 pad" },
        { LMS7002MCSR::IQ_SEL_EN_1_PE, "IQ_SEL_EN_1 pad" },
        { LMS7002MCSR::FCLK1_PE, "FCLK1 pad" },
        { LMS7002MCSR::MCLK1_PE, "MCLK1 pad" },
        { LMS7002MCSR::IQ_SEL_EN_2_PE, "IQ_SEL_EN_2 pad" },
        { LMS7002MCSR::FCLK2_PE, "FCLK2 pad" },
        { LMS7002MCSR::MCLK2_PE, "MCLK2 pad" },
    };
    wxStaticBoxSizer* pullUpSizer = new wxStaticBoxSizer(wxVERTICAL, modesPage, "Engage pull up control");
    wxFlexGridSizer* pullUpGrid = new wxFlexGridSizer(0, 3, 0, 0);
    for (const auto& pullUp : pullUps)
        AddCheckBox(pullUpSizer->GetStaticBox(), pullUpGrid, pullUp.param, pullUp.label);
    pullUpSizer->Add(pullUpGrid, 0, wxEXPAND, 0);
    padSizer->Add(pullUpSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* resetSizer = new wxStaticBoxSizer(wxVERTICAL, modesPage, "Reset signals");
    wxWindow* resetBox = resetSizer->GetStaticBox();
    wxFlexGridSizer* fifoResetGrid = new wxFlexGridSizer(0, 2, 5, 5);
    AddCheckBox(resetBox, fifoResetGrid, LMS7002MCSR::SRST_RXFIFO, "Rx FIFO soft reset");
    AddCheckBox(resetBox, fifoResetGrid, LMS7002MCSR::SRST_TXFIFO, "Tx FIFO soft reset");
    resetSizer->Add(fifoResetGrid, 0, wxEXPAND, 0);
    wxFlexGridSizer* channelResetGrid = new wxFlexGridSizer(0, 2, 5, 5);
    const auto addChannelResets = [&](const wxString& title, LMS7002MCSR txA, LMS7002MCSR txB, LMS7002MCSR rxA, LMS7002MCSR rxB) {
        wxStaticBoxSizer* sizer = new wxStaticBoxSizer(wxVERTICAL, resetBox, title);
        AddCheckBox(sizer->GetStaticBox(), sizer, txA, "Tx MIMO ch. A");
        AddCheckBox(sizer->GetStaticBox(), sizer, txB, "Tx MIMO ch. B");
        AddCheckBox(sizer->GetStaticBox(), sizer, rxA, "Rx MIMO ch. A");
        AddCheckBox(sizer->GetStaticBox(), sizer, rxB, "Rx MIMO ch. B");
        channelResetGrid->Add(sizer, 0, wxEXPAND, 0);
    };
    addChannelResets(
        "Logic registers", LMS7002MCSR::LRST_TX_A, LMS7002MCSR::LRST_TX_B, LMS7002MCSR::LRST_RX_A, LMS7002MCSR::LRST_RX_B);
    addChannelResets(
        "Configuration memory", LMS7002MCSR::MRST_TX_A, LMS7002MCSR::MRST_TX_B, LMS7002MCSR::MRST_RX_A, LMS7002MCSR::MRST_RX_B);
    resetSizer->Add(channelResetGrid, 0, wxEXPAND, 0);
    padSizer->Add(resetSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* powerSizer = new wxStaticBoxSizer(wxVERTICAL, modesPage, "Power Control");
    wxWindow* powerBox = powerSizer->GetStaticBox();
    wxFlexGridSizer* powerGrid = new wxFlexGridSizer(0, 2, 0, 0);
    AddCheckBox(powerBox, powerGrid, LMS7002MCSR::RXEN_A, "Enable Rx MIMO ch. A");
    AddCheckBox(powerBox, powerGrid, LMS7002MCSR::TXEN_A, "Enable Tx MIMO ch. A");
    AddCheckBox(powerBox, powerGrid, LMS7002MCSR::RXEN_B, "Enable Rx MIMO ch. B");
    AddCheckBox(powerBox, powerGrid, LMS7002MCSR::TXEN_B, "Enable Tx MIMO ch. B");
    powerSizer->Add(powerGrid, 0, wxEXPAND, 0);
    padSizer->Add(powerSizer, 0, wxEXPAND, 0);
    AddCheckBox(modesPage, padSizer, LMS7002MCSR::MIMO_SISO, "Disable MIMO channel B");
    modesSizer->Add(padSizer, 0, wxEXPAND, 0);

    wxFlexGridSizer* limeLightSizer = new wxFlexGridSizer(0, 1, 5, 5);
    limeLightSizer->AddGrowableCol(0);
    wxStaticBoxSizer* modeSizer = new wxStaticBoxSizer(wxVERTICAL, modesPage, "LimeLight modes");
    wxWindow* modeBox = modeSizer->GetStaticBox();
    wxFlexGridSizer* modeGrid = new wxFlexGridSizer(0, 2, 0, 5);
    modeGrid->AddGrowableCol(0);
    modeGrid->AddGrowableCol(1);
    AddCheckBox(modeBox, modeGrid, LMS7002MCSR::MOD_EN, "Enable LimeLight interface");
    modeGrid->AddSpacer(0);
    AddRadioBox(modeBox, modeGrid, LMS7002MCSR::LML1_FIDM, "Frame start for Port 1", MakeChoices({ "0", "1" }), 2);
    AddRadioBox(modeBox, modeGrid, LMS7002MCSR::LML2_FIDM, "Frame start for Port 2", MakeChoices({ "0", "1" }), 2);
    AddRadioBox(modeBox, modeGrid, LMS7002MCSR::LML1_MODE, "LimeLight port 1 mode", MakeChoices({ "TRXIQ", "JESD207" }), 2);
    AddRadioBox(modeBox, modeGrid, LMS7002MCSR::LML2_MODE, "LimeLight port 2 mode", MakeChoices({ "TRXIQ", "JESD207" }), 2);
    AddRadioBox(modeBox, modeGrid, LMS7002MCSR::LML1_TXNRXIQ, "Port 1 mode selection", MakeChoices({ "RXIQ", "TXIQ" }), 2);
    AddRadioBox(modeBox, modeGrid, LMS7002MCSR::LML2_TXNRXIQ, "Port 2 mode selection", MakeChoices({ "RXIQ", "TXIQ" }), 2);
    mMaskRevision1Controls.push_back(AddCheckBox(modeBox, modeGrid, LMS7002MCSR::LML1_TRXIQPULSE, "LML1 TRXIQPULSE mode"));
    mMaskRevision1Controls.push_back(AddCheckBox(modeBox, modeGrid, LMS7002MCSR::LML2_TRXIQPULSE, "LML2 TRXIQPULSE mode"));
    mMaskRevision1Controls.push_back(AddCheckBox(modeBox, modeGrid, LMS7002MCSR::LML1_SISODDR, "LML1 SISODDR mode"));
    mMaskRevision1Controls.push_back(AddCheckBox(modeBox, modeGrid, LMS7002MCSR::LML2_SISODDR, "LML2 SISODDR mode"));
    modeSizer->Add(modeGrid, 0, wxEXPAND, 0);
    limeLightSizer->Add(modeSizer, 0, wxEXPAND, 0);

    struct {
        LMS7002MCSR param;
        const char* label;
    } const driverStrengths[] = {
        { LMS7002MCSR::SDA_DS, "SDA pad" },
        { LMS7002MCSR::SCL_DS, "SCL pad" },
        { LMS7002MCSR::SDIO_DS, "SDIO pad" },
        { LMS7002MCSR::DIQ2_DS, "DIQ2 pad" },
        { LMS7002MCSR::DIQ1_DS, "DIQ1 pad" },
    };
    wxStaticBoxSizer* driverStrengthSizer = new wxStaticBoxSizer(wxVERTICAL, modesPage, "Driver strength");
    wxFlexGridSizer* driverStrengthGrid = new wxFlexGridSizer(0, 5, 5, 5);
    for (const auto& driverStrength : driverStrengths)
        mDriverStrengthBoxes.push_back(AddRadioBox(driverStrengthSizer->GetStaticBox(),
            driverStrengthGrid,
            driverStrength.param,
            driverStrength.label,
            MakeChoices({ "4 mA", "8 mA" })));
    driverStrengthSizer->Add(driverStrengthGrid, 0, wxEXPAND, 0);
    limeLightSizer->Add(driverStrengthSizer, 0, wxEXPAND, 0);
    modesSizer->Add(limeLightSizer, 0, wxEXPAND, 0);

    wxFlexGridSizer* muxSizer = new wxFlexGridSizer(0, 1, 5, 5);
    AddRadioBox(modesPage, muxSizer, LMS7002MCSR::RX_MUX, "RxFIFO source", MakeChoices({ "RxTSP", "TxFIFO", "LFSR" }));
    AddRadioBox(modesPage, muxSizer, LMS7002MCSR::TX_MUX, "Data transmit port", MakeChoices({ "Port1", "Port2", "RxTSP" }));
    AddRadioBox(modesPage, muxSizer, LMS7002MCSR::SPIMODE, "SPI mode", MakeChoices({ "3 wire mode", "4 wire mode" }));
    wxFlexGridSizer* versionGrid = new wxFlexGridSizer(0, 6, 5, 5);
    AddLabel(modesPage, versionGrid, "Ver:");
    lblVER = AddLabel(modesPage, versionGrid, "???");
    AddLabel(modesPage, versionGrid, "Rev:");
    lblREV = AddLabel(modesPage, versionGrid, "???");
    AddLabel(modesPage, versionGrid, "Mask:");
    lblMASK = AddLabel(modesPage, versionGrid, "???");
    muxSizer->Add(versionGrid, 0, 0, 0);
    AddButton(modesPage, muxSizer, "Read", &lms7002_pnlLimeLightPAD_view::OnReadVerRevMask);
    modesSizer->Add(muxSizer, 0, 0, 0);
    modesPage->SetSizerAndFit(modesSizer);
    notebook->AddPage(modesPage, "Modes", true);

    // Sample position && Clock page
    wxPanel* clockPage = new wxPanel(notebook, wxID_ANY);
    wxFlexGridSizer* clockPageSizer = new wxFlexGridSizer(0, 1, 5, 5);
    wxFlexGridSizer* clockRow = new wxFlexGridSizer(0, 3, 5, 5);

    wxFlexGridSizer* sampleSizer = new wxFlexGridSizer(0, 2, 5, 5);
    wxStaticBoxSizer* sampleSourceSizer = new wxStaticBoxSizer(wxVERTICAL, clockPage, "Sample source");
    wxStaticBoxSizer* samplePositionSizer = new wxStaticBoxSizer(wxVERTICAL, clockPage, "Sample positions");
    const wxArrayString samples = MakeChoices({ "AI", "AQ", "BI", "BQ" });
    const wxArrayString positions = MakeChoices({ "position 0", "position 1", "position 2", "position 3" });
    struct PortSamples {
        const char* port;
        LMS7002MCSR sources[4]; // positions 3 to 0
        LMS7002MCSR positions[4]; // BQ, BI, AQ, AI
    } const ports[] = {
        { "Port 1",
            { LMS7002MCSR::LML1_S3S, LMS7002MCSR::LML1_S2S, LMS7002MCSR::LML1_S1S, LMS7002MCSR::LML1_S0S },
            { LMS7002MCSR::LML1_BQP, LMS7002MCSR::LML1_BIP, LMS7002MCSR::LML1_AQP, LMS7002MCSR::LML1_AIP } },
        { "Port 2",
            { LMS7002MCSR::LML2_S3S, LMS7002MCSR::LML2_S2S, LMS7002MCSR::LML2_S1S, LMS7002MCSR::LML2_S0S },
            { LMS7002MCSR::LML2_BQP, LMS7002MCSR::LML2_BIP, LMS7002MCSR::LML2_AQP, LMS7002MCSR::LML2_AIP } },
    };
    const char* const sampleNames[] = { "BQ", "BI", "AQ", "AI" };
    for (const PortSamples& port : ports)
    {
        wxStaticBoxSizer* sourceSizer =
            new wxStaticBoxSizer(wxVERTICAL, sampleSourceSizer->GetStaticBox(), wxString::Format("When %s is RF2BB", port.port));
        wxFlexGridSizer* sourceGrid = new wxFlexGridSizer(0, 2, 0, 5);
        sourceGrid->AddGrowableCol(1);
        for (int i = 0; i < 4; ++i)
            AddComboBox(sourceSizer->GetStaticBox(), sourceGrid, port.sources[i], samples, wxString::Format("Position %i", 3 - i));
        sourceSizer->Add(sourceGrid, 0, wxEXPAND, 0);
        sampleSourceSizer->Add(sourceSizer, 0, wxEXPAND, 0);

        wxStaticBoxSizer* positionSizer =
            new wxStaticBoxSizer(wxVERTICAL, samplePositionSizer->GetStaticBox(), wxString::Format("When %s is BB2RF", port.port));
        wxFlexGridSizer* positionGrid = new wxFlexGridSizer(0, 2, 0, 5);
        for (int i = 0; i < 4; ++i)
            AddComboBox(positionSizer->GetStaticBox(),
                positionGrid,
                port.positions[i],
                positions,
                wxString::Format("%s sample position", sampleNames[i]));
        positionSizer->Add(positionGrid, 0, wxEXPAND, 0);
        samplePositionSizer->Add(positionSizer, 0, wxEXPAND, 0);
    }
    sampleSizer->Add(sampleSourceSizer, 0, wxEXPAND, 0);
    sampleSizer->Add(samplePositionSizer, 0, wxEXPAND, 0);
    clockRow->Add(sampleSizer, 0, wxEXPAND, 0);

    wxStaticBoxSizer* clockSizer = new wxStaticBoxSizer(wxVERTICAL, clockPage, "Clock controls");
    wxWindow* clockBox = clockSizer->GetStaticBox();
    wxFlexGridSizer* clockGrid = new wxFlexGridSizer(0, 2, 0, 5);
    AddComboBox(
        clockBox, clockGrid, LMS7002MCSR::TXRDCLK_MUX, MakeChoices({ "FCLK1", "FCLK2", "TxTSPCLK" }), "TX FIFO read clock source");
    AddComboBox(
        clockBox, clockGrid, LMS7002MCSR::TXWRCLK_MUX, MakeChoices({ "FCLK1", "FCLK2", "RxTSPCLK" }), "Tx FIFO write clock source");
    AddComboBox(clockBox,
        clockGrid,
        LMS7002MCSR::RXRDCLK_MUX,
        MakeChoices({ "MCLK1", "MCLK2", "FCLK1", "FCLK2" }),
        "Rx FIFO read clock source");
    AddComboBox(
        clockBox, clockGrid, LMS7002MCSR::RXWRCLK_MUX, MakeChoices({ "FCLK1", "FCLK2", "RxTSPCLK" }), "Rx FIFO write clock source");
    const wxArrayString mclkSources =
        MakeChoices({ "TxTSPCLKA after divider", "RxTSPCLKA after divider", "TxTSPCLKA", "RxTSPCLKA" });
    AddComboBox(clockBox, clockGrid, LMS7002MCSR::MCLK2SRC, mclkSources, "MCLK2 clock source");
    AddComboBox(clockBox, clockGrid, LMS7002MCSR::MCLK1SRC, mclkSources, "MCLK1 clock source");
    AddCheckBox(clockBox, clockGrid, LMS7002MCSR::TXDIVEN, "Enable Tx clock divider");
    AddSpinCtrl(clockBox, clockGrid, LMS7002MCSR::TXTSPCLKA_DIV);
    AddCheckBox(clockBox, clockGrid, LMS7002MCSR::RXDIVEN, "Enable Rx clock divider");
    AddSpinCtrl(clockBox, clockGrid, LMS7002MCSR::RXTSPCLKA_DIV);
    AddCheckBox(clockBox, clockGrid, LMS7002MCSR::FCLK1_INV, "FCLK1 invert");
    AddCheckBox(clockBox, clockGrid, LMS7002MCSR::FCLK2_INV, "FCLK2 invert");
    mMaskRevision1Controls.push_back(AddCheckBox(clockBox, clockGrid, LMS7002MCSR::MCLK1_INV, "MCLK1 invert"));
    mMaskRevision1Controls.push_back(AddCheckBox(clockBox, clockGrid, LMS7002MCSR::MCLK2_INV, "MCLK2 invert"));
    clockSizer->Add(clockGrid, 0, wxEXPAND, 0);
    wxFlexGridSizer* delayGrid = new wxFlexGridSizer(0, 4, 0, 5);
    const wxArrayString delays = MakeChoices({ "No delay", "1x delay", "2x delay", "3x delay" });
    mMaskRevision1Controls.push_back(AddComboBox(clockBox, delayGrid, LMS7002MCSR::FCLK1_DLY, delays, "FCLK1 delay"));
    mMaskRevision1Controls.push_back(AddComboBox(clockBox, delayGrid, LMS7002MCSR::FCLK2_DLY, delays, "FCLK2 delay"));
    mMaskRevision1Controls.push_back(AddComboBox(clockBox, delayGrid, LMS7002MCSR::MCLK1_DLY, delays, "MCLK1 delay"));
    mMaskRevision1Controls.push_back(AddComboBox(clockBox, delayGrid, LMS7002MCSR::MCLK2_DLY, delays, "MCLK2 delay"));
    clockSizer->Add(delayGrid, 0, wxEXPAND, 0);
    clockRow->Add(clockSizer, 0, wxEXPAND, 0);

    wxFlexGridSizer* waitSizer = new wxFlexGridSizer(0, 1, 5, 5);
    struct {
        const char* title;
        LMS7002MCSR driveStop;
        LMS7002MCSR driveStart;
        LMS7002MCSR captureStop;
        LMS7002MCSR captureStart;
    } const waitCycles[] = {
        { "LML1 Clock cycles to wait before",
            LMS7002MCSR::LML1_BB2RF_PST,
            LMS7002MCSR::LML1_BB2RF_PRE,
            LMS7002MCSR::LML1_RF2BB_PST,
            LMS7002MCSR::LML1_RF2BB_PRE },
        { "LML2 Clock cycles to wait before",
            LMS7002MCSR::LML2_BB2RF_PST,
            LMS7002MCSR::LML2_BB2RF_PRE,
            LMS7002MCSR::LML2_RF2BB_PST,
            LMS7002MCSR::LML2_RF2BB_PRE },
    };
    for (const auto& port : waitCycles)
    {
        wxStaticBoxSizer* portSizer = new wxStaticBoxSizer(wxVERTICAL, clockPage, port.title);
        wxWindow* portBox = portSizer->GetStaticBox();
        wxFlexGridSizer* portGrid = new wxFlexGridSizer(0, 2, 0, 5);
        AddSpinCtrl(portBox, portGrid, port.driveStop, "Data drive stop");
        AddSpinCtrl(portBox, portGrid, port.driveStart, "Data drive start");
        AddSpinCtrl(portBox, portGrid, port.captureStop, "Data capture stop");
        AddSpinCtrl(portBox, portGrid, port.captureStart, "Data capture start");
        portSizer->Add(portGrid, 0, wxEXPAND, 0);
        waitSizer->Add(portSizer, 0, wxEXPAND, 0);
    }
    clockRow->Add(waitSizer, 0, wxEXPAND, 0);
    clockPageSizer->Add(clockRow, 0, wxEXPAND, 0);

    wxStaticBoxSizer* directionSizer = new wxStaticBoxSizer(wxVERTICAL, clockPage, "Direction controls");
    wxWindow* directionBox = directionSizer->GetStaticBox();
    wxFlexGridSizer* directionGrid = new wxFlexGridSizer(0, 8, 0, 5);
    const wxArrayString directionModes = MakeChoices({ "Automatic", "Manual" });
    const wxArrayString directions = MakeChoices({ "Output", "Input" });
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::DIQDIRCTR1, "DIQ1 mode", directionModes);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::DIQDIR1, "DIQ1 direction", directions);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::ENABLEDIRCTR1, "ENABLE1 mode", directionModes);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::ENABLEDIR1, "ENABLE1 direction", directions);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::DIQDIRCTR2, "DIQ2 mode", directionModes);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::DIQDIR2, "DIQ2 direction", directions);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::ENABLEDIRCTR2, "ENABLE2 mode", directionModes);
    AddRadioBox(directionBox, directionGrid, LMS7002MCSR::ENABLEDIR2, "ENABLE2 direction", directions);
    directionSizer->Add(directionGrid, 0, wxEXPAND, 0);
    clockPageSizer->Add(directionSizer, 0, wxEXPAND, 0);
    clockPage->SetSizerAndFit(clockPageSizer);
    notebook->AddPage(clockPage, "Sample position && Clock", false);

    wxBoxSizer* mainSizer = new wxBoxSizer(wxVERTICAL);
    mainSizer->Add(notebook, 1, wxEXPAND, 0);
    SetSizerAndFit(mainSizer);
    UpdateTooltips();
}

void lms7002_pnlLimeLightPAD_view::OnReadVerRevMask(wxCommandEvent& event)
{
    lblVER->SetLabel(std::to_string(ReadParam(LMS7002MCSR::VER, true)));
    lblREV->SetLabel(std::to_string(ReadParam(LMS7002MCSR::REV, true)));
    lblMASK->SetLabel(std::to_string(ReadParam(LMS7002MCSR::MASK, true)));
}

void lms7002_pnlLimeLightPAD_view::UpdateGUI()
{
    if (chip == nullptr)
        return;
    wxWindowUpdateLocker noUpdates(this);
    // the pad driver strengths differ between the chip mask revisions
    const bool maskRevision1 = ReadParam(LMS7002MCSR::MASK) != 0;
    for (wxRadioBox* box : mDriverStrengthBoxes)
    {
        box->SetString(0, maskRevision1 ? "8 mA" : "4 mA");
        box->SetString(1, maskRevision1 ? "12 mA" : "8 mA");
    }
    ILMS7002MTab::UpdateGUI();
}

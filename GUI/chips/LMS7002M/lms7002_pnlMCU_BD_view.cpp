#include "lms7002_pnlMCU_BD_view.h"

#include <array>
#include <fstream>

#include <wx/checkbox.h>
#include <wx/choice.h>
#include <wx/filedlg.h>
#include <wx/gauge.h>
#include <wx/msgdlg.h>
#include <wx/radiobox.h>
#include <wx/radiobut.h>
#include <wx/sizer.h>
#include <wx/statbox.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>

#include "dlgViewIRAM.h"
#include "dlgViewSFR.h"
#include "chips/LMS7002M/MCU_BD.h"
#include "limesuiteng/LMS7002M.h"

namespace {
enum WorkerEventId { PROGRESS_EVENT = 1, FINISHED_EVENT };
} // namespace

lms7002_pnlMCU_BD_view::lms7002_pnlMCU_BD_view(wxWindow* parent, wxWindowID id)
    : ILMS7002MTab(parent, id)
    , mcu(nullptr)
    , mWorkerRunning(false)
    , mMode0(0)
    , mMode1(0)
    , mDebugMode(false)
{
    wxFlexGridSizer* mainSizer = new wxFlexGridSizer(0, 1, 0, 0);
    mainSizer->AddGrowableCol(0);
    mainSizer->AddGrowableRow(0);
    wxFlexGridSizer* columnsSizer = new wxFlexGridSizer(0, 3, 0, 5);

    // Programming and testing
    wxFlexGridSizer* programSizer = new wxFlexGridSizer(0, 1, 0, 0);
    wxStaticBoxSizer* hexSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Load .hex file:");
    AddLabel(hexSizer->GetStaticBox(), hexSizer, "Select the file:");
    AddButton(hexSizer->GetStaticBox(), hexSizer, "Load .hex", &lms7002_pnlMCU_BD_view::OnLoadHex);
    programSizer->Add(hexSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* optionsSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Programming options");
    wxWindow* optionsBox = optionsSizer->GetStaticBox();
    chkReset = new wxCheckBox(optionsBox, wxID_ANY, "Reset MCU");
    chkReset->SetValue(true);
    chkReset->Bind(wxEVT_CHECKBOX, &lms7002_pnlMCU_BD_view::OnResetClick, this);
    optionsSizer->Add(chkReset, 0, 0, 5);
    rgrProgrammingMode = new wxRadioBox(optionsBox,
        wxID_ANY,
        "MCU's programming mode:",
        wxDefaultPosition,
        wxDefaultSize,
        MakeChoices({ "Send program to SRAM and EEPROM", "Send program to SRAM", "Boot MCU from EEPROM" }),
        1,
        wxRA_SPECIFY_COLS);
    rgrProgrammingMode->Enable(false);
    optionsSizer->Add(rgrProgrammingMode, 1, wxALL, 5);
    btnStartProgramming = AddButton(optionsBox, optionsSizer, "Send command", &lms7002_pnlMCU_BD_view::OnStartProgramming);
    btnStartProgramming->Enable(false);
    AddLabel(optionsBox, optionsSizer, "Programming finished");
    programSizer->Add(optionsSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* testSizer = new wxStaticBoxSizer(wxHORIZONTAL, this, "Testing options");
    wxWindow* testBox = testSizer->GetStaticBox();
    wxFlexGridSizer* testGrid = new wxFlexGridSizer(0, 2, 0, 0);
    AddLabel(testBox, testGrid, "Debug test (1-15):");
    AddButton(testBox, testGrid, "Run one test", &lms7002_pnlMCU_BD_view::OnRunTest);
    AddLabel(testBox, testGrid, "Select test no. (1-15):");
    txtTestNumber = new wxTextCtrl(testBox, wxID_ANY, "1", wxDefaultPosition, wxSize(73, -1));
    txtTestNumber->SetMaxLength(10);
    testGrid->Add(txtTestNumber, 1, wxEXPAND, 5);
    AddButton(testBox, testGrid, "Run production test", &lms7002_pnlMCU_BD_view::OnRunProductionTest);
    testSizer->Add(testGrid, 1, wxEXPAND, 5);
    programSizer->Add(testSizer, 1, wxEXPAND, 5);
    columnsSizer->Add(programSizer, 1, wxEXPAND, 5);

    // Debug mode
    wxStaticBoxSizer* debugSizer = new wxStaticBoxSizer(wxVERTICAL, this, "MCU's Debug mode options");
    wxWindow* debugBox = debugSizer->GetStaticBox();
    chkDebugMode = new wxCheckBox(debugBox, wxID_ANY, "Select Debug mode");
    chkDebugMode->Bind(wxEVT_CHECKBOX, &lms7002_pnlMCU_BD_view::OnDebugModeClick, this);
    debugSizer->Add(chkDebugMode, 0, 0, 5);

    wxStaticBoxSizer* executionSizer = new wxStaticBoxSizer(wxHORIZONTAL, debugBox, "Execution control");
    wxWindow* executionBox = executionSizer->GetStaticBox();
    wxFlexGridSizer* executionGrid = new wxFlexGridSizer(2, 3, 0, 0);
    mDebugControls.push_back(AddButton(executionBox, executionGrid, "Run instr.", &lms7002_pnlMCU_BD_view::OnRunInstructions));
    AddLabel(executionBox, executionGrid, "No. (1-100)");
    txtInstructionCount = new wxTextCtrl(executionBox, wxID_ANY, "1", wxDefaultPosition, wxSize(68, -1));
    executionGrid->Add(txtInstructionCount, 1, wxEXPAND, 5);
    mDebugControls.push_back(txtInstructionCount);
    mDebugControls.push_back(AddButton(executionBox, executionGrid, "Reset PC", &lms7002_pnlMCU_BD_view::OnResetPC));
    AddLabel(executionBox, executionGrid, "PC value:");
    lblPCValue = AddLabel(executionBox, executionGrid, "0x0000");
    executionSizer->Add(executionGrid, 1, wxEXPAND, 5);
    debugSizer->Add(executionSizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* memorySizer = new wxStaticBoxSizer(wxVERTICAL, debugBox, "SFR and IRAM options ");
    wxWindow* memoryBox = memorySizer->GetStaticBox();
    mDebugControls.push_back(AddButton(memoryBox, memorySizer, "View SFRs", &lms7002_pnlMCU_BD_view::OnViewSFRs));
    mDebugControls.push_back(AddButton(memoryBox, memorySizer, "View IRAM", &lms7002_pnlMCU_BD_view::OnViewIRAM));
    mDebugControls.push_back(AddButton(memoryBox, memorySizer, "Erase IRAM", &lms7002_pnlMCU_BD_view::OnEraseIRAM));
    debugSizer->Add(memorySizer, 1, wxEXPAND, 5);

    wxStaticBoxSizer* clockSizer = new wxStaticBoxSizer(wxHORIZONTAL, debugBox, "MCU's clock divider");
    wxWindow* clockBox = clockSizer->GetStaticBox();
    AddLabel(clockBox, clockSizer, "Select MCU's clock divider value:");
    cmbClockDivider =
        new wxChoice(clockBox, wxID_ANY, wxDefaultPosition, wxDefaultSize, MakeChoices({ "1", "2", "4", "8", "16", "32" }));
    cmbClockDivider->SetSelection(0);
    cmbClockDivider->Bind(wxEVT_CHOICE, &lms7002_pnlMCU_BD_view::OnClockDividerSelect, this);
    clockSizer->Add(cmbClockDivider, 1, wxEXPAND, 5);
    mDebugControls.push_back(cmbClockDivider);
    debugSizer->Add(clockSizer, 1, wxEXPAND, 5);
    columnsSizer->Add(debugSizer, 1, wxEXPAND, 5);
    EnableDebugControls(false);

    // Transceiver control and MCU registers
    wxFlexGridSizer* registerSizer = new wxFlexGridSizer(0, 1, 0, 0);
    wxStaticBoxSizer* controlSizer = new wxStaticBoxSizer(wxVERTICAL, this, "SPI switch transceiver control");
    wxWindow* controlBox = controlSizer->GetStaticBox();
    wxRadioButton* baseband =
        new wxRadioButton(controlBox, wxID_ANY, "Transceiver controlled by Baseband", wxDefaultPosition, wxDefaultSize, wxRB_GROUP);
    baseband->Bind(wxEVT_RADIOBUTTON, [this](wxCommandEvent&) { chip->SPI_write(0x0006, 0x0000); });
    controlSizer->Add(baseband, 0, wxEXPAND, 5);
    wxRadioButton* mcuControlled = new wxRadioButton(controlBox, wxID_ANY, "Transceiver controlled by MCU_BD");
    mcuControlled->Bind(wxEVT_RADIOBUTTON, [this](wxCommandEvent&) { chip->SPI_write(0x0006, 0x0001); });
    controlSizer->Add(mcuControlled, 0, wxEXPAND, 5);
    registerSizer->Add(controlSizer, 0, wxEXPAND, 5);

    wxStaticBoxSizer* readWriteSizer = new wxStaticBoxSizer(wxVERTICAL, this, "Read/write registers REG0-REG6");
    wxWindow* readWriteBox = readWriteSizer->GetStaticBox();
    wxFlexGridSizer* addressGrid = new wxFlexGridSizer(0, 2, 0, 0);
    AddLabel(readWriteBox, addressGrid, "Address:");
    cmbRegisterAddress = new wxChoice(readWriteBox,
        wxID_ANY,
        wxDefaultPosition,
        wxDefaultSize,
        MakeChoices({ "REG0", "REG1", "REG2", "REG3", "REG4", "REG5", "REG6" }));
    cmbRegisterAddress->SetSelection(1);
    addressGrid->Add(cmbRegisterAddress, 1, wxEXPAND, 5);
    readWriteSizer->Add(addressGrid, 0, wxEXPAND, 5);
    wxFlexGridSizer* dataGrid = new wxFlexGridSizer(0, 3, 0, 0);
    rbRegisterWrite = new wxRadioButton(readWriteBox, wxID_ANY, "Write", wxDefaultPosition, wxDefaultSize, wxRB_GROUP);
    dataGrid->Add(rbRegisterWrite, 1, wxALIGN_CENTER_VERTICAL, 5);
    AddLabel(readWriteBox, dataGrid, "Data (0-255):");
    txtRegisterValue = new wxTextCtrl(readWriteBox, wxID_ANY, "0", wxDefaultPosition, wxSize(65, -1));
    dataGrid->Add(txtRegisterValue, 1, wxEXPAND, 5);
    dataGrid->Add(new wxRadioButton(readWriteBox, wxID_ANY, "Read"), 1, wxALIGN_CENTER_VERTICAL, 5);
    lblReadResult = AddLabel(readWriteBox, dataGrid, "Result is:");
    readWriteSizer->Add(dataGrid, 1, wxALL, 5);
    AddButton(readWriteBox, readWriteSizer, "Read/Write", &lms7002_pnlMCU_BD_view::OnRegisterReadWrite)
        ->SetMinSize(wxSize(105, 36));
    registerSizer->Add(readWriteSizer, 1, wxEXPAND, 5);
    columnsSizer->Add(registerSizer, 1, wxALIGN_TOP | wxALIGN_CENTER_HORIZONTAL, 5);
    mainSizer->Add(columnsSizer, 1, wxALL, 5);

    wxFlexGridSizer* progressSizer = new wxFlexGridSizer(0, 3, 0, 0);
    progressSizer->AddGrowableCol(1);
    AddLabel(this, progressSizer, "Progress:");
    progressBar = new wxGauge(this, wxID_ANY, 100);
    progressSizer->Add(progressBar, 1, wxEXPAND, 5);
    mainSizer->Add(progressSizer, 1, wxEXPAND, 5);

    wxBoxSizer* fileSizer = new wxBoxSizer(wxVERTICAL);
    lblProgramCodeFile = AddLabel(this, fileSizer, "Program code file:");
    lblTestResultsFile = AddLabel(this, fileSizer, "Test results file:");
    mainSizer->Add(fileSizer, 1, wxEXPAND, 5);

    SetSizerAndFit(mainSizer);
    Bind(wxEVT_THREAD, &lms7002_pnlMCU_BD_view::OnWorkerEvent, this);
}

lms7002_pnlMCU_BD_view::~lms7002_pnlMCU_BD_view()
{
    if (mWorkerThread.joinable())
        mWorkerThread.join();
}

void lms7002_pnlMCU_BD_view::Initialize(lime::LMS7002M* pControl)
{
    ILMS7002MTab::Initialize(pControl);
    mcu = chip ? chip->GetMCUControls() : nullptr;
    if (mcu == nullptr)
        return;
    // called from the programming thread
    mcu->SetCallback([this](std::size_t bytesSent, std::size_t bytesTotal, const std::string&) {
        wxThreadEvent* event = new wxThreadEvent(wxEVT_THREAD, PROGRESS_EVENT);
        event->SetInt(bytesTotal ? 100.0 * bytesSent / bytesTotal : 0);
        wxQueueEvent(this, event);
        return false;
    });
}

void lms7002_pnlMCU_BD_view::EnableDebugControls(bool enable)
{
    for (wxWindow* control : mDebugControls)
        control->Enable(enable);
}

void lms7002_pnlMCU_BD_view::StartWorker(std::function<int()> work, std::function<void(int result)> onFinished)
{
    if (mWorkerRunning)
        return;
    Disable();
    progressBar->SetValue(0);
    mOnWorkerFinished = std::move(onFinished);
    mWorkerRunning = true;
    mWorkerThread = std::thread([this, work = std::move(work)]() {
        wxThreadEvent* event = new wxThreadEvent(wxEVT_THREAD, FINISHED_EVENT);
        event->SetInt(work());
        wxQueueEvent(this, event);
    });
}

void lms7002_pnlMCU_BD_view::OnWorkerEvent(wxThreadEvent& event)
{
    if (event.GetId() == PROGRESS_EVENT)
    {
        progressBar->SetValue(event.GetInt());
        return;
    }
    if (mWorkerThread.joinable())
        mWorkerThread.join();
    mWorkerRunning = false;
    progressBar->SetValue(100);
    Enable();
    if (mOnWorkerFinished)
        mOnWorkerFinished(event.GetInt());
}

void lms7002_pnlMCU_BD_view::OnLoadHex(wxCommandEvent& event)
{
    wxFileDialog dialog(this,
        _("Open hex file"),
        _("hex"),
        _("*.hex"),
        _("HEX Files (*.hex)|*.hex|BIN Files (*.bin)|*.bin|All Files (*.*)|*.*||"),
        wxFD_OPEN | wxFD_FILE_MUST_EXIST);
    if (dialog.ShowModal() == wxID_CANCEL)
        return;

    const wxString fileName = dialog.GetPath();
    const bool binary = dialog.GetFilterIndex() != 0;
    if (mcu->GetProgramCode(fileName.mb_str(), binary) != 0)
    {
        wxMessageBox(_("Failed to load Hex file"));
        return;
    }
    lblProgramCodeFile->SetLabel(_(".hex file: ") + fileName);
}

void lms7002_pnlMCU_BD_view::OnResetClick(wxCommandEvent& event)
{
    if (!chkReset->IsChecked())
    {
        rgrProgrammingMode->Enable(true);
        btnStartProgramming->Enable(true);
        return;
    }

    // TODO: reset the MCU, mode 0
    mMode0 = 0;
    mMode1 = 0;
    rgrProgrammingMode->Enable(false);
    btnStartProgramming->Enable(false);
    chkDebugMode->SetValue(false);
    mDebugMode = false;
    EnableDebugControls(false);
}

void lms7002_pnlMCU_BD_view::OnStartProgramming(wxCommandEvent& event)
{
    progressBar->SetValue(0);
    chkDebugMode->SetValue(false);
    const int mode = rgrProgrammingMode->GetSelection() + 1;
    mMode0 = mode & 0x01;
    mMode1 = (mode >> 1) & 0x01;

    if (chkReset->IsChecked())
    {
        wxMessageBox(_("Turn off reset."));
        return;
    }

    // TODO: program the MCU: EEPROM for mode 1, RAM for mode 2, else reset
    StartWorker([] { return 0; },
        [this](int result) {
            if (result == -1)
            {
                wxMessageBox(_("Unable to program the MCU"));
                return;
            }
            rgrProgrammingMode->Enable();
            btnStartProgramming->Enable();
        });
}

void lms7002_pnlMCU_BD_view::OnRunTest(wxCommandEvent& event)
{
    const wxString resultsFileName = _("lms7suite_mcu/TestResults.txt");
    lblTestResultsFile->SetLabel(_("Test results file: ") + resultsFileName);

    std::ifstream resultsFile(resultsFileName.ToStdString());
    if (!resultsFile.is_open())
    {
        wxMessageBox(_("lms7suite_mcu/TestResults.txt file not found"));
        return;
    }

    // The file lists the expected IRAM values of the tests: test number, address, value
    struct ExpectedValue {
        int testNumber;
        unsigned char address;
        unsigned char value;
    };
    std::vector<ExpectedValue> expectedValues;
    int testNumber = 0;
    int address = 0;
    int value = 0;
    while (expectedValues.size() < 256 && resultsFile >> testNumber >> address >> value)
        expectedValues.push_back(
            { static_cast<unsigned char>(testNumber), static_cast<unsigned char>(address), static_cast<unsigned char>(value) });

    long selectedTest = 0;
    txtTestNumber->GetValue().ToLong(&selectedTest);
    if (selectedTest <= 0 || selectedTest > 15)
    {
        selectedTest = 0;
        txtTestNumber->SetValue(_("0"));
    }
    else
        mcu->RunTest_MCU(mMode1, mMode0, selectedTest, mDebugMode);

    // check the results in debug mode
    if (!mDebugMode)
        mcu->DebugModeSet_MCU(mMode1, mMode0);

    wxString result = _("OK");
    for (const ExpectedValue& expected : expectedValues)
    {
        if (expected.testNumber != selectedTest)
            continue;
        unsigned char response[3] = { 0, 0, 0 };
        const int status = mcu->Three_byte_command(0x78, expected.address, 0x00, &response[0], &response[1], &response[2]);
        if (status == -1 || response[2] != expected.value)
        {
            result = wxString::Format(_("Test failed. No.:%i, at address 0x%02X, should be 0x%02X, but is read 0x%02X"),
                expected.testNumber,
                expected.address,
                expected.value,
                response[2]);
            break;
        }
    }
    mcu->DebugModeExit_MCU(mMode1, mMode0);
    wxMessageBox(result);
}

void lms7002_pnlMCU_BD_view::OnRunProductionTest(wxCommandEvent& event)
{
    // TODO: MCU production test
    wxMessageBox(_("Not implemented in API"));
}

void lms7002_pnlMCU_BD_view::OnDebugModeClick(wxCommandEvent& event)
{
    mDebugMode = chkDebugMode->IsChecked();
    EnableDebugControls(mDebugMode);
    if (mDebugMode)
        mcu->DebugModeSet_MCU(mMode1, mMode0);
    else
        mcu->DebugModeExit_MCU(mMode1, mMode0);
}

void lms7002_pnlMCU_BD_view::OnRunInstructions(wxCommandEvent& event)
{
    long instructionCount = 0;
    txtInstructionCount->GetValue().ToLong(&instructionCount);
    if (instructionCount < 1 || instructionCount > 100)
    {
        txtInstructionCount->SetValue(_("0"));
        wxMessageBox(_("Number of instructions must be in the range [1-100]!"));
        return;
    }

    unsigned short programCounter = 0;
    for (long i = 0; i < instructionCount; ++i)
    {
        if (mcu->RunInstr_MCU(&programCounter) == -1)
        {
            programCounter = 0;
            break;
        }
    }
    lblPCValue->SetLabel(wxString::Format("0x%04X", programCounter));
}

void lms7002_pnlMCU_BD_view::OnResetPC(wxCommandEvent& event)
{
    if (mcu->ResetPC_MCU() == -1)
        wxMessageBox(_("Unable to reset MCU's Program Counter"));
}

void lms7002_pnlMCU_BD_view::OnViewSFRs(wxCommandEvent& event)
{
    StartWorker([this] { return mcu->Read_SFR(); },
        [this](int result) {
            if (result == -1)
            {
                wxMessageBox(_("Unable to read SFR"));
                return;
            }
            dlgViewSFR dialog(this);
            dialog.InitGridData(mcu->m_SFR);
            dialog.ShowModal();
        });
}

void lms7002_pnlMCU_BD_view::OnViewIRAM(wxCommandEvent& event)
{
    StartWorker([this] { return mcu->Read_IRAM(); },
        [this](int result) {
            if (result == -1)
            {
                wxMessageBox(_("Unable to read IRAM"));
                return;
            }
            dlgViewIRAM dialog(this);
            dialog.InitGridData(mcu->m_IRAM);
            dialog.ShowModal();
        });
}

void lms7002_pnlMCU_BD_view::OnEraseIRAM(wxCommandEvent& event)
{
    StartWorker([this] { return mcu->Erase_IRAM(); },
        [](int result) {
            if (result == -1)
                wxMessageBox(_("Unable to erase IRAM"));
        });
}

void lms7002_pnlMCU_BD_view::OnClockDividerSelect(wxCommandEvent& event)
{
    const int selection = cmbClockDivider->GetSelection();
    if (mcu->Change_MCUFrequency(selection) == -1)
        wxMessageBox(_("Cannot set the MCU's frequency"));
    else
        wxMessageBox(wxString::Format(_("Current selection: %s"), cmbClockDivider->GetString(selection)));
}

void lms7002_pnlMCU_BD_view::OnRegisterReadWrite(wxCommandEvent& event)
{
    const uint16_t address = cmbRegisterAddress->GetSelection();
    if (rbRegisterWrite->GetValue())
    {
        long value = 0;
        txtRegisterValue->GetValue().ToLong(&value);
        if (value < 0 || value > 255)
            value = 0;
        chip->SPI_write(0x8000 + address, value);
    }
    else
        lblReadResult->SetLabel(wxString::Format("Result is: 0x%02X", chip->SPI_read(address, true)));
}

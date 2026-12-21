#include "LA9310.h"

#include "limesuiteng/Logger.h"

#include "comms/PCIe/LA9310_PCIe.h"
#include "chips/LA9310/firmware/la9310_host_if.h"

#include "M4_loader.h"
#include "vspa/vspa_loader.h"
#include "vspa/vspa_recovery.h"
#include "vspa/VSPA_mailbox.h"

static const uint32_t vspa_cpu_id = 0;
static const uint32_t vspa_mbox_id = 0;

namespace lime {

static constexpr uint32_t VSPA_CCSR_offset = 0x1000000;

LA9310::LA9310(std::shared_ptr<LA9310_PCIe> port)
    : pcie(port)
    , phytimer(port)
    , mailbox(std::make_shared<VSPA_mailbox>(port))
{
}

LA9310::~LA9310()
{
}

void LA9310::GetADCDACRates(uint8_t* adc_rate_mask, uint8_t* dac_rate_mask)
{
    constexpr uint32_t DCS_BASE_ADDR_offset = 0x1040000;
    volatile uint8_t* DCS = reinterpret_cast<uint8_t*>(pcie->GetBar(LA9310_BAR0).vaddr) + DCS_BASE_ADDR_offset;

    volatile uint32_t* ADC_DAC_CLKCFG = reinterpret_cast<volatile uint32_t*>(DCS + 0x300);
    volatile uint32_t* ADC_DAC_CLKCTRL = reinterpret_cast<volatile uint32_t*>(DCS + 0x310);

    uint32_t dividers = *ADC_DAC_CLKCFG;

    const uint32_t dacDividerBy2 = (dividers >> 16) & 1;
    const uint32_t adcDividerBy2 = ((dividers >> 6) & 0xC) | (dividers & 0x3);

    const uint32_t dividersEnabled = *ADC_DAC_CLKCTRL;
    const uint32_t rxDividersEn = dividersEnabled & 0xF;
    const uint32_t txDividerEn = (dividersEnabled >> 16) & 0x1;

    if (adc_rate_mask)
        *adc_rate_mask = rxDividersEn & adcDividerBy2;
    if (dac_rate_mask)
        *dac_rate_mask = txDividerEn & dacDividerBy2;
}

bool LA9310::IsM4CoreProgrammed()
{
    volatile uint8_t* BAR0_addr = reinterpret_cast<uint8_t*>(pcie->GetBar(LA9310_BAR0).vaddr);
    volatile uint32_t* SCRATCHRW2 = reinterpret_cast<volatile uint32_t*>(BAR0_addr + 0x1E00000 + 0x204);
    return *SCRATCHRW2 == LA9310_HOST_START_DRIVER_INIT; // firmware boot handshake complete
}

namespace {

struct VSPALoaderContext {
    std::shared_ptr<LA9310_PCIe> pcie;
    DMA_Buffer staging;
};

int VSPALoaderSync(void* user, size_t offset, size_t size)
{
    auto* context = static_cast<VSPALoaderContext*>(user);
    return context->pcie->DMA_SyncForDevice(context->staging.subspan(offset, size)) == OpStatus::Success ? 0 : -1;
}

void VSPALoaderLog(void*, vspa_loader_log_level level, const char* message)
{
    if (level == VSPA_LOADER_LOG_ERROR)
        lime::error("%s", message);
    else
        lime::debug("%s", message);
}

OpStatus ToOpStatus(int status)
{
    switch (status)
    {
    case VSPA_LOADER_OK:
        return OpStatus::Success;
    case VSPA_LOADER_INVALID_IMAGE:
        return OpStatus::InvalidValue;
    case VSPA_LOADER_NO_MEMORY:
        return OpStatus::NoMemory;
    case VSPA_LOADER_BUSY:
        return OpStatus::Busy;
    case VSPA_LOADER_TIMEOUT:
        return OpStatus::Timeout;
    case VSPA_LOADER_DMA_ERROR:
        return OpStatus::IOFailure;
    default:
        return OpStatus::Error;
    }
}

} // namespace

OpStatus LA9310::LoadM4Firmware(std::span<const char> firmware)
{
    // other programs must not run M4 commands while the firmware is replaced
    const LimePCIe::InterfaceClaim claim(*pcie, PCIeInterface::Control);
    if (!claim)
        return claim.Status();
    return M4_loader(pcie).Load(firmware);
}

OpStatus LA9310::LoadVSPAFirmware(std::span<const char> firmware)
{
    // Check RCW Completion bit, without it accessing VSPA registers will fail and reboot host
    if (!IsClockEnabled())
    {
        lime::error("VSPA has no clock, can't load firmware");
        return OpStatus::NotConnected;
    }

    VSPALoaderContext context{ pcie, {} };
    // Uncached, so the image needs no cache maintenance on its way to the core
    if (pcie->AllocDMABuffer(VSPA_LOADER_STAGING_SIZE, context.staging, DMAPool::Uncached, DMADirection::ToDevice) !=
        OpStatus::Success)
        context.staging = DMA_Buffer();
    struct FreeStaging {
        VSPALoaderContext& context;
        ~FreeStaging() { context.pcie->FreeDMABuffer(context.staging); }
    } freeStaging{ context };

    vspa_loader loader{};
    loader.regs = reinterpret_cast<volatile vspa_regs*>(static_cast<uint8_t*>(pcie->GetBar(LA9310_BAR0).vaddr) + VSPA_CCSR_offset);
    loader.sync_for_device = context.staging.coherent() ? nullptr : VSPALoaderSync;
    loader.log = VSPALoaderLog;
    loader.user = &context;

    // For a core that doesn't stop: its debug block is reached through the M4 firmware's debug proxy
    const mmaped_resource bar0 = pcie->GetBar(LA9310_BAR0);
    const mmaped_resource bar1 = pcie->GetBar(LA9310_BAR1);
    vspa_recovery recovery{};
    recovery.ccsr = static_cast<volatile uint32_t*>(bar0.vaddr);
    recovery.ccsr_size = bar0.size;
    recovery.tcml = static_cast<volatile uint32_t*>(bar1.vaddr);
    recovery.tcml_size = bar1.size;
    recovery.log = VSPALoaderLog;
    if (recovery.ccsr && recovery.tcml)
        loader.recovery = &recovery;

    loader.staging = context.staging.va<uint8_t>();
    loader.staging_pa = static_cast<uint32_t>(context.staging.endpoint_pa());
    loader.staging_size = context.staging.size();

    // Stop the running firmware only when there is something to replace it with
    const uint8_t* image = reinterpret_cast<const uint8_t*>(firmware.data());
    OpStatus status = ToOpStatus(vspa_loader_prepare(&loader, image, firmware.size()));
    if (status == OpStatus::NoMemory)
    {
        lime::error("No DMA memory available for loading VSPA firmware");
        return status;
    }
    if (status != OpStatus::Success)
        return status;

    // A non responsive or corrupted firmware is forced into idle by the loader
    status = ResetVCPU();
    if (status != OpStatus::Success)
        lime::warning("VSPA firmware didn't acknowledge the reset request");
    int loadstat = vspa_loader_load(&loader, image, firmware.size());
    return ToOpStatus(loadstat);
}

bool LA9310::IsVSPAFirmwareLoaded() const
{
    const bool clockEnabled = IsClockEnabled();
    if (!clockEnabled)
    {
        printf("VSPA no clock\n");
        return false;
    }

    // Check RCW Completion bit, without it accessing VSPA registers will fail and reboot host
    const volatile uint8_t* BAR0_addr = reinterpret_cast<const uint8_t*>(pcie->GetBar(LA9310_BAR0).vaddr);
    auto swversion_addr = reinterpret_cast<const volatile uint32_t*>(BAR0_addr + VSPA_CCSR_offset + 0x4);
    const uint32_t fw_version = *swversion_addr;
    return fw_version != 0x0;
}

OpStatus LA9310::ResetVCPU()
{
    OpStatus status;
    if (IsVSPAFirmwareLoaded())
    {
        const mbox_opc_e command = MBOX_OPC_DONE_SWRESET;
        uint32_t hiword = command << 24;
        uint32_t loword = 0;
        uint64_t value = (uint64_t(hiword) << 32) | loword;
        uint64_t result = 0;
        // A firmware that isn't responsive to the reset request is forced into idle by vspa_loader_load(), through
        // the M4 debug proxy (vspa/vspa_recovery.h)
        status = mailbox->Message(vspa_cpu_id, vspa_mbox_id, value, &result);
    }
    else
    {
        status = OpStatus::Success;
    }
    return status;
}

OpStatus LA9310::GetTemperature(TemperatureSite site, double& celsius) const
{
    // Thermal Monitoring Unit, LA9310 RM chapter 22
    static constexpr size_t TMU_offset = 0x1F80000;
    static constexpr size_t TMR = 0x000; // mode
    static constexpr uint32_t TMR_ME = 1u << 31; // monitoring enable
    static constexpr uint32_t TMR_MSITE_MASK = 0xC000; // monitored sites: bit 15 site 0, bit 14 site 1
    static constexpr size_t TRITSR0 = 0x100; // immediate temperature of site 0, 0x10 per site
    static constexpr uint32_t TRITSR_V = 1u << 31; // valid
    static constexpr uint32_t TRITSR_TEMP_MASK = 0xFF; // °C

    const uint8_t siteIndex = static_cast<uint8_t>(site);
    if (siteIndex > 1)
        return OpStatus::InvalidValue;

    const volatile uint8_t* TMU = reinterpret_cast<const uint8_t*>(pcie->GetBar(LA9310_BAR0).vaddr) + TMU_offset;
    const uint32_t tmr = *reinterpret_cast<const volatile uint32_t*>(TMU + TMR);
    // With no site selected the TMU monitors site 0 only
    const uint32_t siteBit = 0x8000u >> siteIndex;
    const bool monitored = (tmr & TMR_MSITE_MASK) ? (tmr & siteBit) : siteIndex == 0;
    if (!(tmr & TMR_ME) || !monitored)
        return ReportError(
            OpStatus::Error, "LA9310 TMU does not monitor temperature site %u (TMR 0x%08X)", static_cast<unsigned>(siteIndex), tmr);

    const uint32_t tritsr = *reinterpret_cast<const volatile uint32_t*>(TMU + TRITSR0 + 0x10 * siteIndex);
    if (!(tritsr & TRITSR_V))
        return ReportError(OpStatus::Error, "LA9310 temperature site %u has no valid reading", static_cast<unsigned>(siteIndex));

    celsius = tritsr & TRITSR_TEMP_MASK;
    return OpStatus::Success;
}

bool LA9310::IsClockEnabled() const
{
    // Check RCW Completion bit, without it accessing VSPA registers will fail and reboot host
    const volatile uint8_t* BAR0_addr = reinterpret_cast<const uint8_t*>(pcie->GetBar(LA9310_BAR0).vaddr);
    static const size_t RCW_COMPLETIONR_OFFSET = 0x104;
    static const size_t RESET_SECTION = 0x1E60000;
    static const size_t RCW_COMPLETION_DONE = 0x1;
    auto rcw_completion_addr = reinterpret_cast<const volatile uint32_t*>(BAR0_addr + RESET_SECTION + RCW_COMPLETIONR_OFFSET);
    uint32_t ulRcwCompletion = *rcw_completion_addr;
    if (!(ulRcwCompletion & RCW_COMPLETION_DONE))
    {
        return false;
    }
    return true;
}

} // namespace lime
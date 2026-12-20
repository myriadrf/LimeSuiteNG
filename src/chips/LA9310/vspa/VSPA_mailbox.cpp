#include "VSPA_mailbox.h"

#include <assert.h>

#include "comms/PCIe/LA9310_PCIe.h"

#if 0 // print mailbox messages
    #define printf_mailbox_log(...) \
        do \
        { \
            printf(__VA_ARGS__); \
        } while (0)
#else
    #define printf_mailbox_log(format, ...)
#endif

namespace lime {

enum VSPA_MBox_direction { Send = 0, Receive = 1 };

VSPA_mailbox::VSPA_mailbox(std::shared_ptr<LA9310_PCIe> port)
    : port(port)
    , vspa_ccsr_base(port->GetCSRAccess(LA9310_BAR0, 0x1000000))
{
}

inline static uint64_t GetMailboxOffset(size_t mbox, VSPA_MBox_direction direction, size_t core_idx)
{
    return (0x680 + direction * 0x10 + mbox * 8 + 0x4000 * core_idx);
}

void VSPA_mailbox::Send(uint32_t core_idx, uint32_t mbox_id, uint64_t value)
{
    const std::lock_guard<std::recursive_mutex> lock(mailbox_mutex);

    const uint64_t addr = GetMailboxOffset(mbox_id, VSPA_MBox_direction::Send, core_idx);
    const uint32_t msb = value >> 32;
    const uint32_t lsb = value;

    printf_mailbox_log("Send VSPA[%d] MBox:%d, value: 0x%08X_%08X.\n", core_idx, mbox_id, msb, lsb);
    vspa_ccsr_base->iowrite32(msb, addr);
    vspa_ccsr_base->iowrite32(lsb, addr + 4);
}

OpStatus VSPA_mailbox::Receive(uint32_t core_idx, uint32_t mbox_id, uint64_t* value)
{
    const std::lock_guard<std::recursive_mutex> lock(mailbox_mutex);

    const std::chrono::milliseconds timeout{ 10 };

    auto t1 = std::chrono::high_resolution_clock::now();
    auto t2 = t1;
    do
    {
        if (ResponsePending(core_idx, mbox_id))
        {
            const uint64_t addr = GetMailboxOffset(mbox_id, VSPA_MBox_direction::Receive, core_idx);
            const uint32_t msb = vspa_ccsr_base->ioread32(addr);
            const uint32_t lsb = vspa_ccsr_base->ioread32((addr + 4));
            if (value)
            {
                *value = uint64_t(msb) << 32;
                *value |= lsb;
            }
            t2 = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1);
            printf_mailbox_log(
                "Recv VSPA[%d] MBox:%d, value: 0x%08x_%08x. t=%lius\n", core_idx, mbox_id, msb, lsb, duration.count());

            Clear(core_idx, mbox_id);
            return OpStatus::Success;
        }
        t2 = std::chrono::high_resolution_clock::now();
    } while (std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1) < std::chrono::milliseconds(1000));
    printf("\n\t!Timeout VSPA[%d] MBox:%d is not responding!\n", core_idx, mbox_id);

    return OpStatus::Timeout;
}

void VSPA_mailbox::Clear(uint32_t core_idx, uint32_t mbox_id)
{
    const std::lock_guard<std::recursive_mutex> lock(mailbox_mutex);
    // printf_mailbox_log("Clear VSPA[%d] MBox:%d\n", core_idx, mbox_id);
    size_t addr = 0x10 + 0x4000 * core_idx;
    if (mbox_id == 0)
        vspa_ccsr_base->iowrite32(1 << 14, addr);
    else
        vspa_ccsr_base->iowrite32(1 << 15, addr);
}

OpStatus VSPA_mailbox::Message(uint32_t core_id, uint32_t mbox_id, uint64_t message, uint64_t* response)
{
    const std::lock_guard<std::recursive_mutex> lock(mailbox_mutex);
    if (ResponsePending(core_id, mbox_id))
    {
        // Read the stale message out, clearing the status bit alone leaves it in the outbox: the next Receive would
        // return it at once instead of the response to this message, and every later message would be one behind.
        const uint64_t addr = GetMailboxOffset(mbox_id, VSPA_MBox_direction::Receive, core_id);
        const uint32_t msb = vspa_ccsr_base->ioread32(addr);
        const uint32_t lsb = vspa_ccsr_base->ioread32(addr + 4);
        printf("Unread VSPA response message 0x%08X_%08X. Clearing it.\n", msb, lsb);
        Clear(core_id, mbox_id);
    }
    Send(core_id, mbox_id, message);
    OpStatus status = Receive(core_id, mbox_id, response);
    return status;
}

bool VSPA_mailbox::ResponsePending(uint32_t core_idx, uint32_t mbox_id)
{
    const uint64_t status_addr = 0x660 + 0x4000 * core_idx;
    return vspa_ccsr_base->ioread32(status_addr) & (1 << mbox_id);
}

} // namespace lime

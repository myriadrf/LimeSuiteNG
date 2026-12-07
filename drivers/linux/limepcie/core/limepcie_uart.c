// SPDX-License-Identifier: GPL-2.0
#include "core/limepcie_uart.h"

#include <linux/idr.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/version.h>

#define LIMEPCIE_UART_MAX_PORTS 32

static DEFINE_IDA(limepcie_uart_lines);

static struct uart_driver limepcie_uart_driver = {
    .owner = THIS_MODULE,
    .driver_name = LIMEPCIE_UART_NAME,
    .dev_name = LIMEPCIE_UART_NAME,
    .major = 0,
    .minor = 0,
    .nr = LIMEPCIE_UART_MAX_PORTS,
};

/*
 * uart_poll_timeout() is not usable here: it adds 20 ms of slop before halving, which yields ~16 jiffies at 9600 baud
 * with HZ=1000, while a 16-byte FIFO fills in 16.7 ms (16 x 1.04 ms). The LiteX UART has no RX overflow flag, so the
 * characters that don't fit are dropped silently. Poll at half the FIFO fill time instead.
 */
unsigned long limepcie_uart_poll_jiffies(struct uart_port *port)
{
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 19, 0)
    u64 half_fifo_ns = (u64)READ_ONCE(port->frame_time) * port->fifosize / 2;

    return max(nsecs_to_jiffies(half_fifo_ns), 1UL);
#else
    /* no uart_port.frame_time: 2 ms covers 9600 baud with margin */
    return max(msecs_to_jiffies(2), 1UL);
#endif
}

int limepcie_uart_init(void)
{
    return uart_register_driver(&limepcie_uart_driver);
}

void limepcie_uart_exit(void)
{
    uart_unregister_driver(&limepcie_uart_driver);
    ida_destroy(&limepcie_uart_lines);
}

int limepcie_uart_add_port(struct uart_port *port)
{
    int line = ida_alloc_max(&limepcie_uart_lines, LIMEPCIE_UART_MAX_PORTS - 1, GFP_KERNEL);
    int rc;

    if (line < 0)
        return line;
    port->line = line;
    rc = uart_add_one_port(&limepcie_uart_driver, port);
    if (rc)
        ida_free(&limepcie_uart_lines, line);
    return rc;
}

void limepcie_uart_remove_port(struct uart_port *port)
{
    uart_remove_one_port(&limepcie_uart_driver, port);
    ida_free(&limepcie_uart_lines, port->line);
}

struct platform_device *limepcie_uart_register_device(struct device *parent, const char *driver, void __iomem *regs)
{
    /* The registers are mapped already, the resource carries their virtual address (IORESOURCE_REG) */
    const struct resource res = {
        .start = (resource_size_t)regs,
        .flags = IORESOURCE_REG,
        .name = LIMEPCIE_UART_NAME,
    };
    const struct platform_device_info info = {
        .parent = parent,
        .name = driver,
        .id = PLATFORM_DEVID_AUTO,
        .res = &res,
        .num_res = 1,
    };

    return platform_device_register_full(&info);
}

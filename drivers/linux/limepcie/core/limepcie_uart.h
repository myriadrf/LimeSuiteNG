/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The tty driver of the devices' UARTs, exposed per device through its node's sysfs attribute "uart_enable" (off by
 * default, the backend's uart_enable()). Every backend's UART ports are registered
 * in it, they appear as /dev/limeuart<L>, numbered across all devices. A port's platform device is a child of its PCI
 * device, so the device a port belongs to is found in sysfs: /sys/class/tty/limeuart<L>/device/.. is the PCI device,
 * whose limepcie/limepcie<N> is its device node.
 */
#ifndef LIMEPCIE_UART_H
#define LIMEPCIE_UART_H

#include <linux/platform_device.h>
#include <linux/serial_core.h>

#define LIMEPCIE_UART_NAME "limeuart"

int limepcie_uart_init(void);
void limepcie_uart_exit(void);

/* Allocates the port's line (port->line) and adds it to the tty driver */
int limepcie_uart_add_port(struct uart_port *port);
void limepcie_uart_remove_port(struct uart_port *port);

/* Registers a UART platform device, served by the named platform driver, as a child of the PCI device */
struct platform_device *limepcie_uart_register_device(struct device *parent, const char *driver, void __iomem *regs);

/*
 * RX polling interval of the UARTs, which have no RX interrupt: half the time the port's RX FIFO takes to fill at the
 * current baud rate, at least one jiffy.
 */
unsigned long limepcie_uart_poll_jiffies(struct uart_port *port);

#endif /* LIMEPCIE_UART_H */

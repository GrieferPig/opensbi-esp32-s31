/* SPDX-License-Identifier: BSD-2-Clause */
#include <sbi/riscv_io.h>
#include <sbi/sbi_console.h>

#include "platform.h"

#ifdef S31_CONSOLE_USB_SERIAL_JTAG
/*
 * Polled USB Serial/JTAG output for boards whose only console is the native
 * USB-C port.  The ROM has already enumerated the controller.  Output is
 * best effort: drop bytes when no SOF is present or IN EP1 is full.
 */
#define S31_USB_JTAG_BASE		0x20391000UL
#define S31_USB_JTAG_EP1_REG		0x00
#define S31_USB_JTAG_EP1_CONF_REG	0x04
#define S31_USB_JTAG_WR_DONE		BIT(0)
#define S31_USB_JTAG_IN_EP_DATA_FREE	BIT(1)
#define S31_USB_JTAG_INT_RAW_REG	0x08
#define S31_USB_JTAG_SOF_INT_RAW	BIT(1)
#define S31_USB_JTAG_SRAM_CLK_REG	0x48
#define S31_USB_JTAG_SRAM_CLK_EN	BIT(1)

static void s31_console_putc(char ch)
{
	u32 guard = 4000;
	u32 base = (u32)S31_USB_JTAG_BASE;

	while (!(readl((void *)(base + S31_USB_JTAG_EP1_CONF_REG)) &
		 S31_USB_JTAG_IN_EP_DATA_FREE)) {
		if (!(readl((void *)(base + S31_USB_JTAG_INT_RAW_REG)) &
		      S31_USB_JTAG_SOF_INT_RAW))
			return;
		if (!guard--)
			return;
	}
	writel((u32)(u8)ch, (void *)(base + S31_USB_JTAG_EP1_REG));
	writel(S31_USB_JTAG_WR_DONE,
	       (void *)(base + S31_USB_JTAG_EP1_CONF_REG));
}

static struct sbi_console_device s31_console = {
	.name = "esp32s31-usb-serial-jtag",
	.console_putc = s31_console_putc,
};

void s31_console_init(void)
{
	u32 base = (u32)S31_USB_JTAG_BASE;

	writel(readl((void *)(base + S31_USB_JTAG_SRAM_CLK_REG)) |
	       S31_USB_JTAG_SRAM_CLK_EN,
	       (void *)(base + S31_USB_JTAG_SRAM_CLK_REG));
	sbi_console_set_device(&s31_console);
}

void sbi_platform_console_release(void)
{
	sbi_console_release_device();
}
#else
#define S31_UART_BASE		0x2038a000UL
#define S31_UART_STATUS_REG	(S31_UART_BASE + 0x1c)
#define S31_UART_TXFIFO_CNT	GENMASK(23, 16)

static void s31_console_putc(char ch)
{
	while ((readl((void *)S31_UART_STATUS_REG) & S31_UART_TXFIFO_CNT) >= 127)
		;
	writel((u32)(u8)ch, (void *)S31_UART_BASE);
}

static struct sbi_console_device s31_console = {
	.name = "esp32s31-uart0",
	.console_putc = s31_console_putc,
};

void s31_console_init(void)
{
	sbi_console_set_device(&s31_console);
}

void sbi_platform_console_release(void)
{
	u32 i;

	for (i = 0; i < 1000000; i++) {
		if (!(readl((void *)S31_UART_STATUS_REG) & S31_UART_TXFIFO_CNT))
			break;
	}
	sbi_console_release_device();
}
#endif

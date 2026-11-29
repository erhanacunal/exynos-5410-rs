/*
 * ORIGIN is the link address: the vendor kernel's zreladdr (arch/arm/mach-exynos/Makefile.boot,
 * 0x40008000), where SBOOT is expected to put a kernel. The image moves itself here from
 * wherever it is started (uart_boot starts it at 0x50000000).
 *
 * 48 MiB for the 24 MiB heap and the 1 MiB bounce buffer in .bss: below the stock command
 * line's sec_log at 0x46000000, and below uart_boot's stage at 0x50000000.
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 48M
}

__svc_stack_size = 256K;

/*
 * ORIGIN is the link address: the vendor kernel's zreladdr (arch/arm/mach-exynos/Makefile.boot,
 * 0x40008000), where SBOOT is expected to put a kernel. The image moves itself here from
 * wherever it is started (uart_boot starts it at 0x50000000).
 *
 * Below it: the ATAGS at 0x40000100. Above, the stock command line reserves 0x46000000 (sec_log)
 * and the bootloader's framebuffer is at 0x67000000: 4 MiB stays clear of both.
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 4M
}

/* The test keeps the whole GPU state (program cache, scenes, probes) on the stack. */
__svc_stack_size = 64K;

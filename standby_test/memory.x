/*
 * ORIGIN is the link address: the vendor kernel's zreladdr (0x40008000). 16 MiB: the image with
 * the WiFi firmware built in, and the stacks. Below 0x46000000 (sec_log on the stock command
 * line) and SBOOT's framebuffer at 0x67000000.
 *
 * The SVC stack holds the WiFi chip's state and smoltcp's buffers: 256 KiB, as uart_boot's.
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 16M
}

__svc_stack_size = 256K;

/*
 * ORIGIN is the link address, as for every application: SBOOT starts this from the BOOT
 * partition like a kernel; 4 MiB holds the WiFi firmware built in. The images it receives go to
 * STAGE, 0x50000000, well above, and move themselves down to 0x40008000 over this program
 * when they start.
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 4M
}

/* Joining WiFi and the HTTP server keep their frames and buffers on the stack: 32 KiB of TCP
 * receive buffer, the device's frames, the handshake, the driver's 16 KiB frame buffer. */
__svc_stack_size = 256K;

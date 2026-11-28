/*
 * ORIGIN is the link address, as for every application: SBOOT starts this from the BOOT
 * partition like a kernel. The images it receives go to STAGE, 0x50000000, well above, and
 * move themselves down to 0x40008000 over this program when they start.
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 1M
}

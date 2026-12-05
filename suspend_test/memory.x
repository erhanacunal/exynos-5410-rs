/*
 * ORIGIN is the link address (the image moves itself here from uart_boot's stage). 8 MiB: the
 * image and the stacks, below uart_boot's stage (0x50000000) and far from the pstore's record
 * (the top of DRAM).
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 8M
}

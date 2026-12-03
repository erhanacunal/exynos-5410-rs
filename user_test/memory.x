/*
 * ORIGIN is the link address (the image moves itself here from uart_boot's stage). 8 MiB for
 * the image, .bss and stacks, then a 64 MiB heap for the tables and the processes' pages: all
 * below uart_boot's stage (0x50000000) and far from the pstore's record (the top of DRAM).
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 72M
}

__heap_size = 64M;

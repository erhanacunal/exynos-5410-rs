/*
 * ORIGIN is the link address: the vendor kernel's zreladdr (0x40008000). 4 MiB for the image
 * and the stacks, then the heap: 32 MiB, well below 0x46000000 (sec_log on the stock command
 * line).
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 36M
}

__heap_size = 32M;

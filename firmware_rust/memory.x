/*
 * Linker memory layout for TI MSP432E401Y on LP-XDS110ET (cortex-m-rt link.x)
 *
 * Memory Map:
 *   0x00000000 - 0x00003FFF (16 KiB)  : Preserved TI USB DFU bootloader
 *   0x00004000 - 0x000FBFFF (992 KiB) : Application Flash (this binary)
 *   0x000FC000 - 0x000FFFFF (16 KiB)  : Factory serial / config block (preserved)
 *   0x20000000 - 0x2003FFFF (256 KiB) : Internal SRAM
 */

MEMORY
{
    FLASH : ORIGIN = 0x00004000, LENGTH = 0x000F8000
    RAM   : ORIGIN = 0x20000000, LENGTH = 0x00040000
}

/* Initial MSP at top of 256 KiB SRAM (matches firmware_src/msp432e401y.ld) */
_stack_start = ORIGIN(RAM) + LENGTH(RAM);

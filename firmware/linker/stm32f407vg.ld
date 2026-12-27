/* Linker script for STM32F407VGT6 (1024 KB Flash, 128 KB SRAM + 64 KB CCMRAM) */
ENTRY(Reset_Handler)

/*
 * The last 384 bytes of SRAM hold the fault stack and the crash record. Startup
 * code clears only .bss, the ROM bootloader uses only the start of SRAM (AN2606:
 * 8 or 12 KB from 0x20000000), and the main stack grows away from here.
 */
_Noinit_Size      = 0x180;
_Fault_Stack_Size = 0x100;

_sram_start = ORIGIN(RAM);
_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size  = 0x0000;
_Min_Stack_Size = 0x1000;

MEMORY
{
  CCMRAM (rw) : ORIGIN = 0x10000000, LENGTH = 64K
  RAM    (rw) : ORIGIN = 0x20000000, LENGTH = 128K - _Noinit_Size
  NOINIT (rw) : ORIGIN = 0x20000000 + 128K - _Noinit_Size, LENGTH = _Noinit_Size
  FLASH  (rx) : ORIGIN = 0x08000000, LENGTH = 1024K
}

SECTIONS
{
  .isr_vector (READONLY) :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  .text (READONLY) :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } >FLASH

  .rodata (READONLY) :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  .ARM.extab (READONLY) :
  {
    . = ALIGN(4);
    *(.ARM.extab* .gnu.linkonce.armextab.*)
    . = ALIGN(4);
  } >FLASH

  .ARM (READONLY) :
  {
    . = ALIGN(4);
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
    . = ALIGN(4);
  } >FLASH

  .preinit_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .init_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
    . = ALIGN(4);
  } >FLASH

  .fini_array (READONLY) :
  {
    . = ALIGN(4);
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
    . = ALIGN(4);
  } >FLASH

  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  .noinit (NOLOAD) :
  {
    . = ALIGN(8);
    . = . + _Fault_Stack_Size;
    _fault_stack_top = .;
    KEEP(*(.noinit*))
    . = ALIGN(4);
  } >NOINIT

  .ARM.attributes 0 : { *(.ARM.attributes) }
}

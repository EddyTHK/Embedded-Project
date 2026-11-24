MEMORY { FLASH (rx) : ORIGIN = 0x10000000, LENGTH = 2M
         RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 200K }
ENTRY(legacy_telemetry_json)
SECTIONS {
  .text : { *(.text*) *(.rodata*) } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .data : { *(.data*) } > RAM AT > FLASH
  .bss  : { *(.bss*) *(COMMON) } > RAM
  . = ALIGN(8); __heap_start = .; . += 16K; __heap_end = .;
}

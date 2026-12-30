ENTRY(_start)
SECTIONS
{
  . = 0x101000;
  .text : { *(.text*) }
  .data : { *(.data*) }
}

/* Arm's MPS2 AN500, a Cortex-M7 that `qemu-system-arm -machine mps2-an500` emulates. The RAM is its PSRAM, because a filter that
   goes back in time doesn't fit into the 4 MB at 0x20000000 as often as it is copied. */
MEMORY
{
  FLASH : ORIGIN = 0x00000000, LENGTH = 4M
  RAM   : ORIGIN = 0x60000000, LENGTH = 16M
}

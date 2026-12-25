/* Arm's MPS2 AN500, a Cortex-M7 that `qemu-system-arm -machine mps2-an500` emulates. It has more memory than this. The
   lengths are those of the STM32H743, so that what doesn't fit there doesn't fit here. */
MEMORY
{
  FLASH : ORIGIN = 0x00000000, LENGTH = 2M
  RAM   : ORIGIN = 0x20000000, LENGTH = 512K
}

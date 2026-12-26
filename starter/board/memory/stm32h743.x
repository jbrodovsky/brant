/* STM32H743 with 2 MB of flash (the ending "I", as on ST's Nucleo-H743ZI2). The RAM is the AXI SRAM. The faster DTCM at
   0x20000000 has only 128 kB, and the simulated flight needs 223 kB of stack. */
MEMORY
{
  FLASH : ORIGIN = 0x08000000, LENGTH = 2M
  RAM   : ORIGIN = 0x24000000, LENGTH = 512K
}

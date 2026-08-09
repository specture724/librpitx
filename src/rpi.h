#include <stdint.h>
#include <stdbool.h>

unsigned get_dt_ranges(const char *filename, unsigned offset);
uint64_t bcm_host_get_peripheral_address(void);
unsigned bcm_host_get_sdram_address(void);

// True on the Raspberry Pi 5, where the peripherals live in the RP1 south
// bridge and none of the BCM2835 PLL/PWM/PCM/DMA register offsets apply.
bool host_is_rp1(void);

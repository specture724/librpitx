#include "stdint.h"
#include <cstdio>
#include <unistd.h>

static unsigned get_dt_ranges(const char *filename, unsigned offset)
{
   unsigned address = ~0;
   FILE *fp = fopen(filename, "rb");
   if (fp)
   {
      unsigned char buf[4];
      fseek(fp, offset, SEEK_SET);
      if (fread(buf, 1, sizeof buf, fp) == sizeof buf)
         address = buf[0] << 24 | buf[1] << 16 | buf[2] << 8 | buf[3] << 0;
      fclose(fp);
   }
   return address;
}

bool host_is_rp1(void)
{
   // Raspberry Pi 5: the RP1 I/O controller hangs off the PCIe root complex
   // instead of being described by a plain /proc/device-tree/soc node.
   return access("/proc/device-tree/axi/pcie@1000120000/rp1", R_OK) == 0;
}

uint64_t bcm_host_get_peripheral_address(void)
{
   // Raspberry Pi 5: the RP1 I/O controller is at 0x1F00000000 and is not
   // described by a plain /proc/device-tree/soc node.
   if (host_is_rp1())
      return 0x1F00000000ULL;

   unsigned address = get_dt_ranges("/proc/device-tree/soc/ranges", 4);
   if (address == 0)
      address = get_dt_ranges("/proc/device-tree/soc/ranges", 8);
   return address == ~0u ? 0x20000000 : address;
}

unsigned bcm_host_get_sdram_address(void)
{
    unsigned address = get_dt_ranges("/proc/device-tree/axi/vc_mem/reg", 8);
    return address == ~0u ? 0x40000000 : address;
}

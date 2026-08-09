#include "pio_rp1_helper.h"
#include <errno.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>

#ifdef PIO_RP1_STUB
/* Not a Raspberry Pi 5: no /dev/pio0, no rp1-pio kernel header. */
int pio_rp1_setup(pio_rp1_t *h)
{
	h->fd = -1;
	h->ok = 0;
	fprintf(stderr, "pio_rp1: /dev/pio0 not available (not a Raspberry Pi 5?)\n");
	return -1;
}
void pio_rp1_enable(pio_rp1_t *h) { (void)h; }
void pio_rp1_disable(pio_rp1_t *h) { (void)h; }
int pio_rp1_feed(pio_rp1_t *h, const uint32_t *words, size_t count)
{
	(void)h; (void)words; (void)count;
	return -1;
}
void pio_rp1_drain(pio_rp1_t *h) { (void)h; }
void pio_rp1_close(pio_rp1_t *h) { h->fd = -1; h->ok = 0; }
#else

typedef unsigned int uint;
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef uint64_t dma_addr_t;
typedef _Bool bool;
#ifndef true
#define true 1
#define false 0
#endif
#define WARN_ON(x) ((void)0)
#include <linux/pio_rp1.h>

#define OUT_GPIO 4

static uint16_t prog[RP1_PIO_INSTRUCTION_COUNT];

/* Keep the RP1 PCIe link in L0 while transmitting: with ASPM L1 enabled
 * the link idles into L1 and MMIO reads stall for ~20 ms each, which
 * wrecks any live-level verification. The pcie_aspm policy can be
 * switched at runtime and is fully reversible (echo powersave). */
static void force_aspm_performance(void)
{
	FILE *f = fopen("/sys/module/pcie_aspm/parameters/policy", "w");
	if (!f) {
		fprintf(stderr, "pio_rp1: cannot set pcie_aspm policy: %s\n",
			strerror(errno));
		return;
	}
	if (fputs("performance", f) == EOF)
		fprintf(stderr, "pio_rp1: failed to set pcie_aspm policy\n");
	else
		fprintf(stderr, "pio_rp1: forced PCIe ASPM to performance "
			"(RP1 link stays in L0)\n");
	fclose(f);
}

static void build_program(void)
{
	prog[0]  = pio_encode_pull(false, true);
	prog[1]  = pio_encode_in(pio_osr, 32);
	prog[2]  = pio_encode_mov(pio_y, pio_osr);
	prog[3]  = pio_encode_pull(false, true);
	prog[4]  = pio_encode_mov(pio_x, pio_osr);
	prog[5]  = pio_encode_set(pio_pins, 1);
	prog[6]  = pio_encode_jmp_y_dec(6);
	prog[7]  = pio_encode_mov(pio_y, pio_isr);
	prog[8]  = pio_encode_set(pio_pins, 0);
	prog[9]  = pio_encode_jmp_x_dec(11);
	prog[10] = pio_encode_jmp(0);
	prog[11] = pio_encode_jmp_y_dec(11);
	prog[12] = pio_encode_mov(pio_y, pio_isr);
	prog[13] = pio_encode_set(pio_pins, 1);
	prog[14] = pio_encode_jmp_x_dec(6);
	prog[15] = pio_encode_jmp(0);
}

int pio_rp1_setup(pio_rp1_t *h)
{
	build_program();
	force_aspm_performance();
	h->fd = open("/dev/pio0", O_RDWR);
	h->ok = 0;
	if (h->fd < 0) {
		fprintf(stderr, "pio_rp1: cannot open /dev/pio0: %s\n",
			strerror(errno));
		return -1;
	}
	struct rp1_pio_add_program_args ap;
	memset(&ap, 0, sizeof(ap));
	ap.num_instrs = 16;
	ap.origin = RP1_PIO_ORIGIN_ANY;
	memcpy(ap.instrs, prog, 16 * sizeof(uint16_t));
	int r = ioctl(h->fd, PIO_IOC_ADD_PROGRAM, &ap);
	if (r < 0) {
		perror("pio_rp1 ADD_PROGRAM");
		close(h->fd);
		h->fd = -1;
		return -1;
	}
	struct rp1_pio_sm_claim_args cl = { .mask = 1 };
	if (ioctl(h->fd, PIO_IOC_SM_CLAIM, &cl)) {
		perror("pio_rp1 SM_CLAIM");
		close(h->fd);
		h->fd = -1;
		return -1;
	}
	struct rp1_gpio_init_args gi = { .gpio = OUT_GPIO };
	ioctl(h->fd, PIO_IOC_GPIO_INIT, &gi);
	struct rp1_gpio_set_function_args gf = { .gpio = OUT_GPIO,
						  .fn = GPIO_FUNC_PIO };
	ioctl(h->fd, PIO_IOC_GPIO_SET_FUNCTION, &gf);
	pio_sm_config c = pio_get_default_sm_config();
	sm_config_set_set_pins(&c, OUT_GPIO, 1);
	struct rp1_pio_sm_init_args si = { .sm = 0, .initial_pc = (uint16_t)r,
					   .config = c };
	ioctl(h->fd, PIO_IOC_SM_INIT, &si);
	struct rp1_pio_sm_set_pindirs_args pd = { .sm = 0,
						  .dirs = 1u << OUT_GPIO,
						  .mask = 1u << OUT_GPIO };
	ioctl(h->fd, PIO_IOC_SM_SET_PINDIRS, &pd);
	struct rp1_pio_sm_config_xfer32_args cx = { .sm = 0,
						    .dir = PIO_DIR_TO_SM,
						    .buf_size = 1024,
						    .buf_count = 4 };
	if (ioctl(h->fd, PIO_IOC_SM_CONFIG_XFER32, &cx)) {
		perror("pio_rp1 CONFIG_XFER32");
		close(h->fd);
		h->fd = -1;
		return -1;
	}
	/* The default FIFO_THRESHOLD (4) makes the DMA start a 4-word burst
	 * while fewer than 4 FIFO slots are actually free (DREQ/bus latency):
	 * the burst overruns the 8-word TX FIFO and drops words, so the SM
	 * consumes a corrupted stream at ~2x speed. With THRESHOLD=0 the DREQ
	 * only fires when the FIFO is empty and a 4-word burst always fits.
	 * Verified: a 256-word feed of (P=4997, X=25) paces exactly (80 ms). */
	struct rp1_pio_sm_set_dmactrl_args da = { .sm = 0, .is_tx = 1,
						   .ctrl = 0x80000100u };
	if (ioctl(h->fd, PIO_IOC_SM_SET_DMACTRL, &da) < 0)
		perror("pio_rp1 SET_DMACTRL");
	h->ok = 1;
	return 0;
}

void pio_rp1_enable(pio_rp1_t *h)
{
	if (!h->ok)
		return;
	struct rp1_pio_sm_set_enabled_args en = { .mask = 1, .enable = 1 };
	if (ioctl(h->fd, PIO_IOC_SM_SET_ENABLED, &en))
		perror("pio_rp1 SET_ENABLED");
}

void pio_rp1_disable(pio_rp1_t *h)
{
	if (!h->ok)
		return;
	struct rp1_pio_sm_set_enabled_args en = { .mask = 1, .enable = 0 };
	ioctl(h->fd, PIO_IOC_SM_SET_ENABLED, &en);
}

int pio_rp1_feed(pio_rp1_t *h, const uint32_t *words, size_t count)
{
	if (!h->ok || count == 0)
		return -1;
	struct rp1_pio_sm_xfer_data32_args xd = {
		.sm = 0, .dir = PIO_DIR_TO_SM,
		.data_bytes = (uint32_t)(count * sizeof(uint32_t)),
		.data = (void *)words,
	};
	if (ioctl(h->fd, PIO_IOC_SM_XFER_DATA32, &xd) < 0) {
		perror("pio_rp1 XFER_DATA32");
		return -1;
	}
	return 0;
}

void pio_rp1_drain(pio_rp1_t *h)
{
	if (!h->ok)
		return;
	uint32_t tail[4] = { 20000, 2, 20000, 2 };
	pio_rp1_enable(h);
	pio_rp1_feed(h, tail, 4);
	usleep(200000);
}

void pio_rp1_close(pio_rp1_t *h)
{
	if (h->fd >= 0)
		close(h->fd);
	h->fd = -1;
	h->ok = 0;
}

#endif

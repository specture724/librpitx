#include "pio_rp1_helper.h"
#include "tx0.h"
#include <errno.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <pthread.h>

#ifdef PIO_RP1_STUB
/* Not a Raspberry Pi 5: no /dev/pio0, no rp1-pio kernel header. */
int pio_rp1_setup(pio_rp1_t *h)
{
	h->fd = -1;
	h->ok = 0;
	fprintf(stderr, "pio_rp1: /dev/pio0 not available (not a Raspberry Pi 5?)\n");
	return -1;
}
int pio_rp1_setup_am(pio_rp1_t *h)
{
	return pio_rp1_setup(h);
}
void pio_rp1_enable(pio_rp1_t *h) { (void)h; }
int pio_rp1_disable(pio_rp1_t *h) { (void)h; return -1; }
int pio_rp1_feed(pio_rp1_t *h, const uint32_t *words, size_t count)
{
	(void)h; (void)words; (void)count;
	return -1;
}
int pio_rp1_drain(pio_rp1_t *h, uint64_t ns) { (void)h; (void)ns; return -1; }
int pio_rp1_close(pio_rp1_t *h) { h->fd = -1; h->ok = 0; return 0; }
double pio_rp1_setup_phase(pio_rp1_t *h, double serial_hz, int gpio)
{
	(void)serial_hz; (void)gpio;
	return pio_rp1_setup(h);
}
double pio_rp1_setup_dvb(pio_rp1_t *h, double serial_hz, int gpio, const pio_repeat_t *pattern)
{
	(void)pattern;
	return pio_rp1_setup_phase(h, serial_hz, gpio);
}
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
#ifdef RP1_INTERNAL_TEST
// 测试程序必须链接这个标记，禁止误用连接引脚的库。
const int rp1_internal_pin_count = 0;
#define PIN_COUNT rp1_internal_pin_count
#else
#define PIN_COUNT 1
#endif

static uint16_t prog[RP1_PIO_INSTRUCTION_COUNT];

// 不改全局 PCIe 省电策略。确认状态机和 DMA 都就绪后才接通引脚。
static int connect_output(pio_rp1_t *h, unsigned gpio)
{
	if (!PIN_COUNT) {
		h->pin_mask = 0;
		h->ok = 1;
		return 0;
	}
	struct rp1_gpio_init_args gi = { .gpio = gpio };
	struct rp1_gpio_set_function_args gf = { .gpio = gpio, .fn = GPIO_FUNC_PIO };
	struct rp1_pio_sm_set_pindirs_args pd = { .sm = 0, .mask = 1u << gpio };
	if (ioctl(h->fd, PIO_IOC_SM_SET_PINDIRS, &pd) < 0 ||
	    ioctl(h->fd, PIO_IOC_GPIO_INIT, &gi) < 0 ||
	    ioctl(h->fd, PIO_IOC_GPIO_SET_FUNCTION, &gf) < 0) {
		perror("pio_rp1 GPIO");
		pio_rp1_close(h);
		return -1;
	}
	pd.dirs = pd.mask;
	h->pin_mask = pd.mask;
	h->ok = 1;
	if (ioctl(h->fd, PIO_IOC_SM_SET_PINDIRS, &pd) < 0) {
		perror("pio_rp1 output");
		pio_rp1_close(h);
		return -1;
	}
	return 0;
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
	prog[10] = pio_encode_jmp(16);
	prog[11] = pio_encode_jmp_y_dec(11);
	prog[12] = pio_encode_mov(pio_y, pio_isr);
	prog[13] = pio_encode_set(pio_pins, 1);
	prog[14] = pio_encode_jmp_x_dec(6);
	prog[15] = pio_encode_jmp(0);
	// 第 8 条已拉低引脚。低电平入口与高电平入口等长。
	memcpy(prog + 16, prog, 5 * sizeof(*prog));
	prog[21] = pio_encode_jmp(11);
}

int pio_rp1_setup(pio_rp1_t *h)
{
	h->frame_words = 2;
	build_program();
	h->fd = open("/dev/pio0", O_RDWR);
	h->ok = 0;
	if (h->fd < 0) {
		fprintf(stderr, "pio_rp1: cannot open /dev/pio0: %s\n",
			strerror(errno));
		return -1;
	}
	struct rp1_pio_add_program_args ap;
	memset(&ap, 0, sizeof(ap));
	ap.num_instrs = 22;
	ap.origin = RP1_PIO_ORIGIN_ANY;
	memcpy(ap.instrs, prog, ap.num_instrs * sizeof(uint16_t));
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
	pio_sm_config c = pio_get_default_sm_config();
	sm_config_set_set_pins(&c, OUT_GPIO, PIN_COUNT);
	struct rp1_pio_sm_init_args si = { .sm = 0, .initial_pc = (uint16_t)r,
					   .config = c };
	if (ioctl(h->fd, PIO_IOC_SM_INIT, &si) < 0) {
		perror("pio_rp1 SM_INIT");
		pio_rp1_close(h);
		return -1;
	}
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
	if (ioctl(h->fd, PIO_IOC_SM_SET_DMACTRL, &da) < 0) {
		perror("pio_rp1 SET_DMACTRL");
		pio_rp1_close(h);
		return -1;
	}
	return connect_output(h, OUT_GPIO);
}

/* 三字样本：A 为 0 静音，1 从低电平继续，2 从高电平开始。
 *   有载波时走 0..6、8、9..10 或 28..29，再加末尾跳转，共 11 + (X+1)*(P+4)。
 *   静音时总周期为 12 + X*(P+4)。
 * Absolute jump targets are handled by the rp1-pio firmware (verified). */
static uint16_t am_prog[RP1_PIO_INSTRUCTION_COUNT];

static void build_am_program(void)
{
	memset(am_prog, 0, sizeof(am_prog));
	am_prog[0]  = pio_encode_pull(false, true);   /* P */
	am_prog[1]  = pio_encode_in(pio_osr, 32);     /* ISR = P */
	am_prog[2]  = pio_encode_pull(false, true);
	am_prog[3]  = pio_encode_mov(pio_x, pio_osr);
	am_prog[4]  = pio_encode_pull(false, true);
	am_prog[5]  = pio_encode_mov(pio_y, pio_osr);
	am_prog[6]  = pio_encode_jmp_y_dec(8);
	am_prog[7]  = pio_encode_jmp(21);
	am_prog[8]  = pio_encode_jmp_not_y(28);
	am_prog[9]  = pio_encode_mov(pio_y, pio_isr);
	am_prog[10] = pio_encode_set(pio_pins, 1);
	am_prog[11] = pio_encode_jmp_y_dec(11);
	am_prog[12] = pio_encode_mov(pio_y, pio_isr);
	am_prog[13] = pio_encode_set(pio_pins, 0);
	am_prog[14] = pio_encode_jmp_x_dec(16);
	am_prog[15] = pio_encode_jmp(0);
	am_prog[16] = pio_encode_jmp_y_dec(16);
	am_prog[17] = pio_encode_mov(pio_y, pio_isr);
	am_prog[18] = pio_encode_set(pio_pins, 1);
	am_prog[19] = pio_encode_jmp_x_dec(11);
	am_prog[20] = pio_encode_jmp(0);
	/* silence */
	am_prog[21] = pio_encode_set(pio_pins, 0);
	am_prog[22] = pio_encode_mov(pio_y, pio_isr); /* Y = P */
	am_prog[23] = pio_encode_jmp_x_dec(25);
	am_prog[24] = pio_encode_jmp(0);              /* sample done */
	am_prog[25] = pio_encode_jmp_y_dec(25);       /* P+1 个周期 */
	am_prog[26] = pio_encode_mov(pio_y, pio_isr); /* reload Y = P */
	am_prog[27] = pio_encode_jmp(23);
	am_prog[28] = pio_encode_mov(pio_y, pio_isr);
	am_prog[29] = pio_encode_jmp(16);
}

int pio_rp1_setup_am(pio_rp1_t *h)
{
	h->frame_words = 3;
	build_am_program();
	h->fd = open("/dev/pio0", O_RDWR);
	h->ok = 0;
	if (h->fd < 0) {
		fprintf(stderr, "pio_rp1: cannot open /dev/pio0: %s\n",
			strerror(errno));
		return -1;
	}
	struct rp1_pio_add_program_args ap;
	memset(&ap, 0, sizeof(ap));
	ap.num_instrs = 30;
	ap.origin = RP1_PIO_ORIGIN_ANY;
	memcpy(ap.instrs, am_prog, ap.num_instrs * sizeof(uint16_t));
	int r = ioctl(h->fd, PIO_IOC_ADD_PROGRAM, &ap);
	if (r < 0) {
		perror("pio_rp1 ADD_PROGRAM (AM)");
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
	pio_sm_config c = pio_get_default_sm_config();
	sm_config_set_set_pins(&c, OUT_GPIO, PIN_COUNT);
	struct rp1_pio_sm_init_args si = { .sm = 0, .initial_pc = (uint16_t)r,
					   .config = c };
	if (ioctl(h->fd, PIO_IOC_SM_INIT, &si) < 0) {
		perror("pio_rp1 SM_INIT");
		pio_rp1_close(h);
		return -1;
	}
	struct rp1_pio_sm_config_xfer32_args cx = { .sm = 0,
						    .dir = PIO_DIR_TO_SM,
						    .buf_size = 1024,
						    .buf_count = 4 };
	if (ioctl(h->fd, PIO_IOC_SM_CONFIG_XFER32, &cx)) {
		perror("pio_rp1 CONFIG_XFER32 (AM)");
		close(h->fd);
		h->fd = -1;
		return -1;
	}
	struct rp1_pio_sm_set_dmactrl_args da = { .sm = 0, .is_tx = 1,
						   .ctrl = 0x80000100u };
	if (ioctl(h->fd, PIO_IOC_SM_SET_DMACTRL, &da) < 0) {
		perror("pio_rp1 SET_DMACTRL");
		pio_rp1_close(h);
		return -1;
	}
	return connect_output(h, OUT_GPIO);
}

void pio_rp1_enable(pio_rp1_t *h)
{
	if (!h->ok)
		return;
	struct rp1_pio_sm_set_enabled_args en = { .mask = 1, .enable = 1 };
	if (ioctl(h->fd, PIO_IOC_SM_SET_ENABLED, &en) < 0) {
		perror("pio_rp1 SET_ENABLED");
		pio_rp1_close(h);
	}
}

int pio_rp1_disable(pio_rp1_t *h)
{
	if (!h->ok)
		return -1;
	if (h->frame_words == 1 && h->stream >= 0) {
		close(h->stream);
		h->stream = -1;
	}
	struct rp1_pio_sm_set_enabled_args en = { .mask = 1, .enable = 0 };
	if (ioctl(h->fd, PIO_IOC_SM_SET_ENABLED, &en) < 0) {
		perror("pio_rp1 disable");
		return -1;
	}
	return 0;
}

int pio_rp1_feed(pio_rp1_t *h, const uint32_t *words, size_t count)
{
	if (!h->ok) return -1;
	if (!words || !pio_rp1_valid_batch(h->frame_words, count)) {
		fprintf(stderr, "pio_rp1: invalid DMA batch\n");
		pio_rp1_disable(h);
		pio_rp1_close(h);
		return -1;
	}
	struct rp1_pio_sm_xfer_data32_args xd = {
		.sm = 0, .dir = PIO_DIR_TO_SM,
		.data_bytes = (uint32_t)(count * sizeof(uint32_t)),
		.data = (void *)words,
	};
	// 驱动在等待 DMA 缓冲区时可能被信号打断，提交结果无法靠重试判定。
	// 仅在本线程提交这一批数据时推迟退出信号，随后恢复原有信号掩码。
	sigset_t stop, saved;
	sigemptyset(&stop);
	sigaddset(&stop, SIGINT);
	sigaddset(&stop, SIGTERM);
	sigaddset(&stop, SIGHUP);
	sigaddset(&stop, SIGPIPE);
	int error = pthread_sigmask(SIG_BLOCK, &stop, &saved);
	if (!error) {
		int result;
		if (h->frame_words == 1 && h->stream >= 0) {
			ssize_t bytes = write(h->stream, words, xd.data_bytes);
			result = bytes < 0 ? -1 : bytes != xd.data_bytes;
		} else {
			result = ioctl(h->fd, PIO_IOC_SM_XFER_DATA32, &xd);
		}
		int issue = result < 0 ? errno : result ? EIO : 0;
		error = pthread_sigmask(SIG_SETMASK, &saved, NULL);
		if (issue) error = issue;
	}
	if (error) {
		errno = error;
		perror("pio_rp1 XFER_DATA32");
		pio_rp1_disable(h);
		pio_rp1_close(h);
		return -1;
	}
	return 0;
}

int pio_rp1_drain(pio_rp1_t *h, uint64_t max_sample_ns)
{
	if (!h->ok || !max_sample_ns || max_sample_ns > 10000000000ULL)
		return -1;
	if (h->frame_words == 1 && h->stream >= 0) {
		int status;
		do status = fsync(h->stream); while (status < 0 && errno == EINTR);
		int saved = errno;
		close(h->stream);
		h->stream = -1;
		if (status < 0) { errno = saved; return -1; }
	}
	// 6.18 驱动允许四个 DMA 缓冲区排队。连续确认 FIFO 为空，等末帧执行完毕。
	const uint64_t frames = h->frame_words == 1 ? PIO_RP1_SERIAL_WORDS : 256 / h->frame_words;
	const uint64_t budget = (4 * frames + 10) * max_sample_ns + 20000000;
	struct timespec start, now;
	if (clock_gettime(CLOCK_MONOTONIC, &start)) return -1;
	int empty = 0;
	for (;;) {
		struct rp1_pio_sm_fifo_state_args state = { .sm = 0, .tx = 1 };
		int result = ioctl(h->fd, PIO_IOC_SM_FIFO_STATE, &state);
		if (result < 0)
			return -1;
		if (result && result != (int)sizeof(state)) {
			errno = EIO;
			return -1;
		}
		if (state.empty && empty) return 0;
		empty = state.empty;
		if (clock_gettime(CLOCK_MONOTONIC, &now)) return -1;
		uint64_t elapsed = (now.tv_sec - start.tv_sec) * 1000000000LL +
			now.tv_nsec - start.tv_nsec;
		if (elapsed > budget) break;
		uint64_t ns = max_sample_ns + 100000;
		struct timespec delay = { ns / 1000000000, ns % 1000000000 };
		while (nanosleep(&delay, &delay) < 0)
			if (errno != EINTR) return -1;
	}
	errno = ETIMEDOUT;
	return -1;
}

int pio_rp1_close(pio_rp1_t *h)
{
	int result = 0;
	if (h->frame_words == 1 && h->stream >= 0) {
		if (close(h->stream)) result = -1;
		h->stream = -1;
	}
	if (h->ok && h->fd >= 0 && h->pin_mask) {
		struct rp1_pio_sm_set_pindirs_args pd = { .sm = 0, .mask = h->pin_mask };
		if (ioctl(h->fd, PIO_IOC_SM_SET_PINDIRS, &pd) < 0) {
			perror("pio_rp1 release output");
			result = -1;
		}
		// 关闭状态机输出后解除引脚复用，释放 GPIO 给其他程序。
		struct rp1_gpio_set_function_args gf = {
			.gpio = __builtin_ctz(h->pin_mask), .fn = GPIO_FUNC_NULL
		};
		if (ioctl(h->fd, PIO_IOC_GPIO_SET_FUNCTION, &gf) < 0) {
			perror("pio_rp1 release function");
			result = -1;
		}
		struct rp1_gpio_set_args input = { .gpio = gf.gpio, .value = 0 };
		if (ioctl(h->fd, PIO_IOC_GPIO_SET_INPUT_ENABLED, &input) < 0) {
			perror("pio_rp1 release input");
			result = -1;
		}
		h->pin_mask = 0;
	}
	if (h->fd >= 0 && close(h->fd) < 0)
		result = -1;
	h->fd = -1;
	h->ok = 0;
	return result;
}

#endif

#ifndef PIO_RP1_STUB
/*
 * Phase modulator.
 *
 * The BCM2835 path clocks the PWM serialiser at carrier * phases and shifts
 * out a repeating pattern (0xCCCCCCCC for QPSK, i.e. 1100 1100...), so the
 * pin toggles every two serial bits and rotating the word by one bit moves
 * the waveform a quarter cycle. The PIO does the same thing with a one
 * instruction program: `out pins, 1` with autopull at 32 bits shifts one bit
 * per cycle straight from the DMA stream.
 */
static double setup_serial(pio_rp1_t *h, double serial_hz, int gpio, const pio_repeat_t *pattern)
{
	const bool dvb = pattern != NULL;
	const bool repeat = dvb && pattern->steps;
	if (repeat && ((pattern->steps != 4 && pattern->steps != 12) ||
		       !pattern->repeats || pattern->repeats > 32)) return -1;
	h->stream = -1;
	if (gpio < 0 || gpio >= 32 || !isfinite(serial_hz) || serial_hz <= 0)
		return -1;
	h->frame_words = 1;
	h->fd = open("/dev/pio0", O_RDWR);
	h->ok = 0;
	if (h->fd < 0) {
		fprintf(stderr, "pio_rp1: cannot open /dev/pio0: %s\n",
			strerror(errno));
		return -1;
	}

	struct rp1_pio_add_program_args ap;
	memset(&ap, 0, sizeof(ap));
	ap.origin = RP1_PIO_ORIGIN_ANY;
	unsigned entry = 0;
	if (repeat) {
		// OUT PC 按绝对地址跳转。零填充只输出低电平。
		ap.origin = 0;
		unsigned n = 8;
		for (unsigned q = 0; q < 2; ++q) {
			unsigned retry = n++;
			ap.instrs[retry] = pio_encode_jmp(n) | pio_encode_delay(3);
			ap.instrs[2+q] = pio_encode_jmp(n);
			unsigned ticks = 0;
			bool inverted = false;
			for (unsigned i = 1; i <= pattern->steps; ++i) {
				ticks += pattern->delay[i-1];
				if (i < pattern->steps && (i & 1) != q) continue;
				// 两条路径均用五个周期完成计数和跳转。
				if (i == pattern->steps) ticks -= 5;
				if (!ticks || ticks > 32) {
					pio_rp1_close(h);
					return -1;
				}
				ap.instrs[n++] = (inverted ? pio_encode_mov_not(pio_pins, pio_x) :
						pio_encode_mov(pio_pins, pio_x)) | pio_encode_delay(ticks-1);
				inverted = !inverted;
				ticks = 0;
			}
			ap.instrs[n++] = pio_encode_jmp_y_dec(retry);
			entry = n;
			ap.instrs[n++] = pio_encode_out(pio_x, 1);
			ap.instrs[n++] = pio_encode_set(pio_y, pattern->repeats-1);
			ap.instrs[n++] = pio_encode_out(pio_pc, 3);
		}
		ap.instrs[0] = pio_encode_mov(pio_pins, pio_null) | pio_encode_delay(31);
		ap.instrs[1] = pio_encode_jmp(entry) | pio_encode_delay(31);
		for (unsigned i = 4; i < 8; ++i) ap.instrs[i] = pio_encode_jmp(0);
		ap.num_instrs = n;
	} else {
		ap.instrs[0] = pio_encode_out(pio_pins, 1);
		ap.num_instrs = 1;
	}
	int r = ioctl(h->fd, PIO_IOC_ADD_PROGRAM, &ap);
	if (r < 0) {
		perror("pio_rp1 ADD_PROGRAM (phase)");
		close(h->fd); h->fd = -1;
		return -1;
	}

	struct rp1_pio_sm_claim_args cl = { .mask = 1 };
	if (ioctl(h->fd, PIO_IOC_SM_CLAIM, &cl)) {
		perror("pio_rp1 SM_CLAIM");
		close(h->fd); h->fd = -1;
		return -1;
	}

	// DVB 的 2.5 分频在每个 32 位输出字内恰好经过 80 个时钟周期。
	double div = PIO_RP1_CLOCK_HZ / serial_hz;
	if (div < 1.0)
		div = 1.0;
	if (div > 65535.0)
		div = 65535.0;
	/* round the divider *up*, so the serial rate never exceeds the rate the
	 * caller said it can keep fed - overshooting means carrier dropouts */
	double divisor = dvb ? ceil(2 * div - 1e-9) / 2 : ceil(div - 1e-9);
	uint16_t div_int = (uint16_t)divisor;
	uint8_t div_frac = divisor == div_int ? 0 : 128;
	double actual = PIO_RP1_CLOCK_HZ / divisor;

	pio_sm_config c = pio_get_default_sm_config();
	sm_config_set_out_pins(&c, gpio, PIN_COUNT);
	sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
	/* MSB first so a left rotation of the word advances the phase */
	sm_config_set_out_shift(&c, false, true, 32);
	sm_config_set_clkdiv_int_frac(&c, div_int, div_frac);
	sm_config_set_wrap(&c, r, r + ap.num_instrs - 1);

	struct rp1_pio_sm_init_args si = { .sm = 0, .initial_pc = (uint16_t)(r + entry),
					   .config = c };
	if (ioctl(h->fd, PIO_IOC_SM_INIT, &si) < 0) {
		perror("pio_rp1 SM_INIT");
		pio_rp1_close(h);
		return -1;
	}

	/* Bigger buffers than the other backends: this streams the carrier
	 * itself, ~25 MB/s at 200 Mbit/s, and small buffers cannot keep up. */
	struct rp1_pio_sm_config_xfer32_args cx = { .sm = 0,
						    .dir = PIO_DIR_TO_SM,
						    .buf_size = PIO_RP1_SERIAL_WORDS * sizeof(uint32_t),
						    .buf_count = 4 };
	if (dvb) {
		h->stream = open("/dev/rpitx-tx0", O_WRONLY | O_CLOEXEC);
		if (h->stream < 0) {
			perror("DVB: /dev/rpitx-tx0");
			pio_rp1_close(h);
			return -1;
		}
		if (repeat && ioctl(h->stream, RPITX_TX0_PACKED)) {
			perror("DVB: reload the matching rpitx_tx0 module");
			pio_rp1_close(h);
			return -1;
		}
	} else if (ioctl(h->fd, PIO_IOC_SM_CONFIG_XFER32, &cx)) {
		perror("pio_rp1 CONFIG_XFER32 (phase)");
		close(h->fd); h->fd = -1;
		return -1;
	}
	// DVB 每次向合并 FIFO 提交四个字，保留一个字的余量。
	struct rp1_pio_sm_set_dmactrl_args da = { .sm = 0, .is_tx = 1,
						   .ctrl = dvb ? 0x80000103u : 0x80000100u };
	if (ioctl(h->fd, PIO_IOC_SM_SET_DMACTRL, &da) < 0) {
		perror("pio_rp1 SET_DMACTRL");
		pio_rp1_close(h);
		return -1;
	}
	return connect_output(h, gpio) < 0 ? -1 : actual;
}

double pio_rp1_setup_phase(pio_rp1_t *h, double serial_hz, int gpio)
{
	return setup_serial(h, serial_hz, gpio, NULL);
}

double pio_rp1_setup_dvb(pio_rp1_t *h, double serial_hz, int gpio, const pio_repeat_t *pattern)
{
	return setup_serial(h, serial_hz, gpio, pattern);
}
#endif

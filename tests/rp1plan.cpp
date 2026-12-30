#include <librpitx/rpitxbackend.h>
#include <librpitx/piophasedmasync.h>
#include <librpitx/piofmdmasync.h>
#include <librpitx/pioamdmasync.h>
#include <librpitx/pioiqdmasync.h>
#include <librpitx/pllburst.h>
#include <librpitx/gpio.h>
#include <cassert>
#include <cstdio>
#include <initializer_list>

using rp1::Wave;

static void timing()
{
	for (unsigned hz : {5000000u, 15000000u}) {
		auto pattern = phase_pattern(hz, 500000);
		assert(pattern.steps && pattern.steps <= 12);
		unsigned ticks = 0;
		for (unsigned i = 0; i < pattern.steps; ++i)
			ticks += pattern.delay[i];
		assert(pattern.delay[pattern.steps-1] >= 6);
		assert(ticks * pattern.repeats == 400);
		assert(pattern.steps * pattern.repeats == 4 * hz / 500000);
		unsigned edge[24] = {};
		for (unsigned i = 1; i < pattern.steps; ++i)
			edge[i] = edge[i-1] + pattern.delay[i-1];
		for (unsigned i = 0; i < pattern.steps; i += 2) {
			unsigned shift = pattern.steps/4 % 4 == 3 ? 1 : 3;
			unsigned j = (i + shift * pattern.steps/4) % pattern.steps;
			assert((edge[j] + ticks - edge[i]) % ticks == ticks * shift / 4);
		}
	}
	assert(!phase_pattern(17000000, 500000).steps);
	assert(!phase_pattern(15000000, 499999).steps);
	assert(phase_divider_x2(16666666, 500000) == 6);
	assert(phase_divider_x2(16666667, 500000) == 5);
	assert(phase_divider_x2(20000000, 500000) == 5);
	assert(phase_divider_x2(20000001, 500000) == 4);
	assert(phase_divider_x2(25000000, 500000) == 4);
	assert(phase_divider_x2(1000000, 25000000) == 4);
	// 按指令路径独立计数。每次 jmp y-- 包括最后不跳转的一拍。
	for (unsigned p : {1u, 6u, 96u, 4996u})
	{
		for (Wave wave : {Wave::FM, Wave::On, Wave::Off})
		{
			rp1::PioTiming t;
			uint64_t total = 0;
			// 取五秒，使所有分支的固定开销都能被各半周期整除。
			for (int i = 0; i < 40000; ++i)
			{
				uint32_t period, x;
				assert(t.encode(1e8 / (p + 4), 8000, wave, period, x));
				assert(period == p && x >= 1);
				if (wave == Wave::Off)
					total += 8 + 2 + x * (1 + p + 1 + 2) + 2;
				else
					total += (wave == Wave::FM ? 6 : 10) + (x + 1) * (p + 1 + 3) + 1;
				assert(std::fabs(double(total) - (i + 1) * 25000) <= (p + 4) * 0.5);
			}
			assert(total == 1000000000);
		}
	}
	rp1::PioTiming t;
	uint32_t p, x;
	for (double bad : {0., -1., 1e-300, double(NAN), double(INFINITY)})
		assert(!t.encode(bad, 8000, Wave::FM, p, x));
	assert(!t.encode(20e6, 0, Wave::FM, p, x));
	assert(!t.encode(20e6, UINT32_MAX, Wave::FM, p, x));
	assert(!t.encode(30e6, 8000, Wave::FM, p, x));
	assert(!t.encode(20000001, 8000, Wave::On, p, x));
	assert(t.encode(20e6, 8000, Wave::FM, p, x) && p == 1);
	timespec deadline = {7, 999999999};
	double residual = 0;
	for (int i = 0; i < 44100; ++i)
		assert(rp1::advance(deadline, 1e9 / 44100, residual));
	assert(deadline.tv_sec == 8 && deadline.tv_nsec == 999999999);
	assert(!rp1::advance(deadline, NAN, residual));
	assert(!rp1::advance(deadline, -1, residual));
}

static void deviation()
{
	for (Wave wave : {Wave::FM, Wave::On, Wave::Off}) {
		rp1::PioTiming t;
		uint64_t total = 0;
		unsigned singles = 0;
		bool high = true;
		const unsigned overhead = wave == Wave::FM ? 7 : wave == Wave::Off ? 12 : 11;
		uint32_t p, x;
		for (int i = 1; i <= 48000; ++i) {
			assert(t.encode(50000 - 7000, 48000, wave, p, x));
			assert(p == 2322);
			unsigned halves = x + (wave != Wave::Off);
			assert(halves == 1 || halves == 2);
			assert(t.gate == (wave == Wave::Off ? 0u : high ? 2u : 1u));
			if (halves == 1) {
				++singles;
				high = !high;
			}
			total += overhead + halves * 2326;
			assert(t.sample_ns == 5 * (overhead + halves * 2326));
			assert(std::fabs(double(total) - i * 2e8 / 48000) <= 1163.001);
		}
		assert(singles && singles < 48000);
		printf("43000 Hz: overhead=%u singles=%u cycles=%llu\n",
		       overhead, singles, (unsigned long long)total);
		// 采样周期恰好容纳一个半周期，再多一拍就必须拒绝。
		t = rp1::PioTiming();
		unsigned half = 4000 - overhead;
		assert(t.encode(1e8 / half, 50000, wave, p, x));
		assert(x == unsigned(wave == Wave::Off));
		assert(!t.encode(1e8 / (half + 1), 50000, wave, p, x));
		assert(t.encode(1e8 / half, 50000, wave, p, x));
		assert(t.gate == unsigned(wave != Wave::Off));
	}
}

static void boundaries()
{
	assert(!rp1::use_serial(999999) && rp1::use_serial(1000000));
	assert(rp1::use_serial(20000000) && !rp1::use_serial(20000001));
	for (uint32_t inc : {1u, 0x40000000u, 0x2b851eb8u, 0xffffffffu}) {
		uint32_t phase = 0xfedcba98;
		for (int n = 0; n < 1000; ++n) {
			uint32_t word = rp1::PhaseWord::block(phase, inc);
			for (unsigned bit = 0; bit < 32; ++bit) {
				phase += inc;
				assert(((word >> (31-bit)) & 1) == (phase >> 31));
			}
		}
	}
	for (unsigned n = 0; n <= 32; ++n) {
		rp1::PhaseWord bits;
		uint32_t word = 0;
		for (unsigned i = 0; i < n; ++i)
			assert(bits.push(0xa53c6781u >> (31 - i), word) == (i == 31));
		assert(bits.take(word) == (n != 0 && n != 32));
		if (n) assert(word == (0xa53c6781u & (UINT32_MAX << (32 - n))));
		assert(!bits.take(word));
	}
	rp1::PioTiming t;
	uint64_t total = 0;
	uint32_t p, x;
	bool high = true;
	for (int i = 1; i <= 48000; ++i) {
		double hz = i % 2 ? 50000 - 7000 : 50000 + 7000;
		bool silent = i % 17 == 0;
		assert(t.encode(hz, 48000, silent ? Wave::Off : Wave::On, p, x));
		assert(p + 4 == (i % 2 ? 2326u : 1754u));
		assert(t.gate == (silent ? 0u : high ? 2u : 1u));
		unsigned halves = x + !silent;
		high = silent || (high != bool(halves % 2));
		total += (silent ? 12 : 11) + halves * (p + 4);
		assert(std::fabs(double(total) - i * 2e8 / 48000) <= 1163.001);
	}
}

template<class Base>
static void rejected(Base &sender)
{
	const Base &status = sender;
	assert(!status.ok());
	assert(sender.stop() < 0);
	assert(!status.ok() && sender.stop() < 0);
}

static void invalid_senders()
{
	// 这些参数在打开设备前必定被拒绝。
	piofmdmasync fm(50000, 0, 0, 0);
	pioamdmasync am(0, 48000, 0, 0);
	pioiqdmasync iq(50000, 0, 0, 0, 0);
	piophasedmasync phase(0, 48000, 4, 0, 0);
	rejected<fmbasesender>(fm);
	rejected<ambasesender>(am);
	rejected<iqbasesender>(iq);
	rejected<phasebasesender>(phase);
	pllfmsender pll_fm(100000000, 0);
	pllamsender pll_am(0, 48000);
	plliqsender pll_iq(100000000, 48000, -1);
	pllfskburst fsk(100000000, 1200, NAN);
	pllookburst ook(100000000, 0);
	pllooktiming timed(0, 1);
	rejected<fmbasesender>(pll_fm);
	rejected<ambasesender>(pll_am);
	rejected<iqbasesender>(pll_iq);
	rejected<fskbasesender>(fsk);
	rejected<ookbasesender>(ook);
	rejected<ooktimingbasesender>(timed);
}

int main()
{
	assert(pio_rp1_valid_batch(1, PIO_RP1_SERIAL_WORDS));
	assert(pio_rp1_valid_batch(1, 262143) && pio_rp1_valid_batch(1, 262144));
	assert(!pio_rp1_valid_batch(1, 262145) && !pio_rp1_valid_batch(1, 462223));
	assert(pio_rp1_valid_batch(1, 462223 + pio_rp1_pad_tail(462223)));
	assert(!pio_rp1_valid_batch(1, PIO_RP1_SERIAL_WORDS + 1));
	assert(pio_rp1_valid_batch(2, 256) && !pio_rp1_valid_batch(2, 255));
	assert(pio_rp1_valid_batch(3, 252) && !pio_rp1_valid_batch(3, 256));
	assert(pio_rp1_valid_batch(3, 3) && !pio_rp1_valid_batch(3, 258));
	assert(!pio_rp1_valid_batch(0, 1) && !pio_rp1_valid_batch(1, SIZE_MAX));
	assert(!pio_rp1_valid_batch(2, 0));
	const unsigned gp0 = RP1_CLK_CTRL_ENABLE | RP1_CLK_GP0_SRC_PLL_SYS;
	const unsigned gp2 = RP1_CLK_CTRL_ENABLE | RP1_CLK_GP2_SRC_PLL_VIDEO;
	assert(rp1::matches_clock(4, 0, gp0, 1));
	assert(rp1::matches_clock(6, 0, gp2, 4));
	assert(!rp1::matches_clock(5, 0, gp2, 7));
	assert(!rp1::matches_clock(4, 0, gp2, 7));
	assert(!rp1::matches_clock(6, 5, gp2, 4));
	assert(!rp1::matches_clock(6, 0, gp2, 1));
	assert(!rp1::matches_clock(4, 0, RP1_CLK_GP0_SRC_PLL_SYS, 1));
	assert(rp1::video_busy(gp2, RP1_PLL_PWR_PD, true, 0));
	assert(rp1::video_busy(0, 0, true, 1));
	assert(rp1::video_busy(0, 0, false, 0));
	assert(!rp1::video_busy(0, RP1_PLL_PWR_PD, false, 0));
	static_assert(RPITX_PIO_MAX_CARRIER == 20e6, "PIO");
	static_assert(PIOPHASE_MAX_CARRIER(4) == 25e6, "DVB");
	assert(!rp1::use_pll(19999999) && !rp1::use_pll(20000000));
	assert(rp1::use_pll(20000001) && rp1::use_pll(25000000));
	assert(rp1::fundamental(150000000) == 50000000);
	assert(rp1::fundamental(300000000) == 100000000);
	for (uint64_t h = 1; h <= 17; h += 2)
	{
		uint64_t edge = h * 100000000;
		assert(rp1::odd_harmonic(edge - 1) == h);
		assert(rp1::odd_harmonic(edge) == h);
		assert(rp1::odd_harmonic(edge + 1) == h + 2);
		assert(rp1::fundamental(edge + 1) <= 100000000);
	}
	assert(rp1::fundamental(UINT64_MAX) <= 100000000);
	assert(!rp1::use_video(50e6, 200e6, false));
	assert(rp1::use_video(100e6, 200e6, false));
	for (double f : {50e6, 50001000., 49999000., 50e6})
		assert(rp1::use_video(f, 200e6, true));
	for (unsigned n = 0; n <= 8; ++n) {
		assert(rp1::am_level(n / 8.0) == n);
		assert(rp1::am_level(-double(n) / 8) == n);
		assert(rp1::iq_level(n / 8.0) == n);
		assert(rp1::spectrum_level(n) == n);
	}
	assert(rp1::am_level(.0625) == 1 && rp1::iq_level(.0625) == 0);
	assert(rp1::am_level(2) == 8 && rp1::iq_level(2) == 8);
	assert(rp1::spectrum_level(-1) == 0 && rp1::spectrum_level(12) == 8);
	for (int y = 0; y < 256; ++y)
		assert(rp1::spectrum_level(y / 64.f) == unsigned((y + 32) / 64));
	timing();
	deviation();
	boundaries();
	invalid_senders();
	puts("PASS: 672000 PIO samples, 44100 deadlines, DMA, phase tails, 10 rejected senders, routing and drive");
}

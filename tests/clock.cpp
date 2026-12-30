#define RP1_INTERNAL_TEST
#include "../src/gpio.cpp"
#include "../src/pllburst.h"
#include <array>
#include <chrono>
#include <algorithm>
#include <vector>
#include <string>
#include <thread>

// 使用本机 slow_sys 作为参考，计数结束后恢复控制寄存器。
static double count_clock(clkgpio &clk, unsigned ref_khz, unsigned counter, unsigned source,
                          unsigned interval = 12)
{
	const unsigned offset = counter * 0x20 / 4;
	auto read = [&](unsigned idx){ return rp1_reg_read(clk.gpioreg, offset + idx); };
	auto write = [&](unsigned idx, unsigned value){ rp1_reg_write(clk.gpioreg, offset + idx, value); };
	if (read(RP1_FC0_SRC) || (read(RP1_FC0_STATUS) & RP1_FC0_STATUS_RUNNING)) return -1;
	std::array<uint32_t, 5> saved;
	for (unsigned i = 0; i < saved.size(); ++i) saved[i] = read(RP1_FC0_REF_KHZ + i);
	write(RP1_FC0_REF_KHZ, ref_khz);
	write(RP1_FC0_MIN_KHZ, 0);
	write(RP1_FC0_MAX_KHZ, 0x1ffffff);
	write(RP1_FC0_DELAY, 7);
	write(RP1_FC0_INTERVAL, interval);
	write(RP1_FC0_SRC, source);
	auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
	double hz = -1;
	while (std::chrono::steady_clock::now() < end) {
		if (read(RP1_FC0_STATUS) & RP1_FC0_STATUS_DONE) {
			hz = read(RP1_FC0_RESULT) * 1000.0 / (1u << RP1_FC0_RESULT_FRAC_SHIFT);
			break;
		}
		if (interval >= 10) usleep(100);
	}
	write(RP1_FC0_SRC, 0);
	while ((read(RP1_FC0_STATUS) & RP1_FC0_STATUS_RUNNING) &&
	       std::chrono::steady_clock::now() < end)
		if (interval >= 10) usleep(100);
	for (unsigned i = 0; i < saved.size(); ++i) write(RP1_FC0_REF_KHZ + i, saved[i]);
	for (unsigned i = 0; i < saved.size(); ++i)
		if (read(RP1_FC0_REF_KHZ + i) != saved[i]) return -1;
	if (read(RP1_FC0_SRC) || (read(RP1_FC0_STATUS) & RP1_FC0_STATUS_RUNNING)) return -1;
	return hz;
}

static bool pager(clkgpio &clk, unsigned ref_khz, int rate)
{
	using namespace std::chrono;
	if (rate != 512 && rate != 1200 && rate != 2400) return false;
	unsigned char bits[4097];
	size_t n = fread(bits, 1, sizeof(bits), stdin);
	if (!n || !feof(stdin) || ferror(stdin) || *std::max_element(bits, bits+n) > 1) return false;
	std::vector<double> measured(n);
	// FC3 停止时还需一个计数周期。2400 波特使用 162.5 微秒，按实际参考时钟换算。
	const int center = rate == 2400 ? 51000000 : 144999000;
	const unsigned gate = rate == 2400 ? 32500 : rate == 1200 ? 70000 : 125000;
	pllfskburst sender(center - 4500, rate, 9000);
	if (!sender.ok() || sender.rp1_pad_saved_gpio != 6 ||
	    !(rp1_reg_read(sender.rp1_padreg, RP1_PAD_REG(6)) & RP1_PAD_OD) ||
	    (rp1_reg_read(clk.gpioreg, RP1_GPCLK_OE_CTRL) & RP1_GPCLK_OE_GP2) ||
	    rp1_reg_read(clk.gpioreg, RP1_GP2_DIV_INT) != 1) return false;
	sched_param saved{}, sp{};
	int policy = sched_getscheduler(0);
	if (policy < 0 || sched_getparam(0, &saved)) return false;
	auto start = steady_clock::now() + milliseconds(50);
	std::thread tx([&]{
		std::this_thread::sleep_until(start);
		sender.SetSymbols(bits, n);
	});
	sp.sched_priority = 45;
	bool ok = sched_setscheduler(0, SCHED_FIFO, &sp) == 0;
	// 按共同起点定位符号中心，频率取自 FC3，接收线程不访问符号值。
	for (size_t i = 0; ok && i < n; ++i) {
		auto mid = start + nanoseconds((2*i+1)*500000000LL/rate);
		std::this_thread::sleep_until(mid - microseconds(gate / 400 + 15));
		measured[i] = count_clock(clk, gate, 3, 3, 8) * ref_khz / gate;
		ok = fabs(measured[i] - center) <= 20000;
	}
	tx.join();
	if (sched_setscheduler(0, policy, &saved) || sender.stop() || !ok) return false;
	for (double hz : measured) printf("%.2f\n", hz);
	return true;
}

static bool iq_intervals(int rate)
{
	using Clock = std::chrono::steady_clock;
	std::vector<double> errors(rate * 5 / 4 - 1);
	plliqsender sender(145000000, rate, 0);
	if (!sender.ok() || !(rp1_reg_read(sender.rp1_padreg, RP1_PAD_REG(6)) & RP1_PAD_OD))
		return false;
	const double period = 1e9 / rate;
	sender.SetIQSample(0, {0.8f, 0.f}, 1);
	auto last = Clock::now();
	for (size_t i = 0; i < errors.size(); ++i) {
		sender.SetIQSample(i + 1, std::polar(0.8f, (i + 1) * 0.1f), 1);
		auto now = Clock::now();
		errors[i] = std::fabs(std::chrono::duration<double, std::nano>(now - last).count() - period);
		last = now;
	}
	if (sender.stop()) return false;
	std::sort(errors.begin(), errors.end());
	printf("# IQ %d intervals %zu abs_error_ns p50 %.0f p99 %.0f max %.0f over_period %zu\n",
		rate, errors.size(), errors[errors.size()/2], errors[errors.size()*99/100],
		errors.back(), size_t(errors.end() - std::lower_bound(errors.begin(), errors.end(), period)));
	return true;
}

template<class Sender, class Feed>
static bool measure(const char *mode, Sender &sender, Feed feed)
{
	if (!sender.ok() || sender.rp1_pad_saved_gpio != 6 ||
	    !(rp1_reg_read(sender.rp1_padreg, RP1_PAD_REG(6)) & RP1_PAD_OD) ||
	    (rp1_reg_read(sender.gpioreg, RP1_GPCLK_OE_CTRL) & RP1_GPCLK_OE_GP2)) return false;
	auto begin = std::chrono::steady_clock::now();
	feed();
	if (sender.stop() || sender.stop()) return false;
	double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
	printf("# %s %.6f s, expected 0.200000 s\n", mode, elapsed);
	return elapsed >= 0.199 && elapsed <= 0.210;
}

int main(int argc, char **argv)
{
	if (!host_is_rp1()) return 1;
	clkgpio clk;
	if (!clk.pi_is_rp1 || !clk.gpioreg || !clk.rp1_gpioreg) return 1;
	auto read = [&](unsigned idx){ return rp1_reg_read(clk.gpioreg, idx); };
	auto snapshot = [&]{
		return std::array<uint32_t, 11>{
			read(RP1_GPCLK_OE_CTRL), read(RP1_GP2_CTRL), read(RP1_GP2_DIV_INT),
			read(RP1_GP2_DIV_FRAC), read(RP1_PLL_VIDEO_CS) & ~RP1_PLL_CS_LOCK,
			read(RP1_PLL_VIDEO_PWR), read(RP1_PLL_VIDEO_PRIM),
			read(RP1_PLL_VIDEO_FBDIV_INT), read(RP1_PLL_VIDEO_FBDIV_FRAC),
			rp1_reg_read(clk.rp1_gpioreg, (RP1_GPIO_CTRL_OFFSET + 4*8)/4),
			rp1_reg_read(clk.rp1_gpioreg, (RP1_GPIO_CTRL_OFFSET + 6*8)/4)};
	};
	const auto before = snapshot();
	if (before[0] & RP1_GPCLK_OE_GP2) return 2;
	clk.SetRP1ModulationMode(true);
	// 仅运行内部时钟，不连接引脚。等待接收机开始采样后记录每次调谐的回读值。
	if (argc != 1 && strcmp(argv[1], "--pager")) {
		if (argc != 3 || strcmp(argv[1], "--observe") ||
		    (strcmp(argv[2], "145") && strcmp(argv[2], "443")) ||
		    (before[10] & RP1_GPIO_CTRL_FUNCSEL_MASK) != 31) return 16;
		const int hz = atoi(argv[2]) * 1000000;
		puts("# ready");
		fflush(stdout);
		if (getchar() != '1' || clk.SetCenterFrequency(hz, 0) < 0) return 17;
		timespec deadline;
		if (clock_gettime(CLOCK_MONOTONIC, &deadline)) return 18;
		for (char level : std::string("03122103130232012310021331201032")) {
			double target = hz + (2 * (level - '0') - 3) * 25000;
			if (!clk.SetRP1FrequencyFast(target)) return 19;
			auto s = snapshot();
			if (s[0] != before[0] || s[9] != before[9] || s[10] != before[10] ||
			    !(read(RP1_PLL_VIDEO_CS) & RP1_PLL_CS_LOCK)) return 20;
			unsigned div = s[2] * ((s[6] & RP1_PLL_PRIM_DIV1_MASK) >> RP1_PLL_PRIM_DIV1_SHIFT)
				* ((s[6] & RP1_PLL_PRIM_DIV2_MASK) >> RP1_PLL_PRIM_DIV2_SHIFT);
			double vco = clk.rp1_xosc * (s[7] + s[8] / 16777216.);
			if (!div || fabs(target - vco / div) > 1.5) return 21;
			printf("%.2f %.6f %.6f\n", target, vco / div, vco);
			deadline.tv_nsec += 80000000;
			if (deadline.tv_nsec >= 1000000000) {
				deadline.tv_nsec -= 1000000000;
				++deadline.tv_sec;
			}
			if (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr)) return 22;
		}
		clk.disableclk(4);
		if (snapshot() != before) return 23;
		puts("# GP2, PLL, GPIO4/6 restored");
		return 0;
	}
	unsigned ref = 0;
	FILE *slow = fopen("/sys/kernel/debug/clk/clk_slow_sys/clk_rate", "r");
	if (!slow || fscanf(slow, "%u", &ref) != 1 || !ref || ref % 1000) return 24;
	fclose(slow);
	double sys = count_clock(clk, ref / 1000, 0, 4);
	printf("# clk_sys %.2f\n", sys);
	if (fabs(sys - 200000000) > 1000) return 26;
	if (argc != 1) {
		if (argc != 3 || (strcmp(argv[2], "512") && strcmp(argv[2], "1200") &&
		    strcmp(argv[2], "2400"))) return 27;
		const auto pad = rp1_reg_read(clk.rp1_padreg, RP1_PAD_REG(6));
		return pager(clk, ref / 1000, atoi(argv[2])) && snapshot() == before &&
			rp1_reg_read(clk.rp1_padreg, RP1_PAD_REG(6)) == pad ? 0 : 28;
	}
	clk.SetRP1ModulationMode(false);
	if (clk.SetCenterFrequency(51000000, 0) < 0 || read(RP1_GP2_DIV_INT) != 1 ||
	    fabs(count_clock(clk, ref / 1000, 3, 3) - 51000000) > 1000) return 29;
	clk.disableclk(4);
	if (snapshot() != before) return 30;
	puts("# 51 MHz fixed carrier, GP2 divider 1, FC3 and restoration verified");
	clk.SetRP1ModulationMode(true);
	for (int hz : {105000000, 120000000, 144000000, 145000000, 434000000, 443000000}) {
		if (clk.SetCenterFrequency(hz, 0) < 0) return 3;
		for (double offset : {0., 125000., -125000., 1250., -1250., 1240., 1246.25, 1252.5, 1258.75,
		                      1265., 1271.25, 1277.5, 1283.75}) {
			if (offset && !clk.SetRP1FrequencyFast(hz + offset)) {
				fprintf(stderr, "Fast retune unavailable at %d Hz, offset %.2f Hz\n", hz, offset);
				return 4;
			}
			auto state = snapshot();
			if (state[0] != before[0] || state[9] != before[9] || state[10] != before[10] ||
			    !(state[1] & RP1_CLK_CTRL_ENABLE) || !(read(RP1_PLL_VIDEO_CS) & RP1_PLL_CS_LOCK))
				return 5;
			unsigned div = state[2] * ((state[6] & RP1_PLL_PRIM_DIV1_MASK) >> RP1_PLL_PRIM_DIV1_SHIFT)
				* ((state[6] & RP1_PLL_PRIM_DIV2_MASK) >> RP1_PLL_PRIM_DIV2_SHIFT);
			double actual = clk.rp1_xosc * (state[7] + state[8] / 16777216.) / div;
			printf("%.2f %.6f\n", hz + offset, actual);
			if (!div || !std::isfinite(actual) || fabs(actual - hz - offset) > 1.5) return 6;
			if (offset == 0 || fabs(offset) == 125000) {
				double pll = count_clock(clk, ref / 1000, 3, 3);
				double counted = pll / state[2];
				printf("# FC3 %.0f %.2f PLL %.2f divider %u\n", hz + offset, counted, pll, state[2]);
				if (fabs(counted - hz - offset) > 1000) return 25;
			}
		}
		clk.disableclk(4);
		if (snapshot() != before) return 7;
		puts("# GP2, PLL, GPIO4/6 restored");
	}
	const auto pad = rp1_reg_read(clk.rp1_padreg, RP1_PAD_REG(6));
	const int policy = sched_getscheduler(0);
	auto restored = [&]{
		return snapshot() == before && sched_getscheduler(0) == policy &&
			rp1_reg_read(clk.rp1_padreg, RP1_PAD_REG(6)) == pad;
	};
	unsigned char data[480];
	for (int i = 0; i < 480; ++i) data[i] = i & 1;
	pllookburst ook(145000000, 100);
	if (!measure("OOK", ook, [&]{ ook.SetSymbols(data, 20); }) || !restored()) return 8;
	pllooktiming timed(145000000, 200000);
	ooktimingbasesender::SampleOOKTiming pulses[] = {{1, 50000}, {0, 25000}, {1, 125000}};
	if (!measure("Timed OOK", timed, [&]{ timed.SendMessage(pulses, 3); }) || !restored()) return 9;
	pllfskburst fsk(443000000, 2400, 170);
	if (!measure("FSK", fsk, [&]{ fsk.SetSymbols(data, 480); }) || !restored()) return 10;
	pllfmsender fm(145000000, 100000);
	if (!measure("FM", fm, [&]{
		for (int i = 0; i < 20000; ++i) fm.SetFrequencySample(i, i % 170);
	}) || !restored()) return 11;
	pllamsender am(145000000, 48000);
	if (!am.ok()) return 12;
	int setting = 0;
	for (int ma : {2, 4, 8, 12}) {
		am.SetRP1Drive(ma);
		am.KeyRP1Carrier(true);
		const auto value = rp1_reg_read(am.rp1_padreg, RP1_PAD_REG(6));
		if (!(value & RP1_PAD_OD) || ((value & RP1_PAD_DRIVE_MASK) >> 4) != unsigned(setting++))
			return 12;
		am.KeyRP1Carrier(false);
	}
	puts("# 2/4/8/12 mA drive bits verified with output disabled");
	if (!measure("AM", am, [&]{
		for (int i = 0; i < 9600; ++i) am.SetAmSample(i, (i % 6) / 5.f);
	}) || !restored()) return 12;
	plliqsender iq(443000000, 48000, 0);
	if (!measure("IQ", iq, [&]{
		for (int i = 0; i < 9600; ++i) iq.SetIQSample(i, std::polar(0.8f, i * 0.1f), 1);
	}) || !restored()) return 13;
	plliqsender fast(145000000, 200000, 0);
	if (!measure("IQ 200 kS/s", fast, [&]{
		for (int i = 0; i < 40000; ++i) fast.SetIQSample(i, std::polar(0.7f, i * 0.1f), 1);
	}) || !restored()) return 14;
	puts("# PLL sender timing, GPIO6 pad and scheduling policy restored");
	for (int rate : {48000, 200000})
		if (!iq_intervals(rate) || !restored()) return 15;
	return 0;
}

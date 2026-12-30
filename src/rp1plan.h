#ifndef RPITX_RP1PLAN_H
#define RPITX_RP1PLAN_H

#include "pio_rp1_helper.h"
#include <cmath>
#include <ctime>
#include <limits>

// FM、AM 和 IQ 共用的方波程序。相位调制器使用独立的串行时钟。
#define RPITX_PIO_MAX_CARRIER (PIO_RP1_CLOCK_HZ / 10.0)

namespace rp1 {
constexpr uint64_t gpio_limit = 100000000;

inline bool use_pll(double hz)
{
	return hz > RPITX_PIO_MAX_CARRIER;
}

inline bool use_serial(double hz)
{
	return hz >= 1000000 && !use_pll(hz);
}

inline uint64_t odd_harmonic(uint64_t hz)
{
	// 先向上取整再取奇数，避免在上限附近加法溢出。
	return (hz / gpio_limit + (hz % gpio_limit != 0)) | 1ULL;
}

inline uint64_t fundamental(uint64_t hz)
{
	uint64_t n = odd_harmonic(hz);
	return hz / n + (hz % n > n / 2);
}

inline bool use_video(double hz, double master, bool modulation)
{
	if (modulation || !std::isfinite(master) || !std::isfinite(hz) ||
	    hz >= gpio_limit || hz > master || hz <= 0)
		return true;
	double div = std::round(master / hz);
	return div > 65535 || std::fabs(master / div - hz) >= 0.5;
}

enum class Wave { FM, On, Off };

// 沿用 BCM 的八档幅度与静音。AM 四舍五入，复数 IQ 向下取整。
inline unsigned am_level(double a)
{
	return std::fabs(a) >= 1 ? 8 : unsigned(std::round(std::fabs(a) * 8));
}

inline unsigned iq_level(double a)
{
	return a >= 1 ? 8 : unsigned(a * 8);
}

inline unsigned spectrum_level(float a)
{
	return a <= 0 ? 0 : a >= 8 ? 8 : unsigned(std::round(a));
}

inline bool advance(timespec &t, double ns, double &residual)
{
	if (!std::isfinite(ns) || ns < 0 || ns > 9e18 || t.tv_sec < 0)
		return false;
	if (ns == 0) return true;
	double total = ns + residual;
	long long delta = std::llround(total);
	residual = total - delta;
	long long nsec = t.tv_nsec + delta;
	if (nsec / 1000000000 > std::numeric_limits<time_t>::max() - t.tv_sec)
		return false;
	t.tv_sec += nsec / 1000000000;
	t.tv_nsec = nsec % 1000000000;
	return true;
}

// 串行器先发高位。尾字低位补零，取出后不能再次提交。
class PhaseWord {
	uint32_t bits = 0;
	unsigned used = 0;
public:
	bool aligned() const { return !used; }

	// 一次合成 32 个连续采样，最高位最早输出。无符号溢出表示相位回绕。
	static uint32_t block(uint32_t phase, uint32_t inc)
	{
		uint32_t word = 0;
		for (unsigned i = 0; i < 32; ++i)
			word |= ((phase + (i+1)*inc) & 0x80000000u) >> i;
		return word;
	}

	bool take(uint32_t &word)
	{
		if (!used) return false;
		word = bits << (32 - used);
		bits = 0;
		used = 0;
		return true;
	}

	bool push(uint32_t bit, uint32_t &word)
	{
		bits = (bits << 1) | (bit & 1);
		return ++used == 32 && take(word);
	}
};

struct PioTiming {
	double residual = 0;
	bool low = false;
	uint32_t gate = 0;
	uint64_t sample_ns = 0;

	bool encode(double hz, uint32_t rate, Wave wave, uint32_t &p, uint32_t &x)
	{
		if (!std::isfinite(hz) || hz <= 0 || use_pll(hz) || !rate)
			return false;
		double half = std::round(PIO_RP1_CLOCK_HZ / (2 * hz));
		// 每个样本从 pull 到下一次 pull。静音分支在延时前先判断 X。
		const bool silent = wave == Wave::Off;
		const int overhead = wave == Wave::FM ? 7 : silent ? 12 : 11;
		double cycles = PIO_RP1_CLOCK_HZ / rate - overhead;
		if (cycles < half)
			return false;
		double count = std::round((cycles + residual) / half);
		if (count < 1)
			count = 1;
		residual += cycles - count * half;
		p = static_cast<uint32_t>(half - 4);
		x = static_cast<uint32_t>(count) - (silent ? 0 : 1);
		sample_ns = uint64_t(count * half + overhead) * 5;
		// 奇数个半周期后从相反电平继续。静音后重新从高电平开始。
		gate = silent ? 0 : low ? 1 : 2;
		low = !silent && (low != ((x & 1) == 0));
		return true;
	}
};
}
#endif

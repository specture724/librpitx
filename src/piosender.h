#ifndef RPITX_PIOSENDER_H
#define RPITX_PIOSENDER_H

#include "rp1plan.h"
#include <cstdio>
#include <chrono>
#include <thread>
#include <memory>

namespace rp1 {
template<class Base, size_t Capacity>
class PioSender : public Base
{
	std::unique_ptr<uint32_t[]> words{new uint32_t[Capacity]};
	size_t limit = Capacity;
	PhaseWord bits;
	uint32_t phase = 0;
	uint64_t residual = 0;
	double clock_factor = 1;
	size_t used = 0;
	bool enabled = false;
	bool stopped = false;
	bool success = false;
	uint64_t max_sample_ns = 0;
	uint64_t batch_ns = 0;
	using Clock = std::chrono::steady_clock;
	Clock::time_point ready_at{};
	uint32_t density = 0;

	int drain()
	{
		// 高速串行器在两次 DMA 突发之间也可能读到空 FIFO。
		if (hdl.frame_words == 1 && hdl.stream < 0) std::this_thread::sleep_until(ready_at);
		return pio_rp1_drain(&hdl, max_sample_ns);
	}

protected:
	PioSender() = default;
	PioSender(const PioSender &) = delete;
	PioSender &operator=(const PioSender &) = delete;
	pio_rp1_t hdl = {-1, 0, 0, 0, -1};
	PioTiming timing;

	void fail(const char *reason)
	{
		if (stopped) return;
		fprintf(stderr, "RP1 PIO: %s\n", reason);
		stopped = true;
		used = 0;
		if (enabled && hdl.ok) {
			if (drain() < 0) perror("RP1 PIO drain");
			pio_rp1_disable(&hdl);
		}
		pio_rp1_close(&hdl);
	}

	void flush()
	{
		if (!hdl.ok || !used) return;
		if (!enabled) {
			pio_rp1_enable(&hdl);
			enabled = hdl.ok;
		}
		if (!enabled || pio_rp1_feed(&hdl, words.get(), used) < 0)
			return fail("enable or DMA transfer failed");
		if (hdl.frame_words == 1) {
			auto now = Clock::now();
			if (ready_at < now) ready_at = now;
			ready_at += std::chrono::nanoseconds(max_sample_ns * used);
		}
		used = 0;
		batch_ns = 0;
	}

	void emit(uint32_t word, uint64_t ns)
	{
		if (ns > max_sample_ns) max_sample_ns = ns;
		words[used++] = word;
		if (used == limit) flush();
	}

	unsigned divider_x2 = 4;
	void serial(uint32_t increment, uint32_t offset, uint32_t rate, unsigned level = 8)
	{
		const uint64_t ns = 80 * divider_x2;
		const uint64_t scale = uint64_t(rate) * divider_x2;
		residual += uint64_t(2 * PIO_RP1_CLOCK_HZ);
		unsigned count = residual / scale;
		residual %= scale;
		while (hdl.ok && count) {
			// 每个完整输出字进行一次脉冲密度调制，关闭输出期间保持载波相位连续。
			if (bits.aligned()) density = (density & 7) + level;
			bool silent = density < 8 || !level;
			if (bits.aligned() && count >= 32) {
				emit(silent ? 0 : PhaseWord::block(phase + offset, increment), ns);
				phase += 32 * increment;
				count -= 32;
			} else {
				uint32_t word;
				phase += increment;
				if (bits.push(silent ? 0 : (phase + offset) >> 31, word)) emit(word, ns);
				--count;
			}
		}
	}

	bool setup(uint64_t hz, uint32_t rate, Wave wave)
	{
		if (wave == Wave::FM && !use_serial(hz)) {
			uint32_t p, x;
			return timing.encode(hz, rate, wave, p, x) && pio_rp1_setup(&hdl) == 0;
		}
		if (!hz || use_pll(hz) || !rate || rate > RPITX_PIO_MAX_CARRIER) return false;
		// 低频包络以 25 Mbit/s 输出，保持各频段的 DMA 缓冲时长相同。
		divider_x2 = use_serial(hz) ? 4 : 16;
		limit = 262144 / divider_x2;
		words.reset(new uint32_t[limit]);
		const double speed = 2 * PIO_RP1_CLOCK_HZ / divider_x2;
		return pio_rp1_setup_phase(&hdl, speed, 4) == speed;
	}

	void reset_rate() { residual = 0; timing.residual = 0; }

	void encode(double hz, uint32_t rate, Wave wave, unsigned level = 8)
	{
		if (!hdl.ok) return;
		if (hdl.frame_words == 1) {
			const double speed = 2 * PIO_RP1_CLOCK_HZ / divider_x2 * clock_factor;
			if (!(hz > 0 && hz <= RPITX_PIO_MAX_CARRIER && hz < speed/2) || !rate || level > 8)
				return fail("unsupported serial frequency or sample rate");
			serial(uint32_t(std::llround(hz * 4294967296.0 / speed)), 0, rate, level);
			return;
		}
		uint32_t p, x;
		if (!timing.encode(hz / clock_factor, rate, wave, p, x))
			return fail("unsupported frequency or sample rate");
		// 驱动单次 DMA 等待上限为一秒，长样本提前按整帧分批。
		if (batch_ns + timing.sample_ns > 500000000) flush();
		if (!hdl.ok) return;
		batch_ns += timing.sample_ns;
		emit(p, timing.sample_ns);
		emit(x, timing.sample_ns);
	}

public:
	void Setppm(double ppm)
	{
		if (!(std::fabs(ppm) <= 500000)) return fail("invalid PIO ppm");
		clock_factor = 1 - ppm * 1e-6;
	}
	bool ok() const override { return stopped ? success : hdl.ok != 0; }

	int stop() override
	{
		uint32_t word;
		if (!stopped && hdl.ok && bits.take(word)) emit(word, 80 * divider_x2);
		if (!stopped && hdl.ok && pio_rp1_pad_tail(used)) emit(0, 80 * divider_x2);
		if (!stopped) flush();
		if (!stopped) {
			stopped = true;
			success = hdl.ok;
			if (enabled && hdl.ok) {
				if (drain() < 0) {
					perror("RP1 PIO drain");
					success = false;
				}
				if (pio_rp1_disable(&hdl) < 0) success = false;
			}
			if (pio_rp1_close(&hdl) < 0) success = false;
		}
		return success ? 0 : -1;
	}

	~PioSender() override { stop(); }
};
}
#endif

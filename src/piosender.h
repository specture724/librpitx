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
	void serial(uint32_t increment, uint32_t offset, uint32_t rate, uint32_t level = 65536)
	{
		const uint64_t ns = 80 * divider_x2;
		const uint64_t scale = uint64_t(rate) * divider_x2;
		residual += uint64_t(2 * PIO_RP1_CLOCK_HZ);
		unsigned count = residual / scale;
		residual %= scale;
		while (hdl.ok && count) {
			// 每个完整输出字进行一次脉冲密度调制，关闭输出期间保持载波相位连续。
			if (bits.aligned()) density = (density & 65535) + level;
			bool silent = density < 65536 || !level;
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
		if (!use_serial(hz)) {
			uint32_t p, x;
			return timing.encode(hz, rate, wave, p, x) &&
				(wave == Wave::FM ? pio_rp1_setup(&hdl) : pio_rp1_setup_am(&hdl)) == 0;
		}
		// 高频时整周期取整会吞掉窄带频偏。与 DVB 共用 GPIO4 串行器。
		if (use_pll(hz) || !rate || rate > RPITX_PIO_MAX_CARRIER) return false;
		limit = 65536;
		words.reset(new uint32_t[limit]);
		return pio_rp1_setup_phase(&hdl, PIO_RP1_MAX_SERIAL_HZ, 4) == PIO_RP1_CLOCK_HZ/2;
	}

	void reset_rate() { residual = 0; timing.residual = 0; }

	void encode(double hz, uint32_t rate, Wave wave, double amplitude = 1)
	{
		if (!hdl.ok) return;
		if (hdl.frame_words == 1) {
			if (!(hz > 0 && hz <= RPITX_PIO_MAX_CARRIER) || !rate || !std::isfinite(amplitude))
				return fail("unsupported serial frequency or sample rate");
			uint32_t level = amplitude >= 1 ? 65536 : amplitude <= 0 ? 0 :
			                 uint32_t(std::lround(amplitude * 65536));
			serial(uint32_t(std::llround(hz * 4294967296.0 / (PIO_RP1_CLOCK_HZ/2))),
			       0, rate, level);
			return;
		}
		uint32_t p, x;
		if (!timing.encode(hz, rate, wave, p, x))
			return fail("unsupported frequency or sample rate");
		// 驱动单次 DMA 等待上限为一秒，长样本提前按整帧分批。
		if (batch_ns + timing.sample_ns > 500000000) flush();
		if (!hdl.ok) return;
		batch_ns += timing.sample_ns;
		emit(p, timing.sample_ns);
		emit(x, timing.sample_ns);
		if (wave != Wave::FM) emit(timing.gate, timing.sample_ns);
	}

public:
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

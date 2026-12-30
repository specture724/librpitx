#include <librpitx/piophasedmasync.h>
#include <librpitx/piofmdmasync.h>
#include <librpitx/pioamdmasync.h>
#include <librpitx/pioiqdmasync.h>
#include <chrono>
#include <cstdlib>

extern "C" const int rp1_internal_pin_count;
using Clock = std::chrono::steady_clock;
constexpr int samples = 12001;
constexpr int rate = 48000;

template<class Sender, class Feed>
void measure(const char *mode, Sender &sender, Feed feed, int count = samples, int hz = rate)
{
	if (!sender.ok()) std::exit(1);
	auto start = Clock::now();
	for (int i = 0; i < count; ++i) feed(i);
	if (sender.stop() || sender.stop() || !sender.ok()) std::exit(1);
	double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
	double target = double(count) / hz;
	printf("%s: %d samples, %.6f s, expected %.6f s\n", mode, count, elapsed, target);
	if (elapsed < target * 0.99 || elapsed > target * 1.05) std::exit(1);
}

int main()
{
	if (rp1_internal_pin_count != 0) return 1;
	piofmdmasync fm(50000, rate, 0, 0);
	fm.Setppm(-25);
	measure("FM", fm, [&](int i){ fm.SetFrequencySample(i, i % 2 ? -7000 : 7000); });
	pioamdmasync am(20000000, rate, 0, 0);
	am.Setppm(25);
	measure("AM", am, [&](int i){ am.SetAmSample(i, i % 3 != 0); });
	pioamdmasync low(77500, rate, 0, 0);
	measure("AM 77.5 kHz", low, [&](int i){ low.SetAmSample(i, (i % 9) / 8.f); });
	pioiqdmasync levels(77500, rate, 0, 0, 1);
	levels.Setppm(0);
	measure("DDS 77.5 kHz", levels, [&](int i){
		levels.SetFreqAmplitudeSample(i, {0, float(i % 9)}, 1);
	});
	pioiqdmasync iq(1000000, rate, 0, 0, 0);
	iq.Setppm(-25);
	measure("IQ", iq, [&](int i){ iq.SetIQSample(i, std::polar(1.f, i * 0.1f), 1); });
	piophasedmasync phase(25000000, rate, 4, 0, 0);
	measure("QPSK", phase, [&](int i){ int p = i % 12 - 4; phase.SetPhaseSamples(&p, 1); });
	piophasedmasync packed(15000000, 500000, 4, 0, 0);
	measure("QPSK packed", packed, [&](int i){ packed.SetPhaseSamples(&i, 1); }, 125003, 500000);
	// 已提交的批次在输入异常时仍需结束，随后应当能够重新申请状态机。
	piofmdmasync partial(50000, rate, 0, 0);
	if (!partial.ok()) return 1;
	for (int i = 0; i < 512; ++i) partial.SetFrequencySample(i, 0);
	if (!partial.ok()) return 1;
	partial.SetFrequencySample(512, -50000);
	if (partial.ok() || partial.stop() == 0) return 1;
	piofmdmasync next(50000, rate, 0, 0);
	if (!next.ok()) return 1;
	next.SetFrequencySample(0, 0);
	if (next.stop()) return 1;
	puts("Invalid sample rejected, SM0 reacquired");
}

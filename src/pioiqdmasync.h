#ifndef DEF_PIOIQDMASYNC
#define DEF_PIOIQDMASYNC

#include "stdint.h"
#include <cstddef>
#include <complex>
#include "piosender.h"
#include "iqbasesender.h"
#include "dsp.h"

/* Raspberry Pi 5 (RP1) IQ backend for rpitx's IQ / IQFLOAT modes.
 *
 * 相位差给出瞬时频偏，包络沿用 AM 的低频通断和高频脉冲密度调制。 */
class pioiqdmasync:public rp1::PioSender<iqbasesender, 252>
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	dsp mydsp;
	int ModeIQ;
	public:
	pioiqdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
		     uint32_t FifoSize, int Mode);
	void Setppm(double ppm);
	void SetIQSample(uint32_t Index, std::complex<float> sample, int Harmonic);
	void SetFreqAmplitudeSample(uint32_t Index, std::complex<float> sample,
				    int Harmonic);
	void SetIQSamples(std::complex<float> *sample, size_t Size, int Harmonic);
	void SetMode(int Mode) {
		if (Mode != 0 && Mode != 1) return fail("invalid IQ mode");
		ModeIQ = Mode;
	}
	int GetMode() { return ModeIQ; }
	void Retune(double Frequency, uint32_t SampleRate);
};

#endif

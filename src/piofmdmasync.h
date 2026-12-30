#ifndef DEF_PIOFMDMASYNC
#define DEF_PIOFMDMASYNC

#include "stdint.h"
#include <cstddef>
#include "piosender.h"
#include "fmbasesender.h"

/*
 * Raspberry Pi 5 (RP1) FM backend for rpitx's RF mode.
 *
 * GPIO4 在 1 MHz 以下使用 P、X 周期计数，在 1 至 20 MHz 使用串行相位累加器。
 */
class piofmdmasync:public rp1::PioSender<fmbasesender, 256>
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	public:
	piofmdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
		     uint32_t FifoSize, bool UsePwm=false);
	void SetFrequencySample(uint32_t Index, float Frequency);
	void SetFrequencySamples(float *sample, size_t Size);
};

#endif

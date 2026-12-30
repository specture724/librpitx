#ifndef DEF_PIOAMDMASYNC
#define DEF_PIOAMDMASYNC

#include "stdint.h"
#include <cstddef>
#include "piosender.h"
#include "ambasesender.h"

/* Raspberry Pi 5 (RP1) AM backend for rpitx's RFA mode.
 *
 * 采用脉冲密度调制输出八档幅度和静音。 */
class pioamdmasync:public rp1::PioSender<ambasesender, 252>
{
	private:
	uint64_t tunefreq;
	uint32_t SampleRate;
	public:
	pioamdmasync(uint64_t TuneFrequency, uint32_t SR, int Channel,
		     uint32_t FifoSize);
	void SetAmSample(uint32_t Index, float Amplitude);
	void SetAmSamples(float *sample, size_t Size);
};

#endif

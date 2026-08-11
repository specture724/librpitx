#include "rpitxbackend.h"
#include "rpi.h"
#include "util.h"

#include "ngfmdmasync.h"
#include "amdmasync.h"
#include "iqdmasync.h"
#include "ookburst.h"
#include "fskburst.h"

#include "piofmdmasync.h"
#include "pioamdmasync.h"
#include "pioiqdmasync.h"
#include "pllburst.h"
#include "phasedmasync.h"
#include "piophasedmasync.h"

// Above this the RP1 PIO cannot make the carrier at all, so the sample-exact
// PIO path has to give way to the CPU-paced pll_video path.
static bool rp1_use_pll(double TuneFrequency)
{
	return TuneFrequency > RPITX_PIO_MAX_CARRIER;
}

fmbasesender *NewFmSender(uint64_t TuneFrequency, uint32_t SampleRate,
			  int Channel, uint32_t FifoSize, bool UsePwm)
{
	if (!host_is_rp1())
		return new ngfmdmasync(TuneFrequency, SampleRate, Channel, FifoSize, UsePwm);
	if (rp1_use_pll((double)TuneFrequency))
		return new pllfmsender(TuneFrequency, SampleRate);
	return new piofmdmasync(TuneFrequency, SampleRate, Channel, FifoSize, UsePwm);
}

ambasesender *NewAmSender(uint64_t TuneFrequency, uint32_t SampleRate,
			  int Channel, uint32_t FifoSize)
{
	if (!host_is_rp1())
		return new amdmasync(TuneFrequency, SampleRate, Channel, FifoSize);
	// Both RP1 paths approximate the envelope as OOK; the PLL one is the
	// only one that reaches beyond the PIO's carrier ceiling.
	if (rp1_use_pll((double)TuneFrequency))
		return new pllamsender(TuneFrequency, SampleRate);
	return new pioamdmasync(TuneFrequency, SampleRate, Channel, FifoSize);
}

iqbasesender *NewIqSender(uint64_t TuneFrequency, uint32_t SampleRate,
			  int Channel, uint32_t FifoSize, int Mode)
{
	if (!host_is_rp1())
		return new iqdmasync(TuneFrequency, SampleRate, Channel, FifoSize, Mode);
	if (rp1_use_pll((double)TuneFrequency))
		return new plliqsender(TuneFrequency, SampleRate, Mode);
	return new pioiqdmasync(TuneFrequency, SampleRate, Channel, FifoSize, Mode);
}

ookbasesender *NewOokBurst(uint64_t TuneFrequency, float SymbolRate,
			   int Channel, uint32_t FifoSize, size_t Upsample,
			   float RatioRamp)
{
	if (!host_is_rp1())
		return new ookburst(TuneFrequency, SymbolRate, Channel, FifoSize,
				    Upsample, RatioRamp);
	// Keying the synthesised carrier works at any frequency, so OOK always
	// takes the PLL path on the RP1 - no reason to accept the PIO's ceiling.
	return new pllookburst(TuneFrequency, SymbolRate, Upsample, RatioRamp);
}

ooktimingbasesender *NewOokTiming(uint64_t TuneFrequency,
				  size_t MaxMessageDuration)
{
	if (!host_is_rp1())
		return new ookbursttiming(TuneFrequency, MaxMessageDuration);
	return new pllooktiming(TuneFrequency, MaxMessageDuration);
}

fskbasesender *NewFskBurst(uint64_t TuneFrequency, float SymbolRate,
			   float Deviation, int Channel, uint32_t FifoSize,
			   size_t Upsample, float RatioRamp)
{
	if (!host_is_rp1())
		return new fskburst(TuneFrequency, SymbolRate, Deviation, Channel,
				    FifoSize, Upsample, RatioRamp);
	return new pllfskburst(TuneFrequency, SymbolRate, Deviation, Upsample,
			       RatioRamp);
}

phasebasesender *NewPhaseSender(uint64_t TuneFrequency, uint32_t SampleRate,
				int NumberOfPhase, int Channel,
				uint32_t FifoSize)
{
	if (!host_is_rp1())
		return new phasedmasync(TuneFrequency, SampleRate, NumberOfPhase,
					Channel, FifoSize);
	return new piophasedmasync(TuneFrequency, SampleRate, NumberOfPhase,
				   Channel, FifoSize);
}

double RpitxPhaseMaxCarrier(int NumberOfPhase)
{
	if (!host_is_rp1())
		return 0;
	return PIOPHASE_MAX_CARRIER(NumberOfPhase);
}

double RpitxPhaseAchievable(double Carrier, int NumberOfPhase)
{
	if (!host_is_rp1() || Carrier <= 0)
		return Carrier;
	if (Carrier > PIOPHASE_MAX_CARRIER(NumberOfPhase))
		return 0;
	/* The carrier comes from a 32-bit phase accumulator, so it is exact to
	 * about 0.02 Hz - the only real constraint is the ceiling above. */
	return Carrier;
}

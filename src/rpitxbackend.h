#ifndef DEF_RPITXBACKEND
#define DEF_RPITXBACKEND

#include "stdint.h"
#include <cstddef>
#include "fmbasesender.h"
#include "ambasesender.h"
#include "iqbasesender.h"
#include "ookbasesender.h"
#include "fskbasesender.h"

/*
 * One place that decides which transmitter backend a tool gets, so the tools
 * themselves stay board-agnostic.
 *
 * On a BCM2835 Pi this is always the classic PLL/PWM/PCM + DMA path. On the
 * Raspberry Pi 5 (RP1) there is no such DMA, and there are two replacements
 * with different trade-offs:
 *
 *   PIO  - a state machine makes a square wave and the driver's DMA paces the
 *          samples exactly, but the carrier cannot exceed ~25 MHz.
 *   PLL  - pll_video drives the carrier anywhere up to 1.6 GHz, but symbols
 *          are paced by the CPU, so it suits slow/narrowband modes.
 *
 * The factories pick PIO below RPITX_PIO_MAX_CARRIER and PLL above it, which
 * gives exact timing on HF and full band coverage on VHF/UHF.
 */
#define RPITX_PIO_MAX_CARRIER 25000000.0

fmbasesender *NewFmSender(uint64_t TuneFrequency, uint32_t SampleRate,
			  int Channel, uint32_t FifoSize, bool UsePwm = false);

ambasesender *NewAmSender(uint64_t TuneFrequency, uint32_t SampleRate,
			  int Channel, uint32_t FifoSize);

iqbasesender *NewIqSender(uint64_t TuneFrequency, uint32_t SampleRate,
			  int Channel, uint32_t FifoSize, int Mode);

ookbasesender *NewOokBurst(uint64_t TuneFrequency, float SymbolRate,
			   int Channel, uint32_t FifoSize, size_t Upsample = 1,
			   float RatioRamp = 0.0);

ooktimingbasesender *NewOokTiming(uint64_t TuneFrequency,
				  size_t MaxMessageDuration);

fskbasesender *NewFskBurst(uint64_t TuneFrequency, float SymbolRate,
			   float Deviation, int Channel, uint32_t FifoSize,
			   size_t Upsample = 1, float RatioRamp = 0.0);

#endif

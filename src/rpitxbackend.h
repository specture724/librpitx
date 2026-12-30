#ifndef DEF_RPITXBACKEND
#define DEF_RPITXBACKEND

#include "stdint.h"
#include <cstddef>
#include "fmbasesender.h"
#include "ambasesender.h"
#include "iqbasesender.h"
#include "ookbasesender.h"
#include "fskbasesender.h"
#include "phasebasesender.h"
#include "rp1plan.h"

/*
 * One place that decides which transmitter backend a tool gets, so the tools
 * themselves stay board-agnostic.
 *
 * On a BCM2835 Pi this is always the classic PLL/PWM/PCM + DMA path. On the
 * Raspberry Pi 5 (RP1) there is no such DMA, and there are two replacements
 * with different trade-offs:
 *
 *   PIO  - a state machine makes a square wave and the driver's DMA paces the
 *          samples, but the carrier cannot exceed 20 MHz.
 *   PLL  - pll_video drives the carrier anywhere up to 1.6 GHz, but symbols
 *          are paced by the CPU, so it suits slow/narrowband modes.
 *
 * The factories pick PIO below RPITX_PIO_MAX_CARRIER and PLL above it, which
 * gives exact timing on HF and full band coverage on VHF/UHF.
 */

// Pi 5：构造和每批发送后检查 ok()，结束时显式调用 stop() 刷新尾批。
// stop() 成功返回 0，失败返回 -1。重复停止保留结果，ok() 反映最终状态。
// BCM 的 ok() 默认返回 true，沿用原有 DMA 停止行为。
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

phasebasesender *NewPhaseSender(uint64_t TuneFrequency, uint32_t SampleRate,
				int NumberOfPhase, int Channel,
				uint32_t FifoSize);

/* Highest carrier the RP1 phase modulator can make, so dvbrf can pick a
 * harmonic that fits. Zero on a BCM2835 Pi, where the PWM limit applies. */
double RpitxPhaseMaxCarrier(int NumberOfPhase);

/* What the hardware would actually produce if asked for this carrier. The
 * RP1 clock divider has only 8 fractional bits, so the request is quantised;
 * dvbrf uses this to pick the harmonic whose product lands closest to the
 * frequency the user asked for. Returns the request unchanged on BCM2835. */
double RpitxPhaseAchievable(double Carrier, int NumberOfPhase);

fskbasesender *NewFskBurst(uint64_t TuneFrequency, float SymbolRate,
			   float Deviation, int Channel, uint32_t FifoSize,
			   size_t Upsample = 1, float RatioRamp = 0.0);

#endif

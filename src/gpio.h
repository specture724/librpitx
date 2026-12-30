#ifndef DEF_GPIO
#define DEF_GPIO
#include "stdint.h"
#include <cstdio>

#define PHYSICAL_BUS 0x7E000000

class gpio
{
  protected:
	// 延迟映射，仅供 RP1 发送器在参数检查通过后初始化。
	struct Deferred {};
	explicit gpio(Deferred) : gpiolen(0) {}
	public:
  bool pi_is_2711=false;	
  bool pi_is_rp1=false;
  uint64_t XOSC_FREQUENCY=19200000; 
  public:
	volatile uint32_t *gpioreg = NULL;
	uint32_t gpiolen;
	gpio(uint64_t base, uint32_t len);
	~gpio();
	uint64_t GetPeripheralBase();
};

#define DMA_BASE (0x00007000)
#define DMA_LEN 0xF00

#define BCM2708_DMA_SRC_IGNOR (1 << 11)
#define BCM2708_DMA_SRC_INC (1 << 8)
#define BCM2708_DMA_DST_IGNOR (1 << 7)
#define BCM2708_DMA_NO_WIDE_BURSTS (1 << 26)
#define BCM2708_DMA_WAIT_RESP (1 << 3)
#define BCM2708_DMA_SET_INT (1 << 0)

#define BCM2708_DMA_D_DREQ (1 << 6)
#define BCM2708_DMA_PER_MAP(x) ((x) << 16)
#define BCM2708_DMA_END (1 << 1)
#define BCM2708_DMA_RESET (1 << 31)
#define BCM2708_DMA_ABORT (1 << 30)
#define BCM2708_DMA_INT (1 << 2)

#define DMA_CS (0x00 / 4)
#define DMA_CONBLK_AD (0x04 / 4)
#define DMA_DEBUG (0x20 / 4)

#define DMA_CS_RESET (1 << 31)
#define DMA_CS_ABORT (1 << 30)
#define DMA_CS_DISDEBUG (1 << 29)
#define DMA_CS_WAIT_FOR_OUTSTANDING_WRITES (1 << 28)
#define DMA_CS_INT (1 << 2)
#define DMA_CS_END (1 << 1)
#define DMA_CS_ACTIVE (1 << 0)
#define DMA_CS_PRIORITY(x) ((x)&0xf << 16)
#define DMA_CS_PANIC_PRIORITY(x) ((x)&0xf << 20)

class dmagpio : public gpio
{

  public:
	dmagpio();
};

//************************************ GENERAL GPIO ***************************************

#define GENERAL_BASE (0x00200000)
#define GENERAL_LEN 0xD0

#define GPFSEL0 (0x00 / 4)
#define GPFSEL1 (0x04 / 4)
#define GPFSEL2 (0x08 / 4)
#define GPPUD (0x94 / 4)
#define GPPUDCLK0 (0x98 / 4)
#define GPPUDCLK1 (0x9C / 4)

#define GPPUPPDN0 (0xBC/4)
#define GPPUPPDN1 (0xC0/4)
#define GPPUPPDN2 (0xC4/4)
#define GPPUPPDN3 (0xC8/4)

enum
{
	fsel_input,
	fsel_output,
	fsel_alt5,
	fsel_alt4,
	fsel_alt0,
	fsel_alt1,
	fsel_alt2,
	fsel_alt3
};

class generalgpio : public gpio
{
	friend class clkgpio;
	explicit generalgpio(Deferred tag) : gpio(tag) {}

  public:
	generalgpio();
	int setmode(uint32_t gpio, uint32_t mode);
	~generalgpio();
	int setpulloff(uint32_t gpio);
};

// Add for PLL frequency CTRL wihout divider
// https://github.com/raspberrypi/linux/blob/rpi-4.9.y/drivers/clk/bcm/clk-bcm2835.c
// See interesting patch for jitter https://github.com/raspberrypi/linux/commit/76527b4e6a5dbe55e0b2d8ab533c2388b36c86be
#define GENMASK(h, l) (((U32_C(1) << ((h) - (l) + 1)) - 1) << (l))

#define CLK_BASE (0x00101000)
#define CLK_LEN 0x1660

// RP1 (Raspberry Pi 5) clock manager and GPIO registers, offsets from RP1 base
#define RP1_CLOCK_BASE (0x00018000)
#define RP1_CLOCK_LEN 0x10200
#define RP1_GPCLK_OE_CTRL (0x000 / 4)
#define RP1_GP0_CTRL (0x174 / 4)
#define RP1_GP0_DIV_INT (0x178 / 4)
#define RP1_GP0_DIV_FRAC (0x17c / 4)
#define RP1_CLK_CTRL_ENABLE (1 << 11)
#define RP1_CLK_CTRL_AUXSRC_SHIFT 5
#define RP1_CLK_CTRL_AUXSRC_MASK (0x1f << RP1_CLK_CTRL_AUXSRC_SHIFT)
#define RP1_CLK_GP0_SRC_PLL_SYS (6 << RP1_CLK_CTRL_AUXSRC_SHIFT)
#define RP1_GPIO0_BASE (0x000D0000)
#define RP1_GPIO0_LEN 0x80
// PADS_BANK0: the output buffer sits behind the function mux. OD ("output
// disable") resets to 1, so muxing a clock onto a pin is not enough - the pad
// has to be opened too, or the pin stays silent. DRIVE also defaults to 4 mA,
// which is why the BCM2835 "max power" call did nothing on the RP1.
#define RP1_PADS_BASE (0x000F0000)
#define RP1_PADS_LEN 0x100
#define RP1_PAD_REG(gpio) ((0x04 + (gpio) * 4) / 4)
#define RP1_PAD_OD (1 << 7)
#define RP1_PAD_IE (1 << 6)
#define RP1_PAD_DRIVE_MASK (3 << 4)
#define RP1_PAD_DRIVE_12MA (3 << 4)
#define RP1_PAD_SLEWFAST (1 << 0)
#define RP1_GPIO_CTRL_OFFSET 0x4
#define RP1_GPIO_CTRL_FUNCSEL_MASK 0x1f
#define RP1_GPIO_CTRL_OUTOVER_MASK 0x3000
#define RP1_GPIO_CTRL_OEOVER_MASK 0xc000
#define RP1_GPIO_CTRL_FUNCSEL_ALT0 0x00 // GPIO4 = gpclk0, GPIO6 = gpclk2
#define RP1_GPIO_CTRL_FUNCSEL_GPIO 0x05
// PLL_SYS (offsets from RP1 clock manager base)
#define RP1_PLL_SYS_CS (0x08000 / 4)
#define RP1_PLL_SYS_FBDIV_INT (0x08008 / 4)
#define RP1_PLL_SYS_FBDIV_FRAC (0x0800c / 4)
#define RP1_PLL_SYS_PRIM (0x08010 / 4)
#define RP1_PLL_CS_REFDIV_MASK 0x3f
#define RP1_PLL_PRIM_DIV1_SHIFT 16
#define RP1_PLL_PRIM_DIV2_SHIFT 12
#define RP1_PLL_PRIM_DIV1_MASK 0x00070000
#define RP1_PLL_PRIM_DIV2_MASK 0x00007000
#define RP1_PLL_CS_LOCK (1u << 31)
#define RP1_PLL_PWR_PD (1 << 0)
#define RP1_PLL_PWR_DACPD (1 << 1)
#define RP1_PLL_PWR_DSMPD (1 << 2)
#define RP1_PLL_PWR_POSTDIVPD (1 << 3)
#define RP1_PLL_PWR_4PHASEPD (1 << 4)
#define RP1_PLL_PWR_VCOPD (1 << 5)
#define RP1_PLL_PWR_MASK 0x3f
// PLL_VIDEO: a fractional-N PLL that is idle unless DPI/DSI is in use. Its
// 24-bit feedback fraction is what lets the Pi 5 reach VHF/UHF, the same way
// the BCM2835 port modulates PLLC.
#define RP1_PLL_VIDEO_CS (0x10000 / 4)
#define RP1_PLL_VIDEO_PWR (0x10004 / 4)
#define RP1_PLL_VIDEO_FBDIV_INT (0x10008 / 4)
#define RP1_PLL_VIDEO_FBDIV_FRAC (0x1000c / 4)
#define RP1_PLL_VIDEO_PRIM (0x10010 / 4)
#define RP1_PLL_VIDEO_FBDIV_FRAC_BITS 24
// PLL_VIDEO VCO limits, measured on RP1 B0 with the on-chip frequency counter
// (every step exact from 600 MHz to 2 GHz). 1600 MHz is kept as a conservative
// ceiling since no datasheet figure is published.
// NB: PLL_VIDEO_CS' LOCK bit reads 1 even when the VCO is not producing the
// requested rate, so it must not be used as the only sanity check - staying
// inside this window is what actually keeps the output correct.
#define RP1_PLL_VCO_MIN 600000000.0
#define RP1_PLL_VCO_MAX 1600000000.0
// GP2 clock generator: AUXSRC 8 is pll_video, output enable bit 2, pin GPIO6.
#define RP1_GP2_CTRL (0x194 / 4)
#define RP1_GP2_DIV_INT (0x198 / 4)
#define RP1_GP2_DIV_FRAC (0x19c / 4)
#define RP1_CLK_GP2_SRC_PLL_VIDEO (8 << RP1_CLK_CTRL_AUXSRC_SHIFT)
#define RP1_GPCLK_OE_GP2 (1 << 2)
#define RP1_GP2_OUT_GPIO 6
#define RP1_GP2_DIV_INT_MAX 0xffff

namespace rp1 {
// 只匹配本库使用的引脚、复用功能、源和使能位，避免改动其他 GPIO。
inline bool matches_clock(int pin, uint32_t mux, uint32_t ctrl, uint32_t oe)
{
	if (pin != 4 && pin != RP1_GP2_OUT_GPIO)
		return false;
	unsigned source = pin == 4 ? RP1_CLK_GP0_SRC_PLL_SYS : RP1_CLK_GP2_SRC_PLL_VIDEO;
	unsigned mask = pin == 4 ? 1u : RP1_GPCLK_OE_GP2;
	return (mux & (RP1_GPIO_CTRL_FUNCSEL_MASK | RP1_GPIO_CTRL_OUTOVER_MASK |
		RP1_GPIO_CTRL_OEOVER_MASK)) == RP1_GPIO_CTRL_FUNCSEL_ALT0 &&
		(ctrl & RP1_CLK_CTRL_AUXSRC_MASK) == source &&
		(ctrl & RP1_CLK_CTRL_ENABLE) && (oe & mask);
}

inline bool video_busy(unsigned gp2, unsigned power, bool known, unsigned users)
{
	return (gp2 & RP1_CLK_CTRL_ENABLE) || (known ? users != 0 : !(power & RP1_PLL_PWR_PD));
}
}
// RP1 on-chip frequency counter (FC0)
#define RP1_FC0_REF_KHZ (0x0021c / 4)
#define RP1_FC0_MIN_KHZ (0x00220 / 4)
#define RP1_FC0_MAX_KHZ (0x00224 / 4)
#define RP1_FC0_DELAY (0x00228 / 4)
#define RP1_FC0_INTERVAL (0x0022c / 4)
#define RP1_FC0_SRC (0x00230 / 4)
#define RP1_FC0_STATUS (0x00234 / 4)
#define RP1_FC0_RESULT (0x00238 / 4)
#define RP1_FC0_STATUS_DONE (1 << 4)
#define RP1_FC0_STATUS_RUNNING (1 << 8)
#define RP1_FC0_GP0_SRC 1
#define RP1_FC0_RESULT_FRAC_SHIFT 5

#define CORECLK_CNTL (0x08 / 4)
#define CORECLK_DIV (0x0c / 4)
#define GPCLK_CNTL (0x70 / 4)
#define GPCLK_DIV (0x74 / 4)
#define GPCLK_CNTL_2 (0x80 / 4)
#define GPCLK_DIV_2 (0x84 / 4)
#define EMMCCLK_CNTL (0x1C0 / 4)
#define EMMCCLK_DIV (0x1C4 / 4)
#define CM_EMMC2CTL		(0x1d0/4)
#define CM_EMMC2DIV		(0x1d4/4)

#define CM_VPUCTL 0x008
#define CM_VPUDIV 0x00c
#define CM_SYSCTL 0x010
#define CM_SYSDIV 0x014
#define CM_PERIACTL 0x018
#define CM_PERIADIV 0x01c
#define CM_PERIICTL 0x020
#define CM_PERIIDIV 0x024
#define CM_H264CTL 0x028
#define CM_H264DIV 0x02c
#define CM_ISPCTL 0x030
#define CM_ISPDIV 0x034
#define CM_V3DCTL 0x038
#define CM_V3DDIV 0x03c
#define CM_CAM0CTL 0x040
#define CM_CAM0DIV 0x044
#define CM_CAM1CTL 0x048
#define CM_CAM1DIV 0x04c
#define CM_CCP2CTL 0x050
#define CM_CCP2DIV 0x054
#define CM_DSI0ECTL 0x058
#define CM_DSI0EDIV 0x05c
#define CM_DSI0PCTL 0x060
#define CM_DSI0PDIV 0x064
#define CM_DPICTL 0x068
#define CM_DPIDIV 0x06c
#define CM_GP0CTL 0x070
#define CM_GP0DIV 0x074
#define CM_GP1CTL 0x078
#define CM_GP1DIV 0x07c
#define CM_GP2CTL 0x080
#define CM_GP2DIV 0x084
#define CM_HSMCTL 0x088
#define CM_HSMDIV 0x08c
#define CM_OTPCTL 0x090
#define CM_OTPDIV 0x094
#define CM_PCMCTL 0x098
#define CM_PCMDIV 0x09c
#define CM_PWMCTL 0x0a0
#define CM_PWMDIV 0x0a4
#define CM_SLIMCTL 0x0a8
#define CM_SLIMDIV 0x0ac
#define CM_SMICTL 0x0b0
#define CM_SMIDIV 0x0b4
/* no definition for 0x0b8  and 0x0bc */
#define CM_TCNTCTL 0x0c0
#define CM_TCNT_SRC1_SHIFT 12
#define CM_TCNTCNT 0x0c4
#define CM_TECCTL 0x0c8
#define CM_TECDIV 0x0cc
#define CM_TD0CTL 0x0d0
#define CM_TD0DIV 0x0d4
#define CM_TD1CTL 0x0d8
#define CM_TD1DIV 0x0dc
#define CM_TSENSCTL 0x0e0
#define CM_TSENSDIV 0x0e4
#define CM_TIMERCTL 0x0e8
#define CM_TIMERDIV 0x0ec
#define CM_UARTCTL 0x0f0
#define CM_UARTDIV 0x0f4
#define CM_VECCTL 0x0f8
#define CM_VECDIV 0x0fc
#define CM_PULSECTL 0x190
#define CM_PULSEDIV 0x194
#define CM_SDCCTL 0x1a8
#define CM_SDCDIV 0x1ac
#define CM_ARMCTL 0x1b0
#define CM_AVEOCTL 0x1b8
#define CM_AVEODIV 0x1bc
#define CM_EMMCCTL 0x1c0
#define CM_EMMCDIV 0x1c4

#define CM_LOCK (0x114 / 4)
#define CM_LOCK_FLOCKH (1 << 12)
#define CM_LOCK_FLOCKD (1 << 11)
#define CM_LOCK_FLOCKC (1 << 10)
#define CM_LOCK_FLOCKB (1 << 9)
#define CM_LOCK_FLOCKA (1 << 8)

#define CM_PLLA (0x104 / 4)
/*
# define CM_PLL_ANARST			BIT(8)
# define CM_PLLA_HOLDPER		BIT(7)
# define CM_PLLA_LOADPER		BIT(6)
# define CM_PLLA_HOLDCORE		BIT(5)
# define CM_PLLA_LOADCORE		BIT(4)
# define CM_PLLA_HOLDCCP2		BIT(3)
# define CM_PLLA_LOADCCP2		BIT(2)
# define CM_PLLA_HOLDDSI0		BIT(1)
# define CM_PLLA_LOADDSI0		BIT(0)
*/
#define CM_PLLC (0x108 / 4)
#define CM_PLLD (0x10c / 4)
#define CM_PLLH (0x110 / 4)
#define CM_PLLB (0x170 / 4)

#define A2W_PLLA_ANA0 (0x1010 / 4)
#define A2W_PLLC_ANA0 (0x1030 / 4)
#define A2W_PLLD_ANA0 (0x1050 / 4)
#define A2W_PLLH_ANA0 (0x1070 / 4)
#define A2W_PLLB_ANA0 (0x10f0 / 4)
#define A2W_PLL_KA_SHIFT 7
#define A2W_PLL_KI_SHIFT 19
#define A2W_PLL_KP_SHIFT 15

#define PLLA_CTRL (0x1100 / 4)
#define PLLA_FRAC (0x1200 / 4)
#define PLLA_DSI0 (0x1300 / 4)
#define PLLA_CORE (0x1400 / 4)
#define PLLA_PER (0x1500 / 4)
#define PLLA_CCP2 (0x1600 / 4)

#define PLLB_CTRL (0x11e0 / 4)
#define PLLB_FRAC (0x12e0 / 4)
#define PLLB_ARM (0x13e0 / 4)
#define PLLB_SP0 (0x14e0 / 4)
#define PLLB_SP1 (0x15e0 / 4)
#define PLLB_SP2 (0x16e0 / 4)

#define PLLC_CTRL (0x1120 / 4)
#define PLLC_FRAC (0x1220 / 4)
#define PLLC_CORE2 (0x1320 / 4)
#define PLLC_CORE1 (0x1420 / 4)
#define PLLC_PER (0x1520 / 4)
#define PLLC_CORE0 (0x1620 / 4)

#define PLLD_CTRL (0x1140 / 4)
#define PLLD_FRAC (0x1240 / 4)
#define PLLD_DSI0 (0x1340 / 4)
#define PLLD_CORE (0x1440 / 4)
#define PLLD_PER (0x1540 / 4)
#define PLLD_DSI1 (0x1640 / 4)

#define PLLH_CTRL (0x1160 / 4)
#define PLLH_FRAC (0x1260 / 4)
#define PLLH_AUX (0x1360 / 4)
#define PLLH_RCAL (0x1460 / 4)
#define PLLH_PIX (0x1560 / 4)
#define PLLH_STS (0x1660 / 4)

#define XOSC_CTRL (0x1190 / 4)
//#define XOSC_FREQUENCY 19200000
//#define XOSC_FREQUENCY 54000000
//Parent PLL
enum
{
	clk_gnd,
	clk_osc,
	clk_debug0,
	clk_debug1,
	clk_plla,
	clk_pllc,
	clk_plld,
	clk_hdmi
};

class clkgpio : public gpio
{
  protected:
	explicit clkgpio(Deferred tag) : gpio(tag), gengpio(tag) {}
	bool InitRP1Sender();
	int pllnumber;
	int Mash;
	uint64_t Pllfrequency;
	bool ModulateFromMasterPLL = false;
	uint64_t CentralFrequency = 0;
	generalgpio gengpio;
	double clk_ppm = 0;
	bool clk_ppm_from_user = false;

  public:
	int PllFixDivider = 8; //Fix divider from the master clock in advanced mode

	clkgpio();
	~clkgpio();
	int SetPllNumber(int PllNo, int MashType);
	uint64_t GetPllFrequency(int PllNo);
	void print_clock_tree(void);
	int SetFrequency(double Frequency);
	int SetClkDivFrac(uint32_t Div, uint32_t Frac);
	void SetPhase(bool inversed);
	void SetAdvancedPllMode(bool Advanced);
	int SetCenterFrequency(uint64_t Frequency, int Bandwidth);
	double GetFrequencyResolution();
	double GetRealFrequency(double Frequency);
	int ComputeBestLO(uint64_t Frequency, int Bandwidth);
	int SetMasterMultFrac(uint32_t Mult, uint32_t Frac);
	uint32_t GetMasterFrac(double Frequency);
	int SetRP1Frequency(double Frequency);
	double GetRP1Gp0Master();
	double RP1PpmFactor();
	int SetRP1VideoPllFrequency(double Frequency);
	void RestoreRP1VideoPll();
	void SetRP1Drive(int ma);
	// Fast paths for the burst backends: key the carrier without touching the
	// synthesiser, and retune inside the current VCO integer with one write.
	void KeyRP1Carrier(bool on);
	bool SetRP1FrequencyFast(double Frequency);
	void SetRP1ModulationMode(bool on);
	void OpenRP1Pad(int gpio);
	void RestoreRP1Pad();
	void RestoreRP1Gp0();
	void StopRP1All();
	void enableclk(int gpio);
	void disableclk(int gpio);
	void Setppm(double ppm);
	void SetppmFromNTP();
	void SetPLLMasterLoop(int Ki, int Kp, int Ka);
	volatile uint32_t *rp1_gpioreg = NULL;
	volatile uint32_t *rp1_padreg = NULL;
	uint32_t rp1_pad_saved = 0;
	uint32_t rp1_ctrl_saved = 0;
	uint32_t rp1_gp0_saved[3] = {};
	uint32_t rp1_oe_saved = 0;
	bool rp1_gp0_saved_valid = false;
	bool rp1_keyed = true;
	int rp1_pad_drive_ma = 12;
	uint32_t rp1_pad_open_value = 0;   // pad word with the output enabled
	uint32_t rp1_vco_fbdiv_int = 0;    // current plan, for SetRP1FrequencyFast
	double rp1_post_div = 1.0;
	double rp1_xosc = 0.0;
	bool rp1_want_dsm = false;
	int rp1_pad_saved_gpio = -1;
	// RP1 high band: set once SetRP1VideoPllFrequency() has taken over
	// pll_video, so enableclk()/disableclk() use GPIO6 instead of GPIO4 and
	// the PLL gets handed back on the way out.
	bool rp1_video_active = false;
	uint32_t rp1_video_saved[8];
	bool rp1_video_saved_valid = false;
};

//************************************ PWM GPIO ***************************************

#define PWM_BASE (0x0020C000)
#define PWM_LEN 0x28

#define PWM_CTL (0x00 / 4)
#define PWM_DMAC (0x08 / 4)
#define PWM_RNG1 (0x10 / 4)
#define PWM_RNG2 (0x20 / 4)
#define PWM_FIFO (0x18 / 4)

#define PWMCLK_CNTL (40) // Clk register
#define PWMCLK_DIV (41)  // Clk register

#define PWMCTL_MSEN2 (1 << 15)
#define PWMCTL_USEF2 (1 << 13)
#define PWMCTL_RPTL2 (1 << 10)
#define PWMCTL_MODE2 (1 << 9)
#define PWMCTL_PWEN2 (1 << 8)

#define PWMCTL_MSEN1 (1 << 7)
#define PWMCTL_CLRF (1 << 6)
#define PWMCTL_USEF1 (1 << 5)
#define PWMCTL_POLA1 (1 << 4)
#define PWMCTL_RPTL1 (1 << 2)
#define PWMCTL_MODE1 (1 << 1)
#define PWMCTL_PWEN1 (1 << 0)
#define PWMDMAC_ENAB (1 << 31)
#define PWMDMAC_THRSHLD ((15 << 8) | (15 << 0))
enum pwmmode
{
	pwm1pin,
	pwm2pin,
	pwm1pinrepeat
};

class pwmgpio : public gpio
{
  protected:
	clkgpio clk;
	int pllnumber;
	int Mash;
	int Prediv; //Range of PWM
	uint64_t Pllfrequency;
	bool ModulateFromMasterPLL = false;
	int ModePwm = pwm1pin;
	generalgpio gengpio;

  public:
	pwmgpio();
	~pwmgpio();
	int SetPllNumber(int PllNo, int MashType);
	uint64_t GetPllFrequency(int PllNo);
	int SetFrequency(uint64_t Frequency);
	int SetPrediv(int predivisor);
	void SetMode(int Mode);
	void enablepwm(int gpio, int PwmNumber);
	void disablepwm(int gpio);
};

//******************************* PCM GPIO (I2S) ***********************************
#define PCM_BASE (0x00203000)
#define PCM_LEN 0x24

#define PCM_CS_A (0x00 / 4)
#define PCM_FIFO_A (0x04 / 4)
#define PCM_MODE_A (0x08 / 4)
#define PCM_RXC_A (0x0c / 4)
#define PCM_TXC_A (0x10 / 4)
#define PCM_DREQ_A (0x14 / 4)
#define PCM_INTEN_A (0x18 / 4)
#define PCM_INT_STC_A (0x1c / 4)
#define PCM_GRAY (0x20 / 4)

#define PCMCLK_CNTL (38) // Clk register
#define PCMCLK_DIV (39)  // Clk register

class pcmgpio : public gpio
{
  protected:
	clkgpio clk;
	int pllnumber;
	int Mash;
	int Prediv; //Range of PCM

	uint64_t Pllfrequency;
	int SetPrediv(int predivisor);

  public:
	pcmgpio();
	~pcmgpio();
	int SetPllNumber(int PllNo, int MashType);
	uint64_t GetPllFrequency(int PllNo);
	int SetFrequency(uint64_t Frequency);
	int ComputePrediv(uint64_t Frequency);
};

//******************************* PAD GPIO (Amplitude) ***********************************
#define PADS_GPIO (0x00100000)
#define PADS_GPIO_LEN (0x40 / 4)

#define PADS_GPIO_0 (0x2C / 4)
#define PADS_GPIO_1 (0x30 / 4)
#define PADS_GPIO_2 (0x34 / 4)

class padgpio : public gpio
{

  public:
	padgpio();
	~padgpio();
	int setlevel(int level);
};

enum dma_common_reg
{
	dma_pllc_frac = 0x7E000000 + (PLLC_FRAC << 2) + CLK_BASE,
	dma_pwm = 0x7E000000 + (PWM_FIFO << 2) + PWM_BASE,
	dma_pcm = 0x7E000000 + (PCM_FIFO_A << 2) + PCM_BASE,
	dma_fsel = 0x7E000000 + (GPFSEL0 << 2) + GENERAL_BASE,
	dma_pad = 0x7E000000 + (PADS_GPIO_0 << 2) + PADS_GPIO
};

#endif

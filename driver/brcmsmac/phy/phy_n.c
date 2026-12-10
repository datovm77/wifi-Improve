// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2010 Broadcom Corporation
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/cordic.h>

#include <brcm_hw_ids.h>
#include <aiutils.h>
#include <chipcommon.h>
#include <pmu.h>
#include <d11.h>
#include <phy_shim.h>
#include "phy_int.h"
#include "phy_hal.h"
#include "phy_radio.h"
#include "phyreg_n.h"
#include "phytbl_n.h"
#include "soc.h"

#define READ_RADIO_REG2(pi, radio_type, jspace, core, reg_name)	\
	read_radio_reg(pi, radio_type##_##jspace##_##reg_name |	\
		       ((core == PHY_CORE_0) ? \
			radio_type##_##jspace##0 : \
			radio_type##_##jspace##1))

#define WRITE_RADIO_REG2(pi, radio_type, jspace, core, reg_name, value)	\
	write_radio_reg(pi, radio_type##_##jspace##_##reg_name | \
			((core ==  PHY_CORE_0) ? \
			 radio_type##_##jspace##0 : \
			 radio_type##_##jspace##1), value)

#define WRITE_RADIO_SYN(pi, radio_type, reg_name, value) \
	write_radio_reg(pi, radio_type##_##SYN##_##reg_name, value)

#define READ_RADIO_REG3(pi, radio_type, jspace, core, reg_name)	\
	read_radio_reg(pi, ((core == PHY_CORE_0) ? \
			    radio_type##_##jspace##0##_##reg_name : \
			    radio_type##_##jspace##1##_##reg_name))

#define WRITE_RADIO_REG3(pi, radio_type, jspace, core, reg_name, value)	\
	write_radio_reg(pi, ((core ==  PHY_CORE_0) ? \
			     radio_type##_##jspace##0##_##reg_name : \
			     radio_type##_##jspace##1##_##reg_name), \
			value)

#define READ_RADIO_REG4(pi, radio_type, jspace, core, reg_name)	\
	read_radio_reg(pi, ((core == PHY_CORE_0) ? \
			     radio_type##_##reg_name##_##jspace##0 : \
			     radio_type##_##reg_name##_##jspace##1))

#define WRITE_RADIO_REG4(pi, radio_type, jspace, core, reg_name, value)	\
	write_radio_reg(pi, ((core == PHY_CORE_0) ? \
			radio_type##_##reg_name##_##jspace##0 : \
			radio_type##_##reg_name##_##jspace##1), \
			value)

#define NPHY_IS_SROM_REINTERPRET NREV_GE(pi->pubpi.phy_rev, 5)

#define NPHY_RSSICAL_MAXREAD 31

#define NPHY_RSSICAL_NPOLL 8
#define NPHY_RSSICAL_MAXD  (1<<20)
#define NPHY_MIN_RXIQ_PWR 2

#define NPHY_RSSICAL_W1_TARGET 25
#define NPHY_RSSICAL_W2_TARGET NPHY_RSSICAL_W1_TARGET
#define NPHY_RSSICAL_NB_TARGET 0

#define NPHY_RSSICAL_W1_TARGET_REV3 29
#define NPHY_RSSICAL_W2_TARGET_REV3 NPHY_RSSICAL_W1_TARGET_REV3

#define NPHY_CALSANITY_RSSI_NB_MAX_POS  9
#define NPHY_CALSANITY_RSSI_NB_MAX_NEG -9
#define NPHY_CALSANITY_RSSI_W1_MAX_POS  12
#define NPHY_CALSANITY_RSSI_W1_MAX_NEG (NPHY_RSSICAL_W1_TARGET - \
					NPHY_RSSICAL_MAXREAD)
#define NPHY_CALSANITY_RSSI_W2_MAX_POS  NPHY_CALSANITY_RSSI_W1_MAX_POS
#define NPHY_CALSANITY_RSSI_W2_MAX_NEG (NPHY_RSSICAL_W2_TARGET - \
					NPHY_RSSICAL_MAXREAD)
#define NPHY_RSSI_SXT(x) ((s8) (-((x) & 0x20) + ((x) & 0x1f)))
#define NPHY_RSSI_NB_VIOL(x)  (((x) > NPHY_CALSANITY_RSSI_NB_MAX_POS) || \
			       ((x) < NPHY_CALSANITY_RSSI_NB_MAX_NEG))
#define NPHY_RSSI_W1_VIOL(x)  (((x) > NPHY_CALSANITY_RSSI_W1_MAX_POS) || \
			       ((x) < NPHY_CALSANITY_RSSI_W1_MAX_NEG))
#define NPHY_RSSI_W2_VIOL(x)  (((x) > NPHY_CALSANITY_RSSI_W2_MAX_POS) || \
			       ((x) < NPHY_CALSANITY_RSSI_W2_MAX_NEG))

#define NPHY_N_GCTL 0x66

#define NPHY_PAPD_EPS_TBL_SIZE 64
#define NPHY_NUM_DIG_FILT_COEFFS 15

#define NPHY_PAPD_COMP_ON  1

#define NPHY_SROM_TEMPSHIFT             32
#define NPHY_SROM_MAXTEMPOFFSET         16
#define NPHY_SROM_MINTEMPOFFSET         -16

#define NPHY_CAL_MAXTEMPDELTA           64

#define NPHY_NOISEVAR_TBLLEN40 256
#define NPHY_NOISEVAR_TBLLEN20 128

#define NPHY_ANARXLPFBW_REDUCTIONFACT 7

#define NPHY_ADJUSTED_MINCRSPOWER 0x1e

/* 5357 Chip specific ChipControl register bits */
#define CCTRL5357_EXTPA            (1<<14) /* extPA in ChipControl 1, bit 14 */
#define CCTRL5357_ANT_MUX_2o3      (1<<15) /* 2o3 in ChipControl 1, bit 15 */

#define NPHY_CAL_TSSISAMPS      64

#define MAX_205x_RCAL_WAITLOOPS 10000

#define NPHY_RXCAL_TONEAMP 181
#define NPHY_RXCAL_TONEFREQ_40MHz 4000
#define NPHY_RXCAL_TONEFREQ_20MHz 2000

#define TXFILT_SHAPING_OFDM20   0
#define TXFILT_SHAPING_OFDM40   1
#define TXFILT_SHAPING_CCK      2
#define TXFILT_DEFAULT_OFDM20   3
#define TXFILT_DEFAULT_OFDM40   4

struct nphy_iqcal_params {
	u16 txlpf;
	u16 txgm;
	u16 pga;
	u16 pad;
	u16 ipa;
	u16 cal_gain;
	u16 ncorr[5];
};

struct nphy_txiqcal_ladder {
	u8 percent;
	u8 g_env;
};

struct nphy_ipa_txcalgains {
	struct nphy_txgains gains;
	bool useindex;
	u8 index;
};

struct nphy_papd_restore_state {
	u16 fbmix[2];
	u16 vga_master[2];
	u16 intpa_master[2];
	u16 afectrl[2];
	u16 afeoverride[2];
	u16 pwrup[2];
	u16 atten[2];
	u16 mm;
};

struct nphy_ipa_txrxgain {
	u16 hpvga;
	u16 lpf_biq1;
	u16 lpf_biq0;
	u16 lna2;
	u16 lna1;
	s8 txpwrindex;
};

#define NPHY_IPA_RXCAL_MAXGAININDEX (6 - 1)

static const struct nphy_ipa_txrxgain nphy_ipa_rxcal_gaintbl_5GHz[] = {
	{0, 0, 0, 0, 0, 100},
	{0, 0, 0, 0, 0, 50},
	{0, 0, 0, 0, 0, -1},
	{0, 0, 0, 3, 0, -1},
	{0, 0, 3, 3, 0, -1},
	{0, 2, 3, 3, 0, -1}
};

static const struct nphy_ipa_txrxgain nphy_ipa_rxcal_gaintbl_2GHz[] = {
	{0, 0, 0, 0, 0, 128},
	{0, 0, 0, 0, 0, 70},
	{0, 0, 0, 0, 0, 20},
	{0, 0, 0, 3, 0, 20},
	{0, 0, 3, 3, 0, 20},
	{0, 2, 3, 3, 0, 20}
};

enum {
	NPHY_RXCAL_GAIN_INIT = 0,
	NPHY_RXCAL_GAIN_UP,
	NPHY_RXCAL_GAIN_DOWN
};

#define wlc_phy_get_papd_nphy(pi) \
	(read_phy_reg((pi), 0x1e7) & \
	 ((0x1 << 15) |	\
	  (0x1 << 14) |	\
	  (0x1 << 13)))

static const u16 NPHY_IPA_REV4_txdigi_filtcoeffs[][NPHY_NUM_DIG_FILT_COEFFS] = {
	{-377, 137, -407, 208, -1527, 956, 93, 186, 93,
	 230, -44, 230, 201, -191, 201},
	{-77, 20, -98, 49, -93, 60, 56, 111, 56, 26, -5,
	 26, 34, -32, 34},
	{-360, 164, -376, 164, -1533, 576, 308, -314, 308,
	 121, -73, 121, 91, 124, 91},
	{-295, 200, -363, 142, -1391, 826, 151, 301, 151,
	 151, 301, 151, 602, -752, 602},
	{-92, 58, -96, 49, -104, 44, 17, 35, 17,
	 12, 25, 12, 13, 27, 13},
	{-375, 136, -399, 209, -1479, 949, 130, 260, 130,
	 230, -44, 230, 201, -191, 201},
	{0xed9, 0xc8, 0xe95, 0x8e, 0xa91, 0x33a, 0x97, 0x12d, 0x97,
	 0x97, 0x12d, 0x97, 0x25a, 0xd10, 0x25a}
};

struct chan_info_nphy_radio205x {
	u16 chan;
	u16 freq;
	u8 RF_SYN_pll_vcocal1;
	u8 RF_SYN_pll_vcocal2;
	u8 RF_SYN_pll_refdiv;
	u8 RF_SYN_pll_mmd2;
	u8 RF_SYN_pll_mmd1;
	u8 RF_SYN_pll_loopfilter1;
	u8 RF_SYN_pll_loopfilter2;
	u8 RF_SYN_pll_loopfilter3;
	u8 RF_SYN_pll_loopfilter4;
	u8 RF_SYN_pll_loopfilter5;
	u8 RF_SYN_reserved_addr27;
	u8 RF_SYN_reserved_addr28;
	u8 RF_SYN_reserved_addr29;
	u8 RF_SYN_logen_VCOBUF1;
	u8 RF_SYN_logen_MIXER2;
	u8 RF_SYN_logen_BUF3;
	u8 RF_SYN_logen_BUF4;
	u8 RF_RX0_lnaa_tune;
	u8 RF_RX0_lnag_tune;
	u8 RF_TX0_intpaa_boost_tune;
	u8 RF_TX0_intpag_boost_tune;
	u8 RF_TX0_pada_boost_tune;
	u8 RF_TX0_padg_boost_tune;
	u8 RF_TX0_pgaa_boost_tune;
	u8 RF_TX0_pgag_boost_tune;
	u8 RF_TX0_mixa_boost_tune;
	u8 RF_TX0_mixg_boost_tune;
	u8 RF_RX1_lnaa_tune;
	u8 RF_RX1_lnag_tune;
	u8 RF_TX1_intpaa_boost_tune;
	u8 RF_TX1_intpag_boost_tune;
	u8 RF_TX1_pada_boost_tune;
	u8 RF_TX1_padg_boost_tune;
	u8 RF_TX1_pgaa_boost_tune;
	u8 RF_TX1_pgag_boost_tune;
	u8 RF_TX1_mixa_boost_tune;
	u8 RF_TX1_mixg_boost_tune;
	u16 PHY_BW1a;
	u16 PHY_BW2;
	u16 PHY_BW3;
	u16 PHY_BW4;
	u16 PHY_BW5;
	u16 PHY_BW6;
};

struct nphy_sfo_cfg {
	u16 PHY_BW1a;
	u16 PHY_BW2;
	u16 PHY_BW3;
	u16 PHY_BW4;
	u16 PHY_BW5;
	u16 PHY_BW6;
};

static const struct chan_info_nphy_radio205x chan_info_nphyrev6_2056v11[] = {
	{
	 184, 4920, 0xff, 0x01, 0x01, 0x01, 0xec, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x00, 0x00, 0x00, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07b4, 0x07b0, 0x07ac, 0x0214, 0x0215, 0x0216},
	{
	 186, 4930, 0xff, 0x01, 0x01, 0x01, 0xed, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x00, 0x00, 0x00, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07b8, 0x07b4, 0x07b0, 0x0213, 0x0214, 0x0215},
	{
	 188, 4940, 0xff, 0x01, 0x01, 0x01, 0xee, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x00, 0x00, 0x00, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07bc, 0x07b8, 0x07b4, 0x0212, 0x0213, 0x0214},
	{
	 190, 4950, 0xff, 0x01, 0x01, 0x01, 0xef, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x00, 0x00, 0x00, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07c0, 0x07bc, 0x07b8, 0x0211, 0x0212, 0x0213},
	{
	 192, 4960, 0xff, 0x01, 0x01, 0x01, 0xf0, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07c4, 0x07c0, 0x07bc, 0x020f, 0x0211, 0x0212},
	{
	 194, 4970, 0xff, 0x01, 0x01, 0x01, 0xf1, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07c8, 0x07c4, 0x07c0, 0x020e, 0x020f, 0x0211},
	{
	 196, 4980, 0xff, 0x01, 0x01, 0x01, 0xf2, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07cc, 0x07c8, 0x07c4, 0x020d, 0x020e, 0x020f},
	{
	 198, 4990, 0xff, 0x01, 0x01, 0x01, 0xf3, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07d0, 0x07cc, 0x07c8, 0x020c, 0x020d, 0x020e},
	{
	 200, 5000, 0xff, 0x01, 0x01, 0x01, 0xf4, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07d4, 0x07d0, 0x07cc, 0x020b, 0x020c, 0x020d},
	{
	 202, 5010, 0xff, 0x01, 0x01, 0x01, 0xf5, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07d8, 0x07d4, 0x07d0, 0x020a, 0x020b, 0x020c},
	{
	 204, 5020, 0xf7, 0x01, 0x01, 0x01, 0xf6, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07dc, 0x07d8, 0x07d4, 0x0209, 0x020a, 0x020b},
	{
	 206, 5030, 0xf7, 0x01, 0x01, 0x01, 0xf7, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07e0, 0x07dc, 0x07d8, 0x0208, 0x0209, 0x020a},
	{
	 208, 5040, 0xef, 0x01, 0x01, 0x01, 0xf8, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07e4, 0x07e0, 0x07dc, 0x0207, 0x0208, 0x0209},
	{
	 210, 5050, 0xef, 0x01, 0x01, 0x01, 0xf9, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07e8, 0x07e4, 0x07e0, 0x0206, 0x0207, 0x0208},
	{
	 212, 5060, 0xe6, 0x01, 0x01, 0x01, 0xfa, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfe, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfe, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07ec, 0x07e8, 0x07e4, 0x0205, 0x0206, 0x0207},
	{
	 214, 5070, 0xe6, 0x01, 0x01, 0x01, 0xfb, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfd, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfd, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07f0, 0x07ec, 0x07e8, 0x0204, 0x0205, 0x0206},
	{
	 216, 5080, 0xde, 0x01, 0x01, 0x01, 0xfc, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfd, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfd, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07f4, 0x07f0, 0x07ec, 0x0203, 0x0204, 0x0205},
	{
	 218, 5090, 0xde, 0x01, 0x01, 0x01, 0xfd, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x01, 0x01, 0x01, 0x8f, 0x0f, 0x00, 0xff, 0xfd, 0x00, 0x09, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfd, 0x00, 0x09, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07f8, 0x07f4, 0x07f0, 0x0202, 0x0203, 0x0204},
	{
	 220, 5100, 0xd6, 0x01, 0x01, 0x01, 0xfe, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfd, 0x00, 0x08, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfd, 0x00, 0x08, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x07fc, 0x07f8, 0x07f4, 0x0201, 0x0202, 0x0203},
	{
	 222, 5110, 0xd6, 0x01, 0x01, 0x01, 0xff, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfc, 0x00, 0x08, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfc, 0x00, 0x08, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x0800, 0x07fc, 0x07f8, 0x0200, 0x0201, 0x0202},
	{
	 224, 5120, 0xce, 0x01, 0x01, 0x02, 0x00, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfc, 0x00, 0x08, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfc, 0x00, 0x08, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x0804, 0x0800, 0x07fc, 0x01ff, 0x0200, 0x0201},
	{
	 226, 5130, 0xce, 0x01, 0x01, 0x02, 0x01, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfc, 0x00, 0x08, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfc, 0x00, 0x08, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x0808, 0x0804, 0x0800, 0x01fe, 0x01ff, 0x0200},
	{
	 228, 5140, 0xc6, 0x01, 0x01, 0x02, 0x02, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfb, 0x00, 0x08, 0x00, 0x77,
	 0x00, 0x0f, 0x00, 0x6f, 0x00, 0xfb, 0x00, 0x08, 0x00, 0x77, 0x00, 0x0f,
	 0x00, 0x6f, 0x00, 0x080c, 0x0808, 0x0804, 0x01fd, 0x01fe, 0x01ff},
	{
	 32, 5160, 0xbe, 0x01, 0x01, 0x02, 0x04, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfa, 0x00, 0x07, 0x00, 0x77,
	 0x00, 0x0e, 0x00, 0x6f, 0x00, 0xfa, 0x00, 0x07, 0x00, 0x77, 0x00, 0x0e,
	 0x00, 0x6f, 0x00, 0x0814, 0x0810, 0x080c, 0x01fb, 0x01fc, 0x01fd},
	{
	 34, 5170, 0xbe, 0x01, 0x01, 0x02, 0x05, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xfa, 0x00, 0x07, 0x00, 0x77,
	 0x00, 0x0e, 0x00, 0x6f, 0x00, 0xfa, 0x00, 0x07, 0x00, 0x77, 0x00, 0x0e,
	 0x00, 0x6f, 0x00, 0x0818, 0x0814, 0x0810, 0x01fa, 0x01fb, 0x01fc},
	{
	 36, 5180, 0xb6, 0x01, 0x01, 0x02, 0x06, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xf9, 0x00, 0x06, 0x00, 0x77,
	 0x00, 0x0e, 0x00, 0x6f, 0x00, 0xf9, 0x00, 0x06, 0x00, 0x77, 0x00, 0x0e,
	 0x00, 0x6f, 0x00, 0x081c, 0x0818, 0x0814, 0x01f9, 0x01fa, 0x01fb},
	{
	 38, 5190, 0xb6, 0x01, 0x01, 0x02, 0x07, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xf9, 0x00, 0x06, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xf9, 0x00, 0x06, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x0820, 0x081c, 0x0818, 0x01f8, 0x01f9, 0x01fa},
	{
	 40, 5200, 0xaf, 0x01, 0x01, 0x02, 0x08, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xf9, 0x00, 0x05, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xf9, 0x00, 0x05, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x0824, 0x0820, 0x081c, 0x01f7, 0x01f8, 0x01f9},
	{
	 42, 5210, 0xaf, 0x01, 0x01, 0x02, 0x09, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8f, 0x0f, 0x00, 0xff, 0xf9, 0x00, 0x05, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xf9, 0x00, 0x05, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x0828, 0x0824, 0x0820, 0x01f6, 0x01f7, 0x01f8},
	{
	 44, 5220, 0xa7, 0x01, 0x01, 0x02, 0x0a, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8e, 0x0f, 0x00, 0xfe, 0xd8, 0x00, 0x05, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xd8, 0x00, 0x05, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x082c, 0x0828, 0x0824, 0x01f5, 0x01f6, 0x01f7},
	{
	 46, 5230, 0xa7, 0x01, 0x01, 0x02, 0x0b, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8e, 0x0f, 0x00, 0xee, 0xd8, 0x00, 0x05, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xd8, 0x00, 0x05, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x0830, 0x082c, 0x0828, 0x01f4, 0x01f5, 0x01f6},
	{
	 48, 5240, 0xa0, 0x01, 0x01, 0x02, 0x0c, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8e, 0x0f, 0x00, 0xee, 0xc8, 0x00, 0x05, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xc8, 0x00, 0x05, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x0834, 0x0830, 0x082c, 0x01f3, 0x01f4, 0x01f5},
	{
	 50, 5250, 0xa0, 0x01, 0x01, 0x02, 0x0d, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8e, 0x0f, 0x00, 0xed, 0xc7, 0x00, 0x05, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xc7, 0x00, 0x05, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x0838, 0x0834, 0x0830, 0x01f2, 0x01f3, 0x01f4},
	{
	 52, 5260, 0x98, 0x01, 0x01, 0x02, 0x0e, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x02, 0x02, 0x02, 0x8e, 0x0e, 0x00, 0xed, 0xc7, 0x00, 0x04, 0x00, 0x77,
	 0x00, 0x0d, 0x00, 0x6f, 0x00, 0xc7, 0x00, 0x04, 0x00, 0x77, 0x00, 0x0d,
	 0x00, 0x6f, 0x00, 0x083c, 0x0838, 0x0834, 0x01f1, 0x01f2, 0x01f3},
	{
	 54, 5270, 0x98, 0x01, 0x01, 0x02, 0x0f, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8e, 0x0e, 0x00, 0xed, 0xc7, 0x00, 0x04, 0x00, 0x77,
	 0x00, 0x0c, 0x00, 0x6f, 0x00, 0xc7, 0x00, 0x04, 0x00, 0x77, 0x00, 0x0c,
	 0x00, 0x6f, 0x00, 0x0840, 0x083c, 0x0838, 0x01f0, 0x01f1, 0x01f2},
	{
	 56, 5280, 0x91, 0x01, 0x01, 0x02, 0x10, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0e, 0x00, 0xdc, 0xb7, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0c, 0x00, 0x6f, 0x00, 0xb7, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0c,
	 0x00, 0x6f, 0x00, 0x0844, 0x0840, 0x083c, 0x01f0, 0x01f0, 0x01f1},
	{
	 58, 5290, 0x91, 0x01, 0x01, 0x02, 0x11, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0e, 0x00, 0xdc, 0xb7, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0c, 0x00, 0x6f, 0x00, 0xb7, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0c,
	 0x00, 0x6f, 0x00, 0x0848, 0x0844, 0x0840, 0x01ef, 0x01f0, 0x01f0},
	{
	 60, 5300, 0x8a, 0x01, 0x01, 0x02, 0x12, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0e, 0x00, 0xdc, 0xb7, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0c, 0x00, 0x6f, 0x00, 0xb7, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0c,
	 0x00, 0x6f, 0x00, 0x084c, 0x0848, 0x0844, 0x01ee, 0x01ef, 0x01f0},
	{
	 62, 5310, 0x8a, 0x01, 0x01, 0x02, 0x13, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0e, 0x00, 0xdc, 0xb7, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0c, 0x00, 0x6f, 0x00, 0xb7, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0c,
	 0x00, 0x6f, 0x00, 0x0850, 0x084c, 0x0848, 0x01ed, 0x01ee, 0x01ef},
	{
	 64, 5320, 0x83, 0x01, 0x01, 0x02, 0x14, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0e, 0x00, 0xdb, 0xb7, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0c, 0x00, 0x6f, 0x00, 0xb7, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0c,
	 0x00, 0x6f, 0x00, 0x0854, 0x0850, 0x084c, 0x01ec, 0x01ed, 0x01ee},
	{
	 66, 5330, 0x83, 0x01, 0x01, 0x02, 0x15, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0d, 0x00, 0xcb, 0xa6, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0b, 0x00, 0x6f, 0x00, 0xa6, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0b,
	 0x00, 0x6f, 0x00, 0x0858, 0x0854, 0x0850, 0x01eb, 0x01ec, 0x01ed},
	{
	 68, 5340, 0x7c, 0x01, 0x01, 0x02, 0x16, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8d, 0x0d, 0x00, 0xca, 0xa6, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0b, 0x00, 0x6f, 0x00, 0xa6, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0b,
	 0x00, 0x6f, 0x00, 0x085c, 0x0858, 0x0854, 0x01ea, 0x01eb, 0x01ec},
	{
	 70, 5350, 0x7c, 0x01, 0x01, 0x02, 0x17, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0d, 0x00, 0xca, 0xa6, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0b, 0x00, 0x6f, 0x00, 0xa6, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0b,
	 0x00, 0x6f, 0x00, 0x0860, 0x085c, 0x0858, 0x01e9, 0x01ea, 0x01eb},
	{
	 72, 5360, 0x75, 0x01, 0x01, 0x02, 0x18, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0d, 0x00, 0xc9, 0x95, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x95, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x0864, 0x0860, 0x085c, 0x01e8, 0x01e9, 0x01ea},
	{
	 74, 5370, 0x75, 0x01, 0x01, 0x02, 0x19, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0d, 0x00, 0xc9, 0x95, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x95, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x0868, 0x0864, 0x0860, 0x01e7, 0x01e8, 0x01e9},
	{
	 76, 5380, 0x6e, 0x01, 0x01, 0x02, 0x1a, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0c, 0x00, 0xb8, 0x95, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x95, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x086c, 0x0868, 0x0864, 0x01e6, 0x01e7, 0x01e8},
	{
	 78, 5390, 0x6e, 0x01, 0x01, 0x02, 0x1b, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0c, 0x00, 0xb8, 0x84, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x0870, 0x086c, 0x0868, 0x01e5, 0x01e6, 0x01e7},
	{
	 80, 5400, 0x67, 0x01, 0x01, 0x02, 0x1c, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0c, 0x00, 0xb8, 0x84, 0x00, 0x03, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x03, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x0874, 0x0870, 0x086c, 0x01e5, 0x01e5, 0x01e6},
	{
	 82, 5410, 0x67, 0x01, 0x01, 0x02, 0x1d, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0c, 0x00, 0xb7, 0x84, 0x00, 0x02, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x02, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x0878, 0x0874, 0x0870, 0x01e4, 0x01e5, 0x01e5},
	{
	 84, 5420, 0x61, 0x01, 0x01, 0x02, 0x1e, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0c, 0x00, 0xa7, 0x84, 0x00, 0x02, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x02, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x087c, 0x0878, 0x0874, 0x01e3, 0x01e4, 0x01e5},
	{
	 86, 5430, 0x61, 0x01, 0x01, 0x02, 0x1f, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x03, 0x03, 0x03, 0x8c, 0x0b, 0x00, 0xa6, 0x84, 0x00, 0x02, 0x00, 0x77,
	 0x00, 0x0a, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x02, 0x00, 0x77, 0x00, 0x0a,
	 0x00, 0x6f, 0x00, 0x0880, 0x087c, 0x0878, 0x01e2, 0x01e3, 0x01e4},
	{
	 88, 5440, 0x5a, 0x01, 0x01, 0x02, 0x20, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8b, 0x0b, 0x00, 0xa6, 0x84, 0x00, 0x02, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x02, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x0884, 0x0880, 0x087c, 0x01e1, 0x01e2, 0x01e3},
	{
	 90, 5450, 0x5a, 0x01, 0x01, 0x02, 0x21, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8b, 0x0b, 0x00, 0x95, 0x84, 0x00, 0x01, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x01, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x0888, 0x0884, 0x0880, 0x01e0, 0x01e1, 0x01e2},
	{
	 92, 5460, 0x53, 0x01, 0x01, 0x02, 0x22, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8b, 0x0b, 0x00, 0x95, 0x84, 0x00, 0x01, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x84, 0x00, 0x01, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x088c, 0x0888, 0x0884, 0x01df, 0x01e0, 0x01e1},
	{
	 94, 5470, 0x53, 0x01, 0x01, 0x02, 0x23, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8b, 0x0b, 0x00, 0x94, 0x73, 0x00, 0x01, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x01, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x0890, 0x088c, 0x0888, 0x01de, 0x01df, 0x01e0},
	{
	 96, 5480, 0x4d, 0x01, 0x01, 0x02, 0x24, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x0a, 0x00, 0x84, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x0894, 0x0890, 0x088c, 0x01dd, 0x01de, 0x01df},
	{
	 98, 5490, 0x4d, 0x01, 0x01, 0x02, 0x25, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x0a, 0x00, 0x83, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x0898, 0x0894, 0x0890, 0x01dd, 0x01dd, 0x01de},
	{
	 100, 5500, 0x47, 0x01, 0x01, 0x02, 0x26, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x0a, 0x00, 0x82, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x089c, 0x0898, 0x0894, 0x01dc, 0x01dd, 0x01dd},
	{
	 102, 5510, 0x47, 0x01, 0x01, 0x02, 0x27, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x0a, 0x00, 0x82, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08a0, 0x089c, 0x0898, 0x01db, 0x01dc, 0x01dd},
	{
	 104, 5520, 0x40, 0x01, 0x01, 0x02, 0x28, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x0a, 0x00, 0x72, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08a4, 0x08a0, 0x089c, 0x01da, 0x01db, 0x01dc},
	{
	 106, 5530, 0x40, 0x01, 0x01, 0x02, 0x29, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x09, 0x00, 0x72, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08a8, 0x08a4, 0x08a0, 0x01d9, 0x01da, 0x01db},
	{
	 108, 5540, 0x3a, 0x01, 0x01, 0x02, 0x2a, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x8a, 0x09, 0x00, 0x71, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08ac, 0x08a8, 0x08a4, 0x01d8, 0x01d9, 0x01da},
	{
	 110, 5550, 0x3a, 0x01, 0x01, 0x02, 0x2b, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x89, 0x09, 0x00, 0x61, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08b0, 0x08ac, 0x08a8, 0x01d7, 0x01d8, 0x01d9},
	{
	 112, 5560, 0x34, 0x01, 0x01, 0x02, 0x2c, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x89, 0x09, 0x00, 0x61, 0x73, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x73, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08b4, 0x08b0, 0x08ac, 0x01d7, 0x01d7, 0x01d8},
	{
	 114, 5570, 0x34, 0x01, 0x01, 0x02, 0x2d, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x89, 0x09, 0x00, 0x61, 0x62, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x09, 0x00, 0x6f, 0x00, 0x62, 0x00, 0x00, 0x00, 0x77, 0x00, 0x09,
	 0x00, 0x6f, 0x00, 0x08b8, 0x08b4, 0x08b0, 0x01d6, 0x01d7, 0x01d7},
	{
	 116, 5580, 0x2e, 0x01, 0x01, 0x02, 0x2e, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x89, 0x08, 0x00, 0x60, 0x62, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x08, 0x00, 0x6f, 0x00, 0x62, 0x00, 0x00, 0x00, 0x77, 0x00, 0x08,
	 0x00, 0x6f, 0x00, 0x08bc, 0x08b8, 0x08b4, 0x01d5, 0x01d6, 0x01d7},
	{
	 118, 5590, 0x2e, 0x01, 0x01, 0x02, 0x2f, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x04, 0x04, 0x04, 0x89, 0x08, 0x00, 0x50, 0x61, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x08, 0x00, 0x6f, 0x00, 0x61, 0x00, 0x00, 0x00, 0x77, 0x00, 0x08,
	 0x00, 0x6f, 0x00, 0x08c0, 0x08bc, 0x08b8, 0x01d4, 0x01d5, 0x01d6},
	{
	 120, 5600, 0x28, 0x01, 0x01, 0x02, 0x30, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x89, 0x08, 0x00, 0x50, 0x51, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x08, 0x00, 0x6f, 0x00, 0x51, 0x00, 0x00, 0x00, 0x77, 0x00, 0x08,
	 0x00, 0x6f, 0x00, 0x08c4, 0x08c0, 0x08bc, 0x01d3, 0x01d4, 0x01d5},
	{
	 122, 5610, 0x28, 0x01, 0x01, 0x02, 0x31, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x89, 0x08, 0x00, 0x50, 0x51, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x08, 0x00, 0x6f, 0x00, 0x51, 0x00, 0x00, 0x00, 0x77, 0x00, 0x08,
	 0x00, 0x6f, 0x00, 0x08c8, 0x08c4, 0x08c0, 0x01d2, 0x01d3, 0x01d4},
	{
	 124, 5620, 0x21, 0x01, 0x01, 0x02, 0x32, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x89, 0x08, 0x00, 0x50, 0x50, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x07, 0x00, 0x6f, 0x00, 0x50, 0x00, 0x00, 0x00, 0x77, 0x00, 0x07,
	 0x00, 0x6f, 0x00, 0x08cc, 0x08c8, 0x08c4, 0x01d2, 0x01d2, 0x01d3},
	{
	 126, 5630, 0x21, 0x01, 0x01, 0x02, 0x33, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x88, 0x07, 0x00, 0x50, 0x50, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x07, 0x00, 0x6f, 0x00, 0x50, 0x00, 0x00, 0x00, 0x77, 0x00, 0x07,
	 0x00, 0x6f, 0x00, 0x08d0, 0x08cc, 0x08c8, 0x01d1, 0x01d2, 0x01d2},
	{
	 128, 5640, 0x1c, 0x01, 0x01, 0x02, 0x34, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x88, 0x07, 0x00, 0x40, 0x50, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x07, 0x00, 0x6f, 0x00, 0x50, 0x00, 0x00, 0x00, 0x77, 0x00, 0x07,
	 0x00, 0x6f, 0x00, 0x08d4, 0x08d0, 0x08cc, 0x01d0, 0x01d1, 0x01d2},
	{
	 130, 5650, 0x1c, 0x01, 0x01, 0x02, 0x35, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x88, 0x07, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x07, 0x00, 0x6f, 0x00, 0x40, 0x00, 0x00, 0x00, 0x77, 0x00, 0x07,
	 0x00, 0x6f, 0x00, 0x08d8, 0x08d4, 0x08d0, 0x01cf, 0x01d0, 0x01d1},
	{
	 132, 5660, 0x16, 0x01, 0x01, 0x02, 0x36, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x88, 0x07, 0x00, 0x40, 0x40, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6f, 0x00, 0x40, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6f, 0x00, 0x08dc, 0x08d8, 0x08d4, 0x01ce, 0x01cf, 0x01d0},
	{
	 134, 5670, 0x16, 0x01, 0x01, 0x02, 0x37, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x88, 0x07, 0x00, 0x40, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6f, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6f, 0x00, 0x08e0, 0x08dc, 0x08d8, 0x01ce, 0x01ce, 0x01cf},
	{
	 136, 5680, 0x10, 0x01, 0x01, 0x02, 0x38, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x06, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6f, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6f, 0x00, 0x08e4, 0x08e0, 0x08dc, 0x01cd, 0x01ce, 0x01ce},
	{
	 138, 5690, 0x10, 0x01, 0x01, 0x02, 0x39, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x06, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6f, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6f, 0x00, 0x08e8, 0x08e4, 0x08e0, 0x01cc, 0x01cd, 0x01ce},
	{
	 140, 5700, 0x0a, 0x01, 0x01, 0x02, 0x3a, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x06, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6e, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6e, 0x00, 0x08ec, 0x08e8, 0x08e4, 0x01cb, 0x01cc, 0x01cd},
	{
	 142, 5710, 0x0a, 0x01, 0x01, 0x02, 0x3b, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x06, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6e, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6e, 0x00, 0x08f0, 0x08ec, 0x08e8, 0x01ca, 0x01cb, 0x01cc},
	{
	 144, 5720, 0x0a, 0x01, 0x01, 0x02, 0x3c, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x06, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6e, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6e, 0x00, 0x08f4, 0x08f0, 0x08ec, 0x01c9, 0x01ca, 0x01cb},
	{
	 145, 5725, 0x03, 0x01, 0x02, 0x04, 0x79, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x06, 0x00, 0x30, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6e, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6e, 0x00, 0x08f6, 0x08f2, 0x08ee, 0x01c9, 0x01ca, 0x01cb},
	{
	 146, 5730, 0x0a, 0x01, 0x01, 0x02, 0x3d, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x05, 0x00, 0x20, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6e, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6e, 0x00, 0x08f8, 0x08f4, 0x08f0, 0x01c9, 0x01c9, 0x01ca},
	{
	 147, 5735, 0x03, 0x01, 0x02, 0x04, 0x7b, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x05, 0x00, 0x20, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6d, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6d, 0x00, 0x08fa, 0x08f6, 0x08f2, 0x01c8, 0x01c9, 0x01ca},
	{
	 148, 5740, 0x0a, 0x01, 0x01, 0x02, 0x3e, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x05, 0x00, 0x20, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6d, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6d, 0x00, 0x08fc, 0x08f8, 0x08f4, 0x01c8, 0x01c9, 0x01c9},
	{
	 149, 5745, 0xfe, 0x00, 0x02, 0x04, 0x7d, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x05, 0x00, 0x20, 0x30, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x06, 0x00, 0x6d, 0x00, 0x30, 0x00, 0x00, 0x00, 0x77, 0x00, 0x06,
	 0x00, 0x6d, 0x00, 0x08fe, 0x08fa, 0x08f6, 0x01c8, 0x01c8, 0x01c9},
	{
	 150, 5750, 0x0a, 0x01, 0x01, 0x02, 0x3f, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x05, 0x00, 0x20, 0x20, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6d, 0x00, 0x20, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6d, 0x00, 0x0900, 0x08fc, 0x08f8, 0x01c7, 0x01c8, 0x01c9},
	{
	 151, 5755, 0xfe, 0x00, 0x02, 0x04, 0x7f, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x05, 0x05, 0x05, 0x87, 0x05, 0x00, 0x10, 0x20, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6c, 0x00, 0x20, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6c, 0x00, 0x0902, 0x08fe, 0x08fa, 0x01c7, 0x01c8, 0x01c8},
	{
	 152, 5760, 0x0a, 0x01, 0x01, 0x02, 0x40, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x86, 0x05, 0x00, 0x10, 0x20, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6c, 0x00, 0x20, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6c, 0x00, 0x0904, 0x0900, 0x08fc, 0x01c6, 0x01c7, 0x01c8},
	{
	 153, 5765, 0xf8, 0x00, 0x02, 0x04, 0x81, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x05, 0x05, 0x05, 0x86, 0x05, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6c, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6c, 0x00, 0x0906, 0x0902, 0x08fe, 0x01c6, 0x01c7, 0x01c8},
	{
	 154, 5770, 0x0a, 0x01, 0x01, 0x02, 0x41, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x86, 0x04, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x0908, 0x0904, 0x0900, 0x01c6, 0x01c6, 0x01c7},
	{
	 155, 5775, 0xf8, 0x00, 0x02, 0x04, 0x83, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x05, 0x05, 0x05, 0x86, 0x04, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x090a, 0x0906, 0x0902, 0x01c5, 0x01c6, 0x01c7},
	{
	 156, 5780, 0x0a, 0x01, 0x01, 0x02, 0x42, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x05, 0x05, 0x05, 0x86, 0x04, 0x00, 0x10, 0x10, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x090c, 0x0908, 0x0904, 0x01c5, 0x01c6, 0x01c6},
	{
	 157, 5785, 0xf2, 0x00, 0x02, 0x04, 0x85, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x090e, 0x090a, 0x0906, 0x01c4, 0x01c5, 0x01c6},
	{
	 158, 5790, 0x0a, 0x01, 0x01, 0x02, 0x43, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x10, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x0910, 0x090c, 0x0908, 0x01c4, 0x01c5, 0x01c6},
	{
	 159, 5795, 0xf2, 0x00, 0x02, 0x04, 0x87, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x0912, 0x090e, 0x090a, 0x01c4, 0x01c4, 0x01c5},
	{
	 160, 5800, 0x0a, 0x01, 0x01, 0x02, 0x44, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6b, 0x00, 0x0914, 0x0910, 0x090c, 0x01c3, 0x01c4, 0x01c5},
	{
	 161, 5805, 0xed, 0x00, 0x02, 0x04, 0x89, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6a, 0x00, 0x0916, 0x0912, 0x090e, 0x01c3, 0x01c4, 0x01c4},
	{
	 162, 5810, 0x0a, 0x01, 0x01, 0x02, 0x45, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6a, 0x00, 0x0918, 0x0914, 0x0910, 0x01c2, 0x01c3, 0x01c4},
	{
	 163, 5815, 0xed, 0x00, 0x02, 0x04, 0x8b, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6a, 0x00, 0x091a, 0x0916, 0x0912, 0x01c2, 0x01c3, 0x01c4},
	{
	 164, 5820, 0x0a, 0x01, 0x01, 0x02, 0x46, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x6a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x6a, 0x00, 0x091c, 0x0918, 0x0914, 0x01c2, 0x01c2, 0x01c3},
	{
	 165, 5825, 0xed, 0x00, 0x02, 0x04, 0x8d, 0x05, 0x05, 0x02, 0x15, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x69, 0x00, 0x091e, 0x091a, 0x0916, 0x01c1, 0x01c2, 0x01c3},
	{
	 166, 5830, 0x0a, 0x01, 0x01, 0x02, 0x47, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x05, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x05,
	 0x00, 0x69, 0x00, 0x0920, 0x091c, 0x0918, 0x01c1, 0x01c2, 0x01c2},
	{
	 168, 5840, 0x0a, 0x01, 0x01, 0x02, 0x48, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x86, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x69, 0x00, 0x0924, 0x0920, 0x091c, 0x01c0, 0x01c1, 0x01c2},
	{
	 170, 5850, 0xe0, 0x00, 0x01, 0x02, 0x49, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x69, 0x00, 0x0928, 0x0924, 0x0920, 0x01bf, 0x01c0, 0x01c1},
	{
	 172, 5860, 0xde, 0x00, 0x01, 0x02, 0x4a, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x69, 0x00, 0x092c, 0x0928, 0x0924, 0x01bf, 0x01bf, 0x01c0},
	{
	 174, 5870, 0xdb, 0x00, 0x01, 0x02, 0x4b, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x68, 0x00, 0x0930, 0x092c, 0x0928, 0x01be, 0x01bf, 0x01bf},
	{
	 176, 5880, 0xd8, 0x00, 0x01, 0x02, 0x4c, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x68, 0x00, 0x0934, 0x0930, 0x092c, 0x01bd, 0x01be, 0x01bf},
	{
	 178, 5890, 0xd6, 0x00, 0x01, 0x02, 0x4d, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x68, 0x00, 0x0938, 0x0934, 0x0930, 0x01bc, 0x01bd, 0x01be},
	{
	 180, 5900, 0xd3, 0x00, 0x01, 0x02, 0x4e, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x68, 0x00, 0x093c, 0x0938, 0x0934, 0x01bc, 0x01bc, 0x01bd},
	{
	 182, 5910, 0xd6, 0x00, 0x01, 0x02, 0x4f, 0x05, 0x05, 0x02, 0x0c, 0x01,
	 0x06, 0x06, 0x06, 0x85, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77,
	 0x00, 0x04, 0x00, 0x68, 0x00, 0x00, 0x00, 0x00, 0x00, 0x77, 0x00, 0x04,
	 0x00, 0x68, 0x00, 0x0940, 0x093c, 0x0938, 0x01bb, 0x01bc, 0x01bc},
	{
	 1, 2412, 0x00, 0x01, 0x03, 0x09, 0x6c, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x04, 0x04, 0x04, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x78, 0x00, 0x03, 0x00,
	 0x70, 0x00, 0x0b, 0x00, 0x0a, 0x00, 0x89, 0x00, 0x03, 0x00, 0x70, 0x00,
	 0x0b, 0x00, 0x0a, 0x03c9, 0x03c5, 0x03c1, 0x043a, 0x043f, 0x0443},
	{
	 2, 2417, 0x00, 0x01, 0x03, 0x09, 0x71, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x05, 0x05, 0x05, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x78, 0x00, 0x03, 0x00,
	 0x70, 0x00, 0x0b, 0x00, 0x0a, 0x00, 0x89, 0x00, 0x03, 0x00, 0x70, 0x00,
	 0x0b, 0x00, 0x0a, 0x03cb, 0x03c7, 0x03c3, 0x0438, 0x043d, 0x0441},
	{
	 3, 2422, 0x00, 0x01, 0x03, 0x09, 0x76, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x05, 0x05, 0x05, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x67, 0x00, 0x03, 0x00,
	 0x70, 0x00, 0x0b, 0x00, 0x0a, 0x00, 0x89, 0x00, 0x03, 0x00, 0x70, 0x00,
	 0x0b, 0x00, 0x0a, 0x03cd, 0x03c9, 0x03c5, 0x0436, 0x043a, 0x043f},
	{
	 4, 2427, 0x00, 0x01, 0x03, 0x09, 0x7b, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x05, 0x05, 0x05, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x57, 0x00, 0x03, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x0a, 0x00, 0x78, 0x00, 0x03, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x0a, 0x03cf, 0x03cb, 0x03c7, 0x0434, 0x0438, 0x043d},
	{
	 5, 2432, 0x00, 0x01, 0x03, 0x09, 0x80, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x05, 0x05, 0x05, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x56, 0x00, 0x03, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x0a, 0x00, 0x77, 0x00, 0x03, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x0a, 0x03d1, 0x03cd, 0x03c9, 0x0431, 0x0436, 0x043a},
	{
	 6, 2437, 0x00, 0x01, 0x03, 0x09, 0x85, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x05, 0x05, 0x05, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x46, 0x00, 0x03, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x0a, 0x00, 0x76, 0x00, 0x03, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x0a, 0x03d3, 0x03cf, 0x03cb, 0x042f, 0x0434, 0x0438},
	{
	 7, 2442, 0x00, 0x01, 0x03, 0x09, 0x8a, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x05, 0x05, 0x05, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x45, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x0a, 0x00, 0x66, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x0a, 0x03d5, 0x03d1, 0x03cd, 0x042d, 0x0431, 0x0436},
	{
	 8, 2447, 0x00, 0x01, 0x03, 0x09, 0x8f, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x06, 0x06, 0x06, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x34, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x09, 0x00, 0x55, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x09, 0x03d7, 0x03d3, 0x03cf, 0x042b, 0x042f, 0x0434},
	{
	 9, 2452, 0x00, 0x01, 0x03, 0x09, 0x94, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x06, 0x06, 0x06, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x23, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x09, 0x00, 0x45, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x09, 0x03d9, 0x03d5, 0x03d1, 0x0429, 0x042d, 0x0431},
	{
	 10, 2457, 0x00, 0x01, 0x03, 0x09, 0x99, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x06, 0x06, 0x06, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x12, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x0a, 0x00, 0x09, 0x00, 0x34, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x0a, 0x00, 0x09, 0x03db, 0x03d7, 0x03d3, 0x0427, 0x042b, 0x042f},
	{
	 11, 2462, 0x00, 0x01, 0x03, 0x09, 0x9e, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x06, 0x06, 0x06, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x02, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x09, 0x00, 0x09, 0x00, 0x33, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x09, 0x00, 0x09, 0x03dd, 0x03d9, 0x03d5, 0x0424, 0x0429, 0x042d},
	{
	 12, 2467, 0x00, 0x01, 0x03, 0x09, 0xa3, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x06, 0x06, 0x06, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x09, 0x00, 0x09, 0x00, 0x22, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x09, 0x00, 0x09, 0x03df, 0x03db, 0x03d7, 0x0422, 0x0427, 0x042b},
	{
	 13, 2472, 0x00, 0x01, 0x03, 0x09, 0xa8, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x07, 0x07, 0x07, 0x8f, 0x30, 0x00, 0x00, 0x00, 0x01, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x09, 0x00, 0x09, 0x00, 0x11, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x09, 0x00, 0x09, 0x03e1, 0x03dd, 0x03d9, 0x0420, 0x0424, 0x0429},
	{
	 14, 2484, 0xff, 0x01, 0x03, 0x09, 0xb4, 0x06, 0x06, 0x04, 0x2b, 0x01,
	 0x07, 0x07, 0x07, 0x8f, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00,
	 0x70, 0x00, 0x09, 0x00, 0x09, 0x00, 0x00, 0x00, 0x02, 0x00, 0x70, 0x00,
	 0x09, 0x00, 0x09, 0x03e6, 0x03e2, 0x03de, 0x041b, 0x041f, 0x0424}
};

static const struct radio_regs regs_SYN_2056_rev11[] = {
	{0x02, 0, 0, 0, 0},
	{0x03, 0, 0, 0, 0},
	{0x04, 0, 0, 0, 0},
	{0x05, 0, 0, 0, 0},
	{0x06, 0, 0, 0, 0},
	{0x07, 0, 0, 0, 0},
	{0x08, 0, 0, 0, 0},
	{0x09, 0x1, 0x1, 0, 0},
	{0x0A, 0, 0, 0, 0},
	{0x0B, 0, 0, 0, 0},
	{0x0C, 0, 0, 0, 0},
	{0x0D, 0, 0, 0, 0},
	{0x0E, 0, 0, 0, 0},
	{0x0F, 0, 0, 0, 0},
	{0x10, 0, 0, 0, 0},
	{0x11, 0, 0, 0, 0},
	{0x12, 0, 0, 0, 0},
	{0x13, 0, 0, 0, 0},
	{0x14, 0, 0, 0, 0},
	{0x15, 0, 0, 0, 0},
	{0x16, 0, 0, 0, 0},
	{0x17, 0, 0, 0, 0},
	{0x18, 0, 0, 0, 0},
	{0x19, 0, 0, 0, 0},
	{0x1A, 0, 0, 0, 0},
	{0x1B, 0, 0, 0, 0},
	{0x1C, 0, 0, 0, 0},
	{0x1D, 0, 0, 0, 0},
	{0x1E, 0, 0, 0, 0},
	{0x1F, 0, 0, 0, 0},
	{0x20, 0, 0, 0, 0},
	{0x21, 0, 0, 0, 0},
	{0x22, 0x60, 0x60, 0, 0},
	{0x23, 0x6, 0x6, 0, 0},
	{0x24, 0xc, 0xc, 0, 0},
	{0x25, 0, 0, 0, 0},
	{0x26, 0, 0, 0, 0},
	{0x27, 0, 0, 0, 0},
	{0x28, 0x1, 0x1, 0, 0},
	{0x29, 0, 0, 0, 0},
	{0x2A, 0, 0, 0, 0},
	{0x2B, 0, 0, 0, 0},
	{0x2C, 0, 0, 0, 0},
	{0x2D, 0, 0, 0, 0},
	{0x2E, 0, 0, 0, 0},
	{0x2F, 0x1f, 0x1f, 0, 0},
	{0x30, 0x15, 0x15, 0, 0},
	{0x31, 0xf, 0xf, 0, 0},
	{0x32, 0, 0, 0, 0},
	{0x33, 0, 0, 0, 0},
	{0x34, 0, 0, 0, 0},
	{0x35, 0, 0, 0, 0},
	{0x36, 0, 0, 0, 0},
	{0x37, 0, 0, 0, 0},
	{0x38, 0, 0, 0, 0},
	{0x39, 0, 0, 0, 0},
	{0x3A, 0, 0, 0, 0},
	{0x3B, 0, 0, 0, 0},
	{0x3C, 0x13, 0x13, 0, 0},
	{0x3D, 0xf, 0xf, 0, 0},
	{0x3E, 0x18, 0x18, 0, 0},
	{0x3F, 0, 0, 0, 0},
	{0x40, 0, 0, 0, 0},
	{0x41, 0x20, 0x20, 0, 0},
	{0x42, 0x20, 0x20, 0, 0},
	{0x43, 0, 0, 0, 0},
	{0x44, 0x77, 0x77, 0, 0},
	{0x45, 0x7, 0x7, 0, 0},
	{0x46, 0x1, 0x1, 0, 0},
	{0x47, 0x6, 0x6, 1, 1},
	{0x48, 0xf, 0xf, 0, 0},
	{0x49, 0x3f, 0x3f, 1, 1},
	{0x4A, 0x32, 0x32, 0, 0},
	{0x4B, 0x6, 0x6, 1, 1},
	{0x4C, 0x6, 0x6, 1, 1},
	{0x4D, 0x4, 0x4, 0, 0},
	{0x4E, 0x2b, 0x2b, 1, 1},
	{0x4F, 0x1, 0x1, 0, 0},
	{0x50, 0x1c, 0x1c, 0, 0},
	{0x51, 0x2, 0x2, 0, 0},
	{0x52, 0x2, 0x2, 0, 0},
	{0x53, 0xf7, 0xf7, 1, 1},
	{0x54, 0xb4, 0xb4, 0, 0},
	{0x55, 0xd2, 0xd2, 0, 0},
	{0x56, 0, 0, 0, 0},
	{0x57, 0, 0, 0, 0},
	{0x58, 0x4, 0x4, 0, 0},
	{0x59, 0x96, 0x96, 0, 0},
	{0x5A, 0x3e, 0x3e, 0, 0},
	{0x5B, 0x3e, 0x3e, 0, 0},
	{0x5C, 0x13, 0x13, 0, 0},
	{0x5D, 0x2, 0x2, 0, 0},
	{0x5E, 0, 0, 0, 0},
	{0x5F, 0x7, 0x7, 0, 0},
	{0x60, 0x7, 0x7, 1, 1},
	{0x61, 0x8, 0x8, 0, 0},
	{0x62, 0x3, 0x3, 0, 0},
	{0x63, 0, 0, 0, 0},
	{0x64, 0, 0, 0, 0},
	{0x65, 0, 0, 0, 0},
	{0x66, 0, 0, 0, 0},
	{0x67, 0, 0, 0, 0},
	{0x68, 0x40, 0x40, 0, 0},
	{0x69, 0, 0, 0, 0},
	{0x6A, 0, 0, 0, 0},
	{0x6B, 0, 0, 0, 0},
	{0x6C, 0, 0, 0, 0},
	{0x6D, 0x1, 0x1, 0, 0},
	{0x6E, 0, 0, 0, 0},
	{0x6F, 0, 0, 0, 0},
	{0x70, 0x60, 0x60, 0, 0},
	{0x71, 0x66, 0x66, 0, 0},
	{0x72, 0xc, 0xc, 0, 0},
	{0x73, 0x66, 0x66, 0, 0},
	{0x74, 0x8f, 0x8f, 1, 1},
	{0x75, 0, 0, 0, 0},
	{0x76, 0xcc, 0xcc, 0, 0},
	{0x77, 0x1, 0x1, 0, 0},
	{0x78, 0x66, 0x66, 0, 0},
	{0x79, 0x66, 0x66, 0, 0},
	{0x7A, 0, 0, 0, 0},
	{0x7B, 0, 0, 0, 0},
	{0x7C, 0, 0, 0, 0},
	{0x7D, 0, 0, 0, 0},
	{0x7E, 0, 0, 0, 0},
	{0x7F, 0, 0, 0, 0},
	{0x80, 0, 0, 0, 0},
	{0x81, 0, 0, 0, 0},
	{0x82, 0, 0, 0, 0},
	{0x83, 0, 0, 0, 0},
	{0x84, 0, 0, 0, 0},
	{0x85, 0xff, 0xff, 0, 0},
	{0x86, 0, 0, 0, 0},
	{0x87, 0, 0, 0, 0},
	{0x88, 0, 0, 0, 0},
	{0x89, 0, 0, 0, 0},
	{0x8A, 0, 0, 0, 0},
	{0x8B, 0, 0, 0, 0},
	{0x8C, 0, 0, 0, 0},
	{0x8D, 0, 0, 0, 0},
	{0x8E, 0, 0, 0, 0},
	{0x8F, 0, 0, 0, 0},
	{0x90, 0, 0, 0, 0},
	{0x91, 0, 0, 0, 0},
	{0x92, 0, 0, 0, 0},
	{0x93, 0, 0, 0, 0},
	{0x94, 0, 0, 0, 0},
	{0x95, 0, 0, 0, 0},
	{0x96, 0, 0, 0, 0},
	{0x97, 0, 0, 0, 0},
	{0x98, 0, 0, 0, 0},
	{0x99, 0, 0, 0, 0},
	{0x9A, 0, 0, 0, 0},
	{0x9B, 0, 0, 0, 0},
	{0x9C, 0, 0, 0, 0},
	{0x9D, 0, 0, 0, 0},
	{0x9E, 0, 0, 0, 0},
	{0x9F, 0x6, 0x6, 0, 0},
	{0xA0, 0x66, 0x66, 0, 0},
	{0xA1, 0x66, 0x66, 0, 0},
	{0xA2, 0x66, 0x66, 0, 0},
	{0xA3, 0x66, 0x66, 0, 0},
	{0xA4, 0x66, 0x66, 0, 0},
	{0xA5, 0x66, 0x66, 0, 0},
	{0xA6, 0x66, 0x66, 0, 0},
	{0xA7, 0x66, 0x66, 0, 0},
	{0xA8, 0x66, 0x66, 0, 0},
	{0xA9, 0x66, 0x66, 0, 0},
	{0xAA, 0x66, 0x66, 0, 0},
	{0xAB, 0x66, 0x66, 0, 0},
	{0xAC, 0x66, 0x66, 0, 0},
	{0xAD, 0x66, 0x66, 0, 0},
	{0xAE, 0x66, 0x66, 0, 0},
	{0xAF, 0x66, 0x66, 0, 0},
	{0xB0, 0x66, 0x66, 0, 0},
	{0xB1, 0x66, 0x66, 0, 0},
	{0xB2, 0x66, 0x66, 0, 0},
	{0xB3, 0xa, 0xa, 0, 0},
	{0xB4, 0, 0, 0, 0},
	{0xB5, 0, 0, 0, 0},
	{0xB6, 0, 0, 0, 0},
	{0xFFFF, 0, 0, 0, 0},
};

static const struct radio_regs regs_TX_2056_rev11[] = {
	{0x02, 0, 0, 0, 0},
	{0x03, 0, 0, 0, 0},
	{0x04, 0, 0, 0, 0},
	{0x05, 0, 0, 0, 0},
	{0x06, 0, 0, 0, 0},
	{0x07, 0, 0, 0, 0},
	{0x08, 0, 0, 0, 0},
	{0x09, 0, 0, 0, 0},
	{0x0A, 0, 0, 0, 0},
	{0x0B, 0, 0, 0, 0},
	{0x0C, 0, 0, 0, 0},
	{0x0D, 0, 0, 0, 0},
	{0x0E, 0, 0, 0, 0},
	{0x0F, 0, 0, 0, 0},
	{0x10, 0, 0, 0, 0},
	{0x11, 0, 0, 0, 0},
	{0x12, 0, 0, 0, 0},
	{0x13, 0, 0, 0, 0},
	{0x14, 0, 0, 0, 0},
	{0x15, 0, 0, 0, 0},
	{0x16, 0, 0, 0, 0},
	{0x17, 0, 0, 0, 0},
	{0x18, 0, 0, 0, 0},
	{0x19, 0, 0, 0, 0},
	{0x1A, 0, 0, 0, 0},
	{0x1B, 0, 0, 0, 0},
	{0x1C, 0, 0, 0, 0},
	{0x1D, 0, 0, 0, 0},
	{0x1E, 0, 0, 0, 0},
	{0x1F, 0, 0, 0, 0},
	{0x20, 0, 0, 0, 0},
	{0x21, 0x88, 0x88, 0, 0},
	{0x22, 0x88, 0x88, 0, 0},
	{0x23, 0x88, 0x88, 0, 0},
	{0x24, 0x88, 0x88, 0, 0},
	{0x25, 0xc, 0xc, 0, 0},
	{0x26, 0, 0, 0, 0},
	{0x27, 0x3, 0x3, 0, 0},
	{0x28, 0, 0, 0, 0},
	{0x29, 0x3, 0x3, 0, 0},
	{0x2A, 0x37, 0x37, 0, 0},
	{0x2B, 0x3, 0x3, 0, 0},
	{0x2C, 0, 0, 0, 0},
	{0x2D, 0, 0, 0, 0},
	{0x2E, 0x1, 0x1, 0, 0},
	{0x2F, 0x1, 0x1, 0, 0},
	{0x30, 0, 0, 0, 0},
	{0x31, 0, 0, 0, 0},
	{0x32, 0, 0, 0, 0},
	{0x33, 0x11, 0x11, 0, 0},
	{0x34, 0xee, 0xee, 1, 1},
	{0x35, 0, 0, 0, 0},
	{0x36, 0, 0, 0, 0},
	{0x37, 0x3, 0x3, 0, 0},
	{0x38, 0x50, 0x50, 1, 1},
	{0x39, 0, 0, 0, 0},
	{0x3A, 0x50, 0x50, 1, 1},
	{0x3B, 0, 0, 0, 0},
	{0x3C, 0x6e, 0x6e, 0, 0},
	{0x3D, 0xf0, 0xf0, 1, 1},
	{0x3E, 0, 0, 0, 0},
	{0x3F, 0, 0, 0, 0},
	{0x40, 0, 0, 0, 0},
	{0x41, 0x3, 0x3, 0, 0},
	{0x42, 0x3, 0x3, 0, 0},
	{0x43, 0, 0, 0, 0},
	{0x44, 0x1e, 0x1e, 0, 0},
	{0x45, 0, 0, 0, 0},
	{0x46, 0x6e, 0x6e, 0, 0},
	{0x47, 0xf0, 0xf0, 1, 1},
	{0x48, 0, 0, 0, 0},
	{0x49, 0x2, 0x2, 0, 0},
	{0x4A, 0xff, 0xff, 1, 1},
	{0x4B, 0xc, 0xc, 0, 0},
	{0x4C, 0, 0, 0, 0},
	{0x4D, 0x38, 0x38, 0, 0},
	{0x4E, 0x70, 0x70, 1, 1},
	{0x4F, 0x2, 0x2, 0, 0},
	{0x50, 0x88, 0x88, 0, 0},
	{0x51, 0xc, 0xc, 0, 0},
	{0x52, 0, 0, 0, 0},
	{0x53, 0x8, 0x8, 0, 0},
	{0x54, 0x70, 0x70, 1, 1},
	{0x55, 0x2, 0x2, 0, 0},
	{0x56, 0xff, 0xff, 1, 1},
	{0x57, 0, 0, 0, 0},
	{0x58, 0x83, 0x83, 0, 0},
	{0x59, 0x77, 0x77, 1, 1},
	{0x5A, 0, 0, 0, 0},
	{0x5B, 0x2, 0x2, 0, 0},
	{0x5C, 0x88, 0x88, 0, 0},
	{0x5D, 0, 0, 0, 0},
	{0x5E, 0x8, 0x8, 0, 0},
	{0x5F, 0x77, 0x77, 1, 1},
	{0x60, 0x1, 0x1, 0, 0},
	{0x61, 0, 0, 0, 0},
	{0x62, 0x7, 0x7, 0, 0},
	{0x63, 0, 0, 0, 0},
	{0x64, 0x7, 0x7, 0, 0},
	{0x65, 0, 0, 0, 0},
	{0x66, 0, 0, 0, 0},
	{0x67, 0, 0, 1, 1},
	{0x68, 0, 0, 0, 0},
	{0x69, 0xa, 0xa, 0, 0},
	{0x6A, 0, 0, 0, 0},
	{0x6B, 0, 0, 0, 0},
	{0x6C, 0, 0, 0, 0},
	{0x6D, 0, 0, 0, 0},
	{0x6E, 0, 0, 0, 0},
	{0x6F, 0, 0, 0, 0},
	{0x70, 0, 0, 0, 0},
	{0x71, 0x2, 0x2, 0, 0},
	{0x72, 0, 0, 0, 0},
	{0x73, 0, 0, 0, 0},
	{0x74, 0xe, 0xe, 0, 0},
	{0x75, 0xe, 0xe, 0, 0},
	{0x76, 0xe, 0xe, 0, 0},
	{0x77, 0x13, 0x13, 0, 0},
	{0x78, 0x13, 0x13, 0, 0},
	{0x79, 0x1b, 0x1b, 0, 0},
	{0x7A, 0x1b, 0x1b, 0, 0},
	{0x7B, 0x55, 0x55, 0, 0},
	{0x7C, 0x5b, 0x5b, 0, 0},
	{0x7D, 0x30, 0x30, 1, 1},
	{0x7E, 0, 0, 0, 0},
	{0x7F, 0, 0, 0, 0},
	{0x80, 0, 0, 0, 0},
	{0x81, 0, 0, 0, 0},
	{0x82, 0, 0, 0, 0},
	{0x83, 0, 0, 0, 0},
	{0x84, 0, 0, 0, 0},
	{0x85, 0, 0, 0, 0},
	{0x86, 0, 0, 0, 0},
	{0x87, 0, 0, 0, 0},
	{0x88, 0, 0, 0, 0},
	{0x89, 0, 0, 0, 0},
	{0x8A, 0, 0, 0, 0},
	{0x8B, 0, 0, 0, 0},
	{0x8C, 0, 0, 0, 0},
	{0x8D, 0, 0, 0, 0},
	{0x8E, 0, 0, 0, 0},
	{0x8F, 0, 0, 0, 0},
	{0x90, 0, 0, 0, 0},
	{0x91, 0, 0, 0, 0},
	{0x92, 0, 0, 0, 0},
	{0x93, 0x70, 0x70, 0, 0},
	{0x94, 0x70, 0x70, 0, 0},
	{0x95, 0x70, 0x70, 0, 0},
	{0x96, 0x70, 0x70, 0, 0},
	{0x97, 0x70, 0x70, 0, 0},
	{0x98, 0x70, 0x70, 0, 0},
	{0x99, 0x70, 0x70, 0, 0},
	{0x9A, 0x70, 0x70, 0, 0},
	{0xFFFF, 0, 0, 0, 0},
};

static const struct radio_regs regs_RX_2056_rev11[] = {
	{0x02, 0, 0, 0, 0},
	{0x03, 0, 0, 0, 0},
	{0x04, 0, 0, 0, 0},
	{0x05, 0, 0, 0, 0},
	{0x06, 0, 0, 0, 0},
	{0x07, 0, 0, 0, 0},
	{0x08, 0, 0, 0, 0},
	{0x09, 0, 0, 0, 0},
	{0x0A, 0, 0, 0, 0},
	{0x0B, 0, 0, 0, 0},
	{0x0C, 0, 0, 0, 0},
	{0x0D, 0, 0, 0, 0},
	{0x0E, 0, 0, 0, 0},
	{0x0F, 0, 0, 0, 0},
	{0x10, 0, 0, 0, 0},
	{0x11, 0, 0, 0, 0},
	{0x12, 0, 0, 0, 0},
	{0x13, 0, 0, 0, 0},
	{0x14, 0, 0, 0, 0},
	{0x15, 0, 0, 0, 0},
	{0x16, 0, 0, 0, 0},
	{0x17, 0, 0, 0, 0},
	{0x18, 0, 0, 0, 0},
	{0x19, 0, 0, 0, 0},
	{0x1A, 0, 0, 0, 0},
	{0x1B, 0, 0, 0, 0},
	{0x1C, 0, 0, 0, 0},
	{0x1D, 0, 0, 0, 0},
	{0x1E, 0, 0, 0, 0},
	{0x1F, 0, 0, 0, 0},
	{0x20, 0x3, 0x3, 0, 0},
	{0x21, 0, 0, 0, 0},
	{0x22, 0, 0, 0, 0},
	{0x23, 0x90, 0x90, 0, 0},
	{0x24, 0x55, 0x55, 0, 0},
	{0x25, 0x15, 0x15, 0, 0},
	{0x26, 0x5, 0x5, 0, 0},
	{0x27, 0x15, 0x15, 0, 0},
	{0x28, 0x5, 0x5, 0, 0},
	{0x29, 0x20, 0x20, 0, 0},
	{0x2A, 0x11, 0x11, 0, 0},
	{0x2B, 0x90, 0x90, 0, 0},
	{0x2C, 0, 0, 0, 0},
	{0x2D, 0x88, 0x88, 0, 0},
	{0x2E, 0x32, 0x32, 0, 0},
	{0x2F, 0x77, 0x77, 0, 0},
	{0x30, 0x17, 0x17, 1, 1},
	{0x31, 0xff, 0xff, 1, 1},
	{0x32, 0x20, 0x20, 0, 0},
	{0x33, 0, 0, 0, 0},
	{0x34, 0x88, 0x88, 0, 0},
	{0x35, 0x32, 0x32, 0, 0},
	{0x36, 0x77, 0x77, 0, 0},
	{0x37, 0x17, 0x17, 1, 1},
	{0x38, 0xf0, 0xf0, 1, 1},
	{0x39, 0x20, 0x20, 0, 0},
	{0x3A, 0x8, 0x8, 0, 0},
	{0x3B, 0x55, 0x55, 1, 1},
	{0x3C, 0, 0, 0, 0},
	{0x3D, 0x88, 0x88, 1, 1},
	{0x3E, 0, 0, 0, 0},
	{0x3F, 0x44, 0x44, 0, 0},
	{0x40, 0x7, 0x7, 1, 1},
	{0x41, 0x6, 0x6, 0, 0},
	{0x42, 0x4, 0x4, 0, 0},
	{0x43, 0, 0, 0, 0},
	{0x44, 0x8, 0x8, 0, 0},
	{0x45, 0x55, 0x55, 1, 1},
	{0x46, 0, 0, 0, 0},
	{0x47, 0x11, 0x11, 0, 0},
	{0x48, 0, 0, 0, 0},
	{0x49, 0x44, 0x44, 0, 0},
	{0x4A, 0x7, 0x7, 0, 0},
	{0x4B, 0x6, 0x6, 0, 0},
	{0x4C, 0x4, 0x4, 0, 0},
	{0x4D, 0, 0, 0, 0},
	{0x4E, 0, 0, 0, 0},
	{0x4F, 0x26, 0x26, 1, 1},
	{0x50, 0x26, 0x26, 1, 1},
	{0x51, 0xf, 0xf, 1, 1},
	{0x52, 0xf, 0xf, 1, 1},
	{0x53, 0x44, 0x44, 0, 0},
	{0x54, 0, 0, 0, 0},
	{0x55, 0, 0, 0, 0},
	{0x56, 0x8, 0x8, 0, 0},
	{0x57, 0x8, 0x8, 0, 0},
	{0x58, 0x7, 0x7, 0, 0},
	{0x59, 0x22, 0x22, 0, 0},
	{0x5A, 0x22, 0x22, 0, 0},
	{0x5B, 0x2, 0x2, 0, 0},
	{0x5C, 0x4, 0x4, 1, 1},
	{0x5D, 0x7, 0x7, 0, 0},
	{0x5E, 0x55, 0x55, 0, 0},
	{0x5F, 0x23, 0x23, 0, 0},
	{0x60, 0x41, 0x41, 0, 0},
	{0x61, 0x1, 0x1, 0, 0},
	{0x62, 0xa, 0xa, 0, 0},
	{0x63, 0, 0, 0, 0},
	{0x64, 0, 0, 0, 0},
	{0x65, 0, 0, 0, 0},
	{0x66, 0, 0, 0, 0},
	{0x67, 0, 0, 0, 0},
	{0x68, 0, 0, 0, 0},
	{0x69, 0, 0, 0, 0},
	{0x6A, 0, 0, 0, 0},
	{0x6B, 0xc, 0xc, 0, 0},
	{0x6C, 0, 0, 0, 0},
	{0x6D, 0, 0, 0, 0},
	{0x6E, 0, 0, 0, 0},
	{0x6F, 0, 0, 0, 0},
	{0x70, 0, 0, 0, 0},
	{0x71, 0, 0, 0, 0},
	{0x72, 0x22, 0x22, 0, 0},
	{0x73, 0x22, 0x22, 0, 0},
	{0x74, 0, 0, 1, 1},
	{0x75, 0xa, 0xa, 0, 0},
	{0x76, 0x1, 0x1, 0, 0},
	{0x77, 0x22, 0x22, 0, 0},
	{0x78, 0x30, 0x30, 0, 0},
	{0x79, 0, 0, 0, 0},
	{0x7A, 0, 0, 0, 0},
	{0x7B, 0, 0, 0, 0},
	{0x7C, 0, 0, 0, 0},
	{0x7D, 0x5, 0x5, 1, 1},
	{0x7E, 0, 0, 0, 0},
	{0x7F, 0, 0, 0, 0},
	{0x80, 0, 0, 0, 0},
	{0x81, 0, 0, 0, 0},
	{0x82, 0, 0, 0, 0},
	{0x83, 0, 0, 0, 0},
	{0x84, 0, 0, 0, 0},
	{0x85, 0, 0, 0, 0},
	{0x86, 0, 0, 0, 0},
	{0x87, 0, 0, 0, 0},
	{0x88, 0, 0, 0, 0},
	{0x89, 0, 0, 0, 0},
	{0x8A, 0, 0, 0, 0},
	{0x8B, 0, 0, 0, 0},
	{0x8C, 0, 0, 0, 0},
	{0x8D, 0, 0, 0, 0},
	{0x8E, 0, 0, 0, 0},
	{0x8F, 0, 0, 0, 0},
	{0x90, 0, 0, 0, 0},
	{0x91, 0, 0, 0, 0},
	{0x92, 0, 0, 0, 0},
	{0x93, 0, 0, 0, 0},
	{0x94, 0, 0, 0, 0},
	{0xFFFF, 0, 0, 0, 0},
};

static u32 nphy_tpc_txgain_ipa_rev5[] = {
	0x1ff7002d, 0x1ff7002b, 0x1ff7002a, 0x1ff70029,
	0x1ff70028, 0x1ff70027, 0x1ff70026, 0x1ff70025,
	0x1ef7002d, 0x1ef7002b, 0x1ef7002a, 0x1ef70029,
	0x1ef70028, 0x1ef70027, 0x1ef70026, 0x1ef70025,
	0x1df7002d, 0x1df7002b, 0x1df7002a, 0x1df70029,
	0x1df70028, 0x1df70027, 0x1df70026, 0x1df70025,
	0x1cf7002d, 0x1cf7002b, 0x1cf7002a, 0x1cf70029,
	0x1cf70028, 0x1cf70027, 0x1cf70026, 0x1cf70025,
	0x1bf7002d, 0x1bf7002b, 0x1bf7002a, 0x1bf70029,
	0x1bf70028, 0x1bf70027, 0x1bf70026, 0x1bf70025,
	0x1af7002d, 0x1af7002b, 0x1af7002a, 0x1af70029,
	0x1af70028, 0x1af70027, 0x1af70026, 0x1af70025,
	0x19f7002d, 0x19f7002b, 0x19f7002a, 0x19f70029,
	0x19f70028, 0x19f70027, 0x19f70026, 0x19f70025,
	0x18f7002d, 0x18f7002b, 0x18f7002a, 0x18f70029,
	0x18f70028, 0x18f70027, 0x18f70026, 0x18f70025,
	0x17f7002d, 0x17f7002b, 0x17f7002a, 0x17f70029,
	0x17f70028, 0x17f70027, 0x17f70026, 0x17f70025,
	0x16f7002d, 0x16f7002b, 0x16f7002a, 0x16f70029,
	0x16f70028, 0x16f70027, 0x16f70026, 0x16f70025,
	0x15f7002d, 0x15f7002b, 0x15f7002a, 0x15f70029,
	0x15f70028, 0x15f70027, 0x15f70026, 0x15f70025,
	0x14f7002d, 0x14f7002b, 0x14f7002a, 0x14f70029,
	0x14f70028, 0x14f70027, 0x14f70026, 0x14f70025,
	0x13f7002d, 0x13f7002b, 0x13f7002a, 0x13f70029,
	0x13f70028, 0x13f70027, 0x13f70026, 0x13f70025,
	0x12f7002d, 0x12f7002b, 0x12f7002a, 0x12f70029,
	0x12f70028, 0x12f70027, 0x12f70026, 0x12f70025,
	0x11f7002d, 0x11f7002b, 0x11f7002a, 0x11f70029,
	0x11f70028, 0x11f70027, 0x11f70026, 0x11f70025,
	0x10f7002d, 0x10f7002b, 0x10f7002a, 0x10f70029,
	0x10f70028, 0x10f70027, 0x10f70026, 0x10f70025
};

static u32 nphy_tpc_txgain_ipa_rev6[] = {
	0x0ff7002d, 0x0ff7002b, 0x0ff7002a, 0x0ff70029,
	0x0ff70028, 0x0ff70027, 0x0ff70026, 0x0ff70025,
	0x0ef7002d, 0x0ef7002b, 0x0ef7002a, 0x0ef70029,
	0x0ef70028, 0x0ef70027, 0x0ef70026, 0x0ef70025,
	0x0df7002d, 0x0df7002b, 0x0df7002a, 0x0df70029,
	0x0df70028, 0x0df70027, 0x0df70026, 0x0df70025,
	0x0cf7002d, 0x0cf7002b, 0x0cf7002a, 0x0cf70029,
	0x0cf70028, 0x0cf70027, 0x0cf70026, 0x0cf70025,
	0x0bf7002d, 0x0bf7002b, 0x0bf7002a, 0x0bf70029,
	0x0bf70028, 0x0bf70027, 0x0bf70026, 0x0bf70025,
	0x0af7002d, 0x0af7002b, 0x0af7002a, 0x0af70029,
	0x0af70028, 0x0af70027, 0x0af70026, 0x0af70025,
	0x09f7002d, 0x09f7002b, 0x09f7002a, 0x09f70029,
	0x09f70028, 0x09f70027, 0x09f70026, 0x09f70025,
	0x08f7002d, 0x08f7002b, 0x08f7002a, 0x08f70029,
	0x08f70028, 0x08f70027, 0x08f70026, 0x08f70025,
	0x07f7002d, 0x07f7002b, 0x07f7002a, 0x07f70029,
	0x07f70028, 0x07f70027, 0x07f70026, 0x07f70025,
	0x06f7002d, 0x06f7002b, 0x06f7002a, 0x06f70029,
	0x06f70028, 0x06f70027, 0x06f70026, 0x06f70025,
	0x05f7002d, 0x05f7002b, 0x05f7002a, 0x05f70029,
	0x05f70028, 0x05f70027, 0x05f70026, 0x05f70025,
	0x04f7002d, 0x04f7002b, 0x04f7002a, 0x04f70029,
	0x04f70028, 0x04f70027, 0x04f70026, 0x04f70025,
	0x03f7002d, 0x03f7002b, 0x03f7002a, 0x03f70029,
	0x03f70028, 0x03f70027, 0x03f70026, 0x03f70025,
	0x02f7002d, 0x02f7002b, 0x02f7002a, 0x02f70029,
	0x02f70028, 0x02f70027, 0x02f70026, 0x02f70025,
	0x01f7002d, 0x01f7002b, 0x01f7002a, 0x01f70029,
	0x01f70028, 0x01f70027, 0x01f70026, 0x01f70025,
	0x00f7002d, 0x00f7002b, 0x00f7002a, 0x00f70029,
	0x00f70028, 0x00f70027, 0x00f70026, 0x00f70025
};

static u32 nphy_tpc_txgain_ipa_5g[] = {
	0x7ff70035, 0x7ff70033, 0x7ff70032, 0x7ff70031,
	0x7ff7002f, 0x7ff7002e, 0x7ff7002d, 0x7ff7002b,
	0x7ff7002a, 0x7ff70029, 0x7ff70028, 0x7ff70027,
	0x7ff70026, 0x7ff70024, 0x7ff70023, 0x7ff70022,
	0x7ef70028, 0x7ef70027, 0x7ef70026, 0x7ef70025,
	0x7ef70024, 0x7ef70023, 0x7df70028, 0x7df70027,
	0x7df70026, 0x7df70025, 0x7df70024, 0x7df70023,
	0x7df70022, 0x7cf70029, 0x7cf70028, 0x7cf70027,
	0x7cf70026, 0x7cf70025, 0x7cf70023, 0x7cf70022,
	0x7bf70029, 0x7bf70028, 0x7bf70026, 0x7bf70025,
	0x7bf70024, 0x7bf70023, 0x7bf70022, 0x7bf70021,
	0x7af70029, 0x7af70028, 0x7af70027, 0x7af70026,
	0x7af70025, 0x7af70024, 0x7af70023, 0x7af70022,
	0x79f70029, 0x79f70028, 0x79f70027, 0x79f70026,
	0x79f70025, 0x79f70024, 0x79f70023, 0x79f70022,
	0x78f70029, 0x78f70028, 0x78f70027, 0x78f70026,
	0x78f70025, 0x78f70024, 0x78f70023, 0x78f70022,
	0x77f70029, 0x77f70028, 0x77f70027, 0x77f70026,
	0x77f70025, 0x77f70024, 0x77f70023, 0x77f70022,
	0x76f70029, 0x76f70028, 0x76f70027, 0x76f70026,
	0x76f70024, 0x76f70023, 0x76f70022, 0x76f70021,
	0x75f70029, 0x75f70028, 0x75f70027, 0x75f70026,
	0x75f70025, 0x75f70024, 0x75f70023, 0x74f70029,
	0x74f70028, 0x74f70026, 0x74f70025, 0x74f70024,
	0x74f70023, 0x74f70022, 0x73f70029, 0x73f70027,
	0x73f70026, 0x73f70025, 0x73f70024, 0x73f70023,
	0x73f70022, 0x72f70028, 0x72f70027, 0x72f70026,
	0x72f70025, 0x72f70024, 0x72f70023, 0x72f70022,
	0x71f70028, 0x71f70027, 0x71f70026, 0x71f70025,
	0x71f70024, 0x71f70023, 0x70f70028, 0x70f70027,
	0x70f70026, 0x70f70024, 0x70f70023, 0x70f70022,
	0x70f70021, 0x70f70020, 0x70f70020, 0x70f7001f
};

static s8 nphy_papd_pga_gain_delta_ipa_2g[] = {
	-114, -108, -98, -91, -84, -78, -70, -62,
	-54, -46, -39, -31, -23, -15, -8, 0
};

static s8 nphy_papd_pga_gain_delta_ipa_5g[] = {
	-100, -95, -89, -83, -77, -70, -63, -56,
	-48, -41, -33, -25, -19, -12, -6, 0
};

static u32 nphy_papd_scaltbl[] = {
	0x0ae2002f, 0x0a3b0032, 0x09a70035, 0x09220038,
	0x0887003c, 0x081f003f, 0x07a20043, 0x07340047,
	0x06d2004b, 0x067a004f, 0x06170054, 0x05bf0059,
	0x0571005e, 0x051e0064, 0x04d3006a, 0x04910070,
	0x044c0077, 0x040f007e, 0x03d90085, 0x03a1008d,
	0x036f0095, 0x033d009e, 0x030b00a8, 0x02e000b2,
	0x02b900bc, 0x029200c7, 0x026d00d3, 0x024900e0,
	0x022900ed, 0x020a00fb, 0x01ec010a, 0x01d0011a,
	0x01b7012a, 0x019e013c, 0x0187014f, 0x01720162,
	0x015d0177, 0x0149018e, 0x013701a5, 0x012601be,
	0x011501d9, 0x010501f5, 0x00f70212, 0x00e90232,
	0x00dc0253, 0x00d00276, 0x00c4029c, 0x00b902c3,
	0x00af02ed, 0x00a5031a, 0x009c0349, 0x0093037a,
	0x008b03af, 0x008303e7, 0x007c0422, 0x00750461,
	0x006e04a3, 0x006804ea, 0x00620534, 0x005d0583,
	0x005805d7, 0x0053062f, 0x004e068d, 0x004a06f1
};

static u32 nphy_tpc_txgain_rev3[] = {
	0x1f410044, 0x1f410042, 0x1f410040, 0x1f41003e,
	0x1f41003c, 0x1f41003b, 0x1f410039, 0x1f410037,
	0x1e410044, 0x1e410042, 0x1e410040, 0x1e41003e,
	0x1e41003c, 0x1e41003b, 0x1e410039, 0x1e410037,
	0x1d410044, 0x1d410042, 0x1d410040, 0x1d41003e,
	0x1d41003c, 0x1d41003b, 0x1d410039, 0x1d410037,
	0x1c410044, 0x1c410042, 0x1c410040, 0x1c41003e,
	0x1c41003c, 0x1c41003b, 0x1c410039, 0x1c410037,
	0x1b410044, 0x1b410042, 0x1b410040, 0x1b41003e,
	0x1b41003c, 0x1b41003b, 0x1b410039, 0x1b410037,
	0x1a410044, 0x1a410042, 0x1a410040, 0x1a41003e,
	0x1a41003c, 0x1a41003b, 0x1a410039, 0x1a410037,
	0x19410044, 0x19410042, 0x19410040, 0x1941003e,
	0x1941003c, 0x1941003b, 0x19410039, 0x19410037,
	0x18410044, 0x18410042, 0x18410040, 0x1841003e,
	0x1841003c, 0x1841003b, 0x18410039, 0x18410037,
	0x17410044, 0x17410042, 0x17410040, 0x1741003e,
	0x1741003c, 0x1741003b, 0x17410039, 0x17410037,
	0x16410044, 0x16410042, 0x16410040, 0x1641003e,
	0x1641003c, 0x1641003b, 0x16410039, 0x16410037,
	0x15410044, 0x15410042, 0x15410040, 0x1541003e,
	0x1541003c, 0x1541003b, 0x15410039, 0x15410037,
	0x14410044, 0x14410042, 0x14410040, 0x1441003e,
	0x1441003c, 0x1441003b, 0x14410039, 0x14410037,
	0x13410044, 0x13410042, 0x13410040, 0x1341003e,
	0x1341003c, 0x1341003b, 0x13410039, 0x13410037,
	0x12410044, 0x12410042, 0x12410040, 0x1241003e,
	0x1241003c, 0x1241003b, 0x12410039, 0x12410037,
	0x11410044, 0x11410042, 0x11410040, 0x1141003e,
	0x1141003c, 0x1141003b, 0x11410039, 0x11410037,
	0x10410044, 0x10410042, 0x10410040, 0x1041003e,
	0x1041003c, 0x1041003b, 0x10410039, 0x10410037
};

static u32 nphy_tpc_txgain_HiPwrEPA[] = {
	0x0f410044, 0x0f410042, 0x0f410040, 0x0f41003e,
	0x0f41003c, 0x0f41003b, 0x0f410039, 0x0f410037,
	0x0e410044, 0x0e410042, 0x0e410040, 0x0e41003e,
	0x0e41003c, 0x0e41003b, 0x0e410039, 0x0e410037,
	0x0d410044, 0x0d410042, 0x0d410040, 0x0d41003e,
	0x0d41003c, 0x0d41003b, 0x0d410039, 0x0d410037,
	0x0c410044, 0x0c410042, 0x0c410040, 0x0c41003e,
	0x0c41003c, 0x0c41003b, 0x0c410039, 0x0c410037,
	0x0b410044, 0x0b410042, 0x0b410040, 0x0b41003e,
	0x0b41003c, 0x0b41003b, 0x0b410039, 0x0b410037,
	0x0a410044, 0x0a410042, 0x0a410040, 0x0a41003e,
	0x0a41003c, 0x0a41003b, 0x0a410039, 0x0a410037,
	0x09410044, 0x09410042, 0x09410040, 0x0941003e,
	0x0941003c, 0x0941003b, 0x09410039, 0x09410037,
	0x08410044, 0x08410042, 0x08410040, 0x0841003e,
	0x0841003c, 0x0841003b, 0x08410039, 0x08410037,
	0x07410044, 0x07410042, 0x07410040, 0x0741003e,
	0x0741003c, 0x0741003b, 0x07410039, 0x07410037,
	0x06410044, 0x06410042, 0x06410040, 0x0641003e,
	0x0641003c, 0x0641003b, 0x06410039, 0x06410037,
	0x05410044, 0x05410042, 0x05410040, 0x0541003e,
	0x0541003c, 0x0541003b, 0x05410039, 0x05410037,
	0x04410044, 0x04410042, 0x04410040, 0x0441003e,
	0x0441003c, 0x0441003b, 0x04410039, 0x04410037,
	0x03410044, 0x03410042, 0x03410040, 0x0341003e,
	0x0341003c, 0x0341003b, 0x03410039, 0x03410037,
	0x02410044, 0x02410042, 0x02410040, 0x0241003e,
	0x0241003c, 0x0241003b, 0x02410039, 0x02410037,
	0x01410044, 0x01410042, 0x01410040, 0x0141003e,
	0x0141003c, 0x0141003b, 0x01410039, 0x01410037,
	0x00410044, 0x00410042, 0x00410040, 0x0041003e,
	0x0041003c, 0x0041003b, 0x00410039, 0x00410037
};

static u32 nphy_tpc_5GHz_txgain_rev5[] = {
	0x0f62004a, 0x0f620048, 0x0f620046, 0x0f620044,
	0x0f620042, 0x0f620040, 0x0f62003e, 0x0f62003c,
	0x0e620044, 0x0e620042, 0x0e620040, 0x0e62003e,
	0x0e62003c, 0x0e62003d, 0x0e62003b, 0x0e62003a,
	0x0d620043, 0x0d620041, 0x0d620040, 0x0d62003e,
	0x0d62003d, 0x0d62003c, 0x0d62003b, 0x0d62003a,
	0x0c620041, 0x0c620040, 0x0c62003f, 0x0c62003e,
	0x0c62003c, 0x0c62003b, 0x0c620039, 0x0c620037,
	0x0b620046, 0x0b620044, 0x0b620042, 0x0b620040,
	0x0b62003e, 0x0b62003c, 0x0b62003b, 0x0b62003a,
	0x0a620041, 0x0a620040, 0x0a62003e, 0x0a62003c,
	0x0a62003b, 0x0a62003a, 0x0a620039, 0x0a620038,
	0x0962003e, 0x0962003d, 0x0962003c, 0x0962003b,
	0x09620039, 0x09620037, 0x09620035, 0x09620033,
	0x08620044, 0x08620042, 0x08620040, 0x0862003e,
	0x0862003c, 0x0862003b, 0x0862003a, 0x08620039,
	0x07620043, 0x07620042, 0x07620040, 0x0762003f,
	0x0762003d, 0x0762003b, 0x0762003a, 0x07620039,
	0x0662003e, 0x0662003d, 0x0662003c, 0x0662003b,
	0x06620039, 0x06620037, 0x06620035, 0x06620033,
	0x05620046, 0x05620044, 0x05620042, 0x05620040,
	0x0562003e, 0x0562003c, 0x0562003b, 0x05620039,
	0x04620044, 0x04620042, 0x04620040, 0x0462003e,
	0x0462003c, 0x0462003b, 0x04620039, 0x04620038,
	0x0362003c, 0x0362003b, 0x0362003a, 0x03620039,
	0x03620038, 0x03620037, 0x03620035, 0x03620033,
	0x0262004c, 0x0262004a, 0x02620048, 0x02620047,
	0x02620046, 0x02620044, 0x02620043, 0x02620042,
	0x0162004a, 0x01620048, 0x01620046, 0x01620044,
	0x01620043, 0x01620042, 0x01620041, 0x01620040,
	0x00620042, 0x00620040, 0x0062003e, 0x0062003c,
	0x0062003b, 0x00620039, 0x00620037, 0x00620035
};

bool wlc_phy_bist_check_phy(struct brcms_phy_pub *pih)
{
	struct brcms_phy *pi = container_of(pih, struct brcms_phy, pubpi_ro);
	u32 phybist0, phybist1, phybist2, phybist3, phybist4;

	phybist0 = read_phy_reg(pi, 0x0e);
	phybist1 = read_phy_reg(pi, 0x0f);
	phybist2 = read_phy_reg(pi, 0xea);
	phybist3 = read_phy_reg(pi, 0xeb);
	phybist4 = read_phy_reg(pi, 0x156);

	if ((phybist0 == 0) && (phybist1 == 0x4000) && (phybist2 == 0x1fe0) &&
	    (phybist3 == 0) && (phybist4 == 0))
		return true;

	return false;
}

static void wlc_phy_bphy_init_nphy(struct brcms_phy *pi)
{
	u16 addr, val;

	val = 0x1e1f;
	for (addr = (NPHY_TO_BPHY_OFF + BPHY_RSSI_LUT);
	     addr <= (NPHY_TO_BPHY_OFF + BPHY_RSSI_LUT_END); addr++) {
		write_phy_reg(pi, addr, val);
		if (addr == (NPHY_TO_BPHY_OFF + 0x97))
			val = 0x3e3f;
		else
			val -= 0x0202;
	}

	write_phy_reg(pi, NPHY_TO_BPHY_OFF + BPHY_STEP, 0x668);
}

void
wlc_phy_table_write_nphy(struct brcms_phy *pi, u32 id, u32 len, u32 offset,
			 u32 width, const void *data)
{
	struct phytbl_info tbl;

	tbl.tbl_id = id;
	tbl.tbl_len = len;
	tbl.tbl_offset = offset;
	tbl.tbl_width = width;
	tbl.tbl_ptr = data;
	wlc_phy_write_table_nphy(pi, &tbl);
}

void
wlc_phy_table_read_nphy(struct brcms_phy *pi, u32 id, u32 len, u32 offset,
			u32 width, void *data)
{
	struct phytbl_info tbl;

	tbl.tbl_id = id;
	tbl.tbl_len = len;
	tbl.tbl_offset = offset;
	tbl.tbl_width = width;
	tbl.tbl_ptr = data;
	wlc_phy_read_table_nphy(pi, &tbl);
}

static void
wlc_phy_static_table_download_nphy(struct brcms_phy *pi)
{
	uint idx;

	for (idx = 0; idx < mimophytbl_info_sz_rev3; idx++)
		wlc_phy_write_table_nphy(pi, &mimophytbl_info_rev3[idx]);
}

static void wlc_phy_tbl_init_nphy(struct brcms_phy *pi)
{
	uint idx = 0;
	u8 antswctrllut;

	if (pi->phy_init_por)
		wlc_phy_static_table_download_nphy(pi);

	for (idx = 0; idx < mimophytbl_info_sz_rev3_volatile; idx++) {
		if (idx == ANT_SWCTRL_TBL_REV3_IDX) {
			antswctrllut =
				CHSPEC_IS2G(pi->radio_chanspec) ?
				pi->srom_fem2g.antswctrllut :
				pi->srom_fem5g.antswctrllut;
			switch (antswctrllut) {
			case 0:
				wlc_phy_write_table_nphy(
					pi,
					&mimophytbl_info_rev3_volatile
					[idx]);
				break;
			case 1:
				wlc_phy_write_table_nphy(
					pi,
					&mimophytbl_info_rev3_volatile1
					[idx]);
				break;
			case 2:
				wlc_phy_write_table_nphy(
					pi,
					&mimophytbl_info_rev3_volatile2
					[idx]);
				break;
			case 3:
				wlc_phy_write_table_nphy(
					pi,
					&mimophytbl_info_rev3_volatile3
					[idx]);
				break;
			default:
				break;
			}
		} else {
			wlc_phy_write_table_nphy(
				pi,
				&mimophytbl_info_rev3_volatile[idx]);
		}
	}
}

static void
wlc_phy_write_txmacreg_nphy(struct brcms_phy *pi, u16 holdoff, u16 delay)
{
	write_phy_reg(pi, 0x77, holdoff);
	write_phy_reg(pi, 0xb4, delay);
}

void wlc_phy_nphy_tkip_rifs_war(struct brcms_phy *pi, u8 rifs)
{
	u16 holdoff, delay;

	if (rifs) {
		holdoff = 0x10;
		delay = 0x258;
	} else {
		holdoff = 0x15;
		delay = 0x320;
	}

	wlc_phy_write_txmacreg_nphy(pi, holdoff, delay);

	if (pi->sh && (pi->sh->_rifs_phy != rifs))
		pi->sh->_rifs_phy = rifs;
}

static void wlc_phy_txpwrctrl_config_nphy(struct brcms_phy *pi)
{
	pi->nphy_txpwrctrl = PHY_TPC_HW_ON;
	pi->phy_5g_pwrgain = true;
	return;

	pi->nphy_txpwrctrl = PHY_TPC_HW_OFF;
	pi->phy_5g_pwrgain = false;

	if ((pi->sh->boardflags2 & BFL2_TXPWRCTRL_EN) &&
	    NREV_GE(pi->pubpi.phy_rev, 2) && (pi->sh->sromrev >= 4))
		pi->nphy_txpwrctrl = PHY_TPC_HW_ON;
	else if ((pi->sh->sromrev >= 4)
		 && (pi->sh->boardflags2 & BFL2_5G_PWRGAIN))
		pi->phy_5g_pwrgain = true;
}

static void wlc_phy_txpwr_srom_read_ppr_nphy(struct brcms_phy *pi)
{
	u16 bw40po, cddpo, stbcpo, bwduppo;
	uint band_num;
	struct ssb_sprom *sprom = &pi->d11core->bus->sprom;

	if (pi->sh->sromrev >= 9)
		return;

	bw40po = sprom->bw40po;
	pi->bw402gpo = bw40po & 0xf;
	pi->bw405gpo = (bw40po & 0xf0) >> 4;
	pi->bw405glpo = (bw40po & 0xf00) >> 8;
	pi->bw405ghpo = (bw40po & 0xf000) >> 12;

	cddpo = sprom->cddpo;
	pi->cdd2gpo = cddpo & 0xf;
	pi->cdd5gpo = (cddpo & 0xf0) >> 4;
	pi->cdd5glpo = (cddpo & 0xf00) >> 8;
	pi->cdd5ghpo = (cddpo & 0xf000) >> 12;

	stbcpo = sprom->stbcpo;
	pi->stbc2gpo = stbcpo & 0xf;
	pi->stbc5gpo = (stbcpo & 0xf0) >> 4;
	pi->stbc5glpo = (stbcpo & 0xf00) >> 8;
	pi->stbc5ghpo = (stbcpo & 0xf000) >> 12;

	bwduppo = sprom->bwduppo;
	pi->bwdup2gpo = bwduppo & 0xf;
	pi->bwdup5gpo = (bwduppo & 0xf0) >> 4;
	pi->bwdup5glpo = (bwduppo & 0xf00) >> 8;
	pi->bwdup5ghpo = (bwduppo & 0xf000) >> 12;

	for (band_num = 0; band_num < (CH_2G_GROUP + CH_5G_GROUP);
	     band_num++) {
		switch (band_num) {
		case 0:
			pi->nphy_pwrctrl_info[PHY_CORE_0].max_pwr_2g =
				sprom->core_pwr_info[0].maxpwr_2g;
			pi->nphy_pwrctrl_info[PHY_CORE_1].max_pwr_2g =
				sprom->core_pwr_info[1].maxpwr_2g;
			pi->nphy_pwrctrl_info[PHY_CORE_0].pwrdet_2g_a1 =
				sprom->core_pwr_info[0].pa_2g[0];
			pi->nphy_pwrctrl_info[PHY_CORE_1].pwrdet_2g_a1 =
				sprom->core_pwr_info[1].pa_2g[0];
			pi->nphy_pwrctrl_info[PHY_CORE_0].pwrdet_2g_b0 =
				sprom->core_pwr_info[0].pa_2g[1];
			pi->nphy_pwrctrl_info[PHY_CORE_1].pwrdet_2g_b0 =
				sprom->core_pwr_info[1].pa_2g[1];
			pi->nphy_pwrctrl_info[PHY_CORE_0].pwrdet_2g_b1 =
				sprom->core_pwr_info[0].pa_2g[2];
			pi->nphy_pwrctrl_info[PHY_CORE_1].pwrdet_2g_b1 =
				sprom->core_pwr_info[1].pa_2g[2];
			pi->nphy_pwrctrl_info[PHY_CORE_0].idle_targ_2g =
				sprom->core_pwr_info[0].itssi_2g;
			pi->nphy_pwrctrl_info[PHY_CORE_1].idle_targ_2g =
				sprom->core_pwr_info[1].itssi_2g;

			pi->cck2gpo = sprom->cck2gpo;

			pi->ofdm2gpo = sprom->ofdm2gpo;

			pi->mcs2gpo[0] = sprom->mcs2gpo[0];
			pi->mcs2gpo[1] = sprom->mcs2gpo[1];
			pi->mcs2gpo[2] = sprom->mcs2gpo[2];
			pi->mcs2gpo[3] = sprom->mcs2gpo[3];
			pi->mcs2gpo[4] = sprom->mcs2gpo[4];
			pi->mcs2gpo[5] = sprom->mcs2gpo[5];
			pi->mcs2gpo[6] = sprom->mcs2gpo[6];
			pi->mcs2gpo[7] = sprom->mcs2gpo[7];
			break;
		case 1:

			pi->nphy_pwrctrl_info[PHY_CORE_0].max_pwr_5gm =
				sprom->core_pwr_info[0].maxpwr_5g;
			pi->nphy_pwrctrl_info[PHY_CORE_1].max_pwr_5gm =
				sprom->core_pwr_info[1].maxpwr_5g;
			pi->nphy_pwrctrl_info[PHY_CORE_0].pwrdet_5gm_a1 =
				sprom->core_pwr_info[0].pa_5g[0];
			pi->nphy_pwrctrl_info[PHY_CORE_1].pwrdet_5gm_a1 =
				sprom->core_pwr_info[1].pa_5g[0];
			pi->nphy_pwrctrl_info[PHY_CORE_0].pwrdet_5gm_b0 =
				sprom->core_pwr_info[0].pa_5g[1];
			pi->nphy_pwrctrl_info[PHY_CORE_1].pwrdet_5gm_b0 =
				sprom->core_pwr_info[1].pa_5g[1];
			pi->nphy_pwrctrl_info[PHY_CORE_0].pwrdet_5gm_b1 =
				sprom->core_pwr_info[0].pa_5g[2];
			pi->nphy_pwrctrl_info[PHY_CORE_1].pwrdet_5gm_b1 =
				sprom->core_pwr_info[1].pa_5g[2];
			pi->nphy_pwrctrl_info[PHY_CORE_0].idle_targ_5gm =
				sprom->core_pwr_info[0].itssi_5g;
			pi->nphy_pwrctrl_info[PHY_CORE_1].idle_targ_5gm =
				sprom->core_pwr_info[1].itssi_5g;

			pi->ofdm5gpo = sprom->ofdm5gpo;

			pi->mcs5gpo[0] = sprom->mcs5gpo[0];
			pi->mcs5gpo[1] = sprom->mcs5gpo[1];
			pi->mcs5gpo[2] = sprom->mcs5gpo[2];
			pi->mcs5gpo[3] = sprom->mcs5gpo[3];
			pi->mcs5gpo[4] = sprom->mcs5gpo[4];
			pi->mcs5gpo[5] = sprom->mcs5gpo[5];
			pi->mcs5gpo[6] = sprom->mcs5gpo[6];
			pi->mcs5gpo[7] = sprom->mcs5gpo[7];
			break;
		case 2:

			pi->nphy_pwrctrl_info[0].max_pwr_5gl =
				sprom->core_pwr_info[0].maxpwr_5gl;
			pi->nphy_pwrctrl_info[1].max_pwr_5gl =
				sprom->core_pwr_info[1].maxpwr_5gl;
			pi->nphy_pwrctrl_info[0].pwrdet_5gl_a1 =
				sprom->core_pwr_info[0].pa_5gl[0];
			pi->nphy_pwrctrl_info[1].pwrdet_5gl_a1 =
				sprom->core_pwr_info[1].pa_5gl[0];
			pi->nphy_pwrctrl_info[0].pwrdet_5gl_b0 =
				sprom->core_pwr_info[0].pa_5gl[1];
			pi->nphy_pwrctrl_info[1].pwrdet_5gl_b0 =
				sprom->core_pwr_info[1].pa_5gl[1];
			pi->nphy_pwrctrl_info[0].pwrdet_5gl_b1 =
				sprom->core_pwr_info[0].pa_5gl[2];
			pi->nphy_pwrctrl_info[1].pwrdet_5gl_b1 =
				sprom->core_pwr_info[1].pa_5gl[2];
			pi->nphy_pwrctrl_info[0].idle_targ_5gl = 0;
			pi->nphy_pwrctrl_info[1].idle_targ_5gl = 0;

			pi->ofdm5glpo = sprom->ofdm5glpo;

			pi->mcs5glpo[0] = sprom->mcs5glpo[0];
			pi->mcs5glpo[1] = sprom->mcs5glpo[1];
			pi->mcs5glpo[2] = sprom->mcs5glpo[2];
			pi->mcs5glpo[3] = sprom->mcs5glpo[3];
			pi->mcs5glpo[4] = sprom->mcs5glpo[4];
			pi->mcs5glpo[5] = sprom->mcs5glpo[5];
			pi->mcs5glpo[6] = sprom->mcs5glpo[6];
			pi->mcs5glpo[7] = sprom->mcs5glpo[7];
			break;
		case 3:

			pi->nphy_pwrctrl_info[0].max_pwr_5gh =
				sprom->core_pwr_info[0].maxpwr_5gh;
			pi->nphy_pwrctrl_info[1].max_pwr_5gh =
				sprom->core_pwr_info[1].maxpwr_5gh;
			pi->nphy_pwrctrl_info[0].pwrdet_5gh_a1 =
				sprom->core_pwr_info[0].pa_5gh[0];
			pi->nphy_pwrctrl_info[1].pwrdet_5gh_a1 =
				sprom->core_pwr_info[1].pa_5gh[0];
			pi->nphy_pwrctrl_info[0].pwrdet_5gh_b0 =
				sprom->core_pwr_info[0].pa_5gh[1];
			pi->nphy_pwrctrl_info[1].pwrdet_5gh_b0 =
				sprom->core_pwr_info[1].pa_5gh[1];
			pi->nphy_pwrctrl_info[0].pwrdet_5gh_b1 =
				sprom->core_pwr_info[0].pa_5gh[2];
			pi->nphy_pwrctrl_info[1].pwrdet_5gh_b1 =
				sprom->core_pwr_info[1].pa_5gh[2];
			pi->nphy_pwrctrl_info[0].idle_targ_5gh = 0;
			pi->nphy_pwrctrl_info[1].idle_targ_5gh = 0;

			pi->ofdm5ghpo = sprom->ofdm5ghpo;

			pi->mcs5ghpo[0] = sprom->mcs5ghpo[0];
			pi->mcs5ghpo[1] = sprom->mcs5ghpo[1];
			pi->mcs5ghpo[2] = sprom->mcs5ghpo[2];
			pi->mcs5ghpo[3] = sprom->mcs5ghpo[3];
			pi->mcs5ghpo[4] = sprom->mcs5ghpo[4];
			pi->mcs5ghpo[5] = sprom->mcs5ghpo[5];
			pi->mcs5ghpo[6] = sprom->mcs5ghpo[6];
			pi->mcs5ghpo[7] = sprom->mcs5ghpo[7];
			break;
		}
	}

	wlc_phy_txpwr_apply_nphy(pi);
}

static void wlc_phy_txpwr_srom_read_nphy(struct brcms_phy *pi)
{
	struct ssb_sprom *sprom = &pi->d11core->bus->sprom;

	pi->antswitch = sprom->antswitch;
	pi->aa2g = sprom->ant_available_bg;
	pi->aa5g = sprom->ant_available_a;

	pi->srom_fem2g.tssipos = sprom->fem.ghz2.tssipos;
	pi->srom_fem2g.extpagain = sprom->fem.ghz2.extpa_gain;
	pi->srom_fem2g.pdetrange = sprom->fem.ghz2.pdet_range;
	pi->srom_fem2g.triso = sprom->fem.ghz2.tr_iso;
	pi->srom_fem2g.antswctrllut = sprom->fem.ghz2.antswlut;

	pi->srom_fem5g.tssipos = sprom->fem.ghz5.tssipos;
	pi->srom_fem5g.extpagain = sprom->fem.ghz5.extpa_gain;
	pi->srom_fem5g.pdetrange = sprom->fem.ghz5.pdet_range;
	pi->srom_fem5g.triso = sprom->fem.ghz5.tr_iso;
	if (sprom->fem.ghz5.antswlut)
		pi->srom_fem5g.antswctrllut = sprom->fem.ghz5.antswlut;
	else
		pi->srom_fem5g.antswctrllut = sprom->fem.ghz2.antswlut;

	wlc_phy_txpower_ipa_upd(pi);

	pi->phy_txcore_disable_temp = sprom->tempthresh;
	if (pi->phy_txcore_disable_temp == 0)
		pi->phy_txcore_disable_temp = PHY_CHAIN_TX_DISABLE_TEMP;

	pi->phy_tempsense_offset = sprom->tempoffset;
	if (pi->phy_tempsense_offset != 0) {
		if (pi->phy_tempsense_offset >
		    (NPHY_SROM_TEMPSHIFT + NPHY_SROM_MAXTEMPOFFSET))
			pi->phy_tempsense_offset = NPHY_SROM_MAXTEMPOFFSET;
		else if (pi->phy_tempsense_offset < (NPHY_SROM_TEMPSHIFT +
						     NPHY_SROM_MINTEMPOFFSET))
			pi->phy_tempsense_offset = NPHY_SROM_MINTEMPOFFSET;
		else
			pi->phy_tempsense_offset -= NPHY_SROM_TEMPSHIFT;
	}

	pi->phy_txcore_enable_temp =
		pi->phy_txcore_disable_temp - PHY_HYSTERESIS_DELTATEMP;

	pi->phycal_tempdelta = sprom->phycal_tempdelta;
	if (pi->phycal_tempdelta > NPHY_CAL_MAXTEMPDELTA)
		pi->phycal_tempdelta = 0;

	wlc_phy_txpwr_srom_read_ppr_nphy(pi);
}

void wlc_phy_attach_nphy(struct brcms_phy *pi)
{
	uint i;

	pi->nphy_gband_spurwar_en = true;
	if (pi->sh->boardflags2 & BFL2_SPUR_WAR)
		pi->nphy_aband_spurwar_en = true;
	if (pi->sh->boardflags2 & BFL2_2G_SPUR_WAR)
		pi->nphy_gband_spurwar2_en = true;

	pi->n_preamble_override = AUTO;

	pi->nphy_txrx_chain = AUTO;
	pi->phy_scraminit = AUTO;

	pi->nphy_rxcalparams = 0x010100B5;

	pi->nphy_perical = PHY_PERICAL_MPHASE;
	pi->mphase_cal_phase_id = MPHASE_CAL_STATE_IDLE;
	pi->mphase_txcal_numcmds = MPHASE_TXCAL_NUMCMDS;

	pi->nphy_gain_boost = true;
	pi->nphy_elna_gain_config = false;
	pi->radio_is_on = false;

	for (i = 0; i < pi->pubpi.phy_corenum; i++)
		pi->nphy_txpwrindex[i].index = AUTO;

	wlc_phy_txpwrctrl_config_nphy(pi);
	if (pi->nphy_txpwrctrl == PHY_TPC_HW_ON)
		pi->hwpwrctrl_capable = true;

	pi->pi_fptr.init = wlc_phy_init_nphy;
	pi->pi_fptr.calinit = wlc_phy_cal_init_nphy;
	pi->pi_fptr.chanset = wlc_phy_chanspec_set_nphy;
	pi->pi_fptr.txpwrrecalc = wlc_phy_txpower_recalc_target_nphy;

	wlc_phy_txpwr_srom_read_nphy(pi);
}

static void wlc_phy_update_mimoconfig_nphy(struct brcms_phy *pi, s32 preamble)
{
	bool gf_preamble = false;
	u16 val;

	if (preamble == BRCMS_N_PREAMBLE_GF)
		gf_preamble = true;

	val = read_phy_reg(pi, 0xed);

	val |= RX_GF_MM_AUTO;
	val &= ~RX_GF_OR_MM;
	if (gf_preamble)
		val |= RX_GF_OR_MM;

	write_phy_reg(pi, 0xed, val);
}

static void wlc_phy_ipa_set_tx_digi_filts_nphy(struct brcms_phy *pi)
{
	int j, type;
	u16 addr_offset[] = { 0x186, 0x195, 0x2c5};

	for (type = 0; type < 3; type++) {
		for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
			write_phy_reg(pi, addr_offset[type] + j,
				      NPHY_IPA_REV4_txdigi_filtcoeffs[type][j]);
	}

	if (pi->bw == WL_CHANSPEC_BW_40) {
		for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
			write_phy_reg(pi, 0x186 + j,
				      NPHY_IPA_REV4_txdigi_filtcoeffs[3][j]);
	} else {
		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
				write_phy_reg(pi, 0x186 + j,
					NPHY_IPA_REV4_txdigi_filtcoeffs[5][j]);
		}

		if (CHSPEC_CHANNEL(pi->radio_chanspec) == 14) {
			for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
				write_phy_reg(pi, 0x2c5 + j,
					NPHY_IPA_REV4_txdigi_filtcoeffs[6][j]);
		}
	}
}

static void wlc_phy_ipa_restore_tx_digi_filts_nphy(struct brcms_phy *pi)
{
	int j;

	if (pi->bw == WL_CHANSPEC_BW_40) {
		for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
			write_phy_reg(pi, 0x195 + j,
				      NPHY_IPA_REV4_txdigi_filtcoeffs[4][j]);
	} else {
		for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
			write_phy_reg(pi, 0x186 + j,
				      NPHY_IPA_REV4_txdigi_filtcoeffs[3][j]);
	}
}

static void
wlc_phy_set_rfseq_nphy(struct brcms_phy *pi, u8 cmd, const u8 *events,
		       const u8 *dlys, u8 len)
{
	u32 t1_offset, t2_offset;
	u8 ctr;
	u8 end_event =
		NREV_GE(pi->pubpi.phy_rev,
			3) ? NPHY_REV3_RFSEQ_CMD_END : NPHY_RFSEQ_CMD_END;
	u8 end_dly = 1;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	t1_offset = cmd << 4;
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, len, t1_offset, 8,
				 events);
	t2_offset = t1_offset + 0x080;
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, len, t2_offset, 8,
				 dlys);

	for (ctr = len; ctr < 16; ctr++) {
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 1,
					 t1_offset + ctr, 8, &end_event);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 1,
					 t2_offset + ctr, 8, &end_dly);
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static void
wlc_phy_war_force_trsw_to_R_cliplo_nphy(struct brcms_phy *pi, u8 core)
{
	if (core == PHY_CORE_0) {
		write_phy_reg(pi, 0x38, 0x4);
		if (CHSPEC_IS2G(pi->radio_chanspec))
			write_phy_reg(pi, 0x37, 0x0060);
		else
			write_phy_reg(pi, 0x37, 0x1080);
	} else if (core == PHY_CORE_1) {
		write_phy_reg(pi, 0x2ae, 0x4);
		if (CHSPEC_IS2G(pi->radio_chanspec))
			write_phy_reg(pi, 0x2ad, 0x0060);
		else
			write_phy_reg(pi, 0x2ad, 0x1080);
	}
}

static void wlc_phy_war_txchain_upd_nphy(struct brcms_phy *pi, u8 txchain)
{
	u8 txchain0, txchain1;

	txchain0 = txchain & 0x1;
	txchain1 = (txchain & 0x2) >> 1;
	if (!txchain0)
		wlc_phy_war_force_trsw_to_R_cliplo_nphy(pi, PHY_CORE_0);

	if (!txchain1)
		wlc_phy_war_force_trsw_to_R_cliplo_nphy(pi, PHY_CORE_1);
}

static void wlc_phy_workarounds_nphy_gainctrl(struct brcms_phy *pi)
{
	u16 currband;
	static const s8 lna1G_gain_db_rev6[] = { 8, 13, 18, 25 };
	static const s8 lna1G_gain_db_rev6_224B0[] = { 10, 14, 19, 27 };
	static const s8 lna1A_gain_db_rev6[] = { 6, 10, 16, 21 };
	const s8 *lna1_gain_db = NULL;
	static const s8 lna2G_gain_db_rev6[] = { -5, 6, 10, 14 };
	static const s8 lna2G_gain_db_rev6_224B0[] = { -5, 6, 10, 15 };
	static const s8 lna2A_gain_db_rev6[] = { -7, 0, 4, 8 };
	const s8 *lna2_gain_db = NULL;
	static const s8 tiaG_gain_db[] = {
		0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A };
	static const s8 tiaA_gain_db_rev6[] = {
		0x0d, 0x0d, 0x0d, 0x0d, 0x0d, 0x0d, 0x0d, 0x0d, 0x0d, 0x0d };
	const s8 *tia_gain_db;
	static const s8 tiaG_gainbits[] = {
		0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03 };
	static const s8 tiaA_gainbits_rev6[] = {
		0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 };
	const s8 *tia_gainbits;
	static const s8 lpf_gain_db[] = { 0x00, 0x06, 0x0c, 0x12, 0x12, 0x12 };
	static const s8 lpf_gainbits[] = { 0x00, 0x01, 0x02, 0x03, 0x03, 0x03 };
	static const u16 rfseqG_init_gain_rev6[] = { 0x513f, 0x513f };
	static const u16 rfseqG_init_gain_rev6_224B0[] = { 0x413f, 0x413f };
	static const u16 rfseqG_init_gain_rev6_elna[] = { 0x113f, 0x113f };
	static const u16 rfseqA_init_gain_rev6[] = { 0x714f, 0x714f };
	const u16 *rfseq_init_gain;
	u16 initG_gaincode_rev6 = 0x527e;
	u16 initG_gaincode_rev6_224B0 = 0x427e;
	u16 initG_gaincode_rev6_elna = 0x127e;
	u16 initA_gaincode_rev6 = 0x729e;
	u16 init_gaincode;
	u16 clip1hiG_gaincode_rev6 = 0x007e;
	u16 clip1hiA_gaincode_rev6 = 0x029e;
	u16 clip1hi_gaincode;
	u16 clip1mdG_gaincode = 0x0066;
	u16 clip1mdA_gaincode_rev6 = 0x2084;
	u16 clip1md_gaincode = 0;
	static const u16 clip1loG_gaincode_rev6[] = {
		0x106a, 0x106c, 0x1074, 0x107c, 0x007e, 0x107e, 0x207e, 0x307e
	};
	u16 clip1loG_gaincode_rev6_224B0 = 0x1074;
	u16 clip1loA_gaincode_rev6 = 0x2086;
	u16 clip1lo_gaincode;
	u8 crsminG_th_rev6 = 0x18;
	u8 crsminA_th_rev6 = 0x24;
	u8 crsmin_th;
	u8 crsminlG_th_rev6 = 0x18;
	u8 crsminlA_th_rev6 = 0x24;
	u8 crsminl_th = 0;
	u8 crsminuG_th_rev6 = 0x18;
	u8 crsminuA_th_rev6 = 0x24;
	u8 crsminuA_th_rev6_224B0 = 0x2d;
	u8 crsminu_th;
	u16 nbclipG_th_rev6 = 0x1d0;
	u16 nbclipA_th_rev6 = 0x0f0;
	u16 nbclip_th = 0;
	u8 w1clipG_th_rev6 = 5;
	u8 w1clipA_th = 25, w1clip_th;
	u8 rssi_gain_default = 0x50;
	u8 rssiG_gain_rev6_224B0 = 0x50;
	u8 rssiA_gain_rev6 = 0x90;
	u8 rssi_gain;
	u8 triso;

	triso = (CHSPEC_IS5G(pi->radio_chanspec)) ? pi->srom_fem5g.triso :
		pi->srom_fem2g.triso;

	mod_phy_reg(pi, 0xa0, (0x1 << 6), (1 << 6));

	mod_phy_reg(pi, 0x1c, (0x1 << 13), (1 << 13));
	mod_phy_reg(pi, 0x32, (0x1 << 13), (1 << 13));

	currband =
		read_phy_reg(pi, 0x09) & NPHY_BandControl_currentBand;
	if (currband == 0) {
		if (pi->pubpi.radiorev == 11) {
			lna1_gain_db = lna1G_gain_db_rev6_224B0;
			lna2_gain_db = lna2G_gain_db_rev6_224B0;
			rfseq_init_gain =
				rfseqG_init_gain_rev6_224B0;
			init_gaincode =
				initG_gaincode_rev6_224B0;
			clip1hi_gaincode =
				clip1hiG_gaincode_rev6;
			clip1lo_gaincode =
				clip1loG_gaincode_rev6_224B0;
			nbclip_th = nbclipG_th_rev6;
			w1clip_th = w1clipG_th_rev6;
			crsmin_th = crsminG_th_rev6;
			crsminl_th = crsminlG_th_rev6;
			crsminu_th = crsminuG_th_rev6;
			rssi_gain = rssiG_gain_rev6_224B0;
		} else {
			lna1_gain_db = lna1G_gain_db_rev6;
			lna2_gain_db = lna2G_gain_db_rev6;
			if (pi->sh->boardflags & BFL_EXTLNA) {
				rfseq_init_gain =
				     rfseqG_init_gain_rev6_elna;
				init_gaincode =
				       initG_gaincode_rev6_elna;
			} else {
				rfseq_init_gain =
					rfseqG_init_gain_rev6;
				init_gaincode =
					initG_gaincode_rev6;
			}
			clip1hi_gaincode =
				clip1hiG_gaincode_rev6;
			switch (triso) {
			case 0:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[0];
				break;
			case 1:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[1];
				break;
			case 2:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[2];
				break;
			case 3:
			default:

				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[3];
				break;
			case 4:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[4];
				break;
			case 5:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[5];
				break;
			case 6:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[6];
				break;
			case 7:
				clip1lo_gaincode =
					clip1loG_gaincode_rev6
					[7];
				break;
			}
			nbclip_th = nbclipG_th_rev6;
			w1clip_th = w1clipG_th_rev6;
			crsmin_th = crsminG_th_rev6;
			crsminl_th = crsminlG_th_rev6;
			crsminu_th = crsminuG_th_rev6;
			rssi_gain = rssi_gain_default;
		}
		tia_gain_db = tiaG_gain_db;
		tia_gainbits = tiaG_gainbits;
		clip1md_gaincode = clip1mdG_gaincode;
	} else {
		lna1_gain_db = lna1A_gain_db_rev6;
		lna2_gain_db = lna2A_gain_db_rev6;
		tia_gain_db = tiaA_gain_db_rev6;
		tia_gainbits = tiaA_gainbits_rev6;
		rfseq_init_gain = rfseqA_init_gain_rev6;
		init_gaincode = initA_gaincode_rev6;
		clip1hi_gaincode = clip1hiA_gaincode_rev6;
		clip1md_gaincode = clip1mdA_gaincode_rev6;
		clip1lo_gaincode = clip1loA_gaincode_rev6;
		crsmin_th = crsminA_th_rev6;
		crsminl_th = crsminlA_th_rev6;
		if ((pi->pubpi.radiorev == 11) &&
		    (CHSPEC_IS40(pi->radio_chanspec) == 0))
			crsminu_th = crsminuA_th_rev6_224B0;
		else
			crsminu_th = crsminuA_th_rev6;

		nbclip_th = nbclipA_th_rev6;
		rssi_gain = rssiA_gain_rev6;
		w1clip_th = w1clipA_th;
	}

	write_radio_reg(pi,
			(RADIO_2056_RX_BIASPOLE_LNAG1_IDAC |
			 RADIO_2056_RX0), 0x17);
	write_radio_reg(pi,
			(RADIO_2056_RX_BIASPOLE_LNAG1_IDAC |
			 RADIO_2056_RX1), 0x17);

	write_radio_reg(pi, (RADIO_2056_RX_LNAG2_IDAC | RADIO_2056_RX0),
			0xf0);
	write_radio_reg(pi, (RADIO_2056_RX_LNAG2_IDAC | RADIO_2056_RX1),
			0xf0);

	write_radio_reg(pi, (RADIO_2056_RX_RSSI_POLE | RADIO_2056_RX0),
			0x0);
	write_radio_reg(pi, (RADIO_2056_RX_RSSI_POLE | RADIO_2056_RX1),
			0x0);

	write_radio_reg(pi, (RADIO_2056_RX_RSSI_GAIN | RADIO_2056_RX0),
			rssi_gain);
	write_radio_reg(pi, (RADIO_2056_RX_RSSI_GAIN | RADIO_2056_RX1),
			rssi_gain);

	write_radio_reg(pi,
			(RADIO_2056_RX_BIASPOLE_LNAA1_IDAC |
			 RADIO_2056_RX0), 0x17);
	write_radio_reg(pi,
			(RADIO_2056_RX_BIASPOLE_LNAA1_IDAC |
			 RADIO_2056_RX1), 0x17);

	write_radio_reg(pi, (RADIO_2056_RX_LNAA2_IDAC | RADIO_2056_RX0),
			0xFF);
	write_radio_reg(pi, (RADIO_2056_RX_LNAA2_IDAC | RADIO_2056_RX1),
			0xFF);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN1, 4, 8,
				 8, lna1_gain_db);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN2, 4, 8,
				 8, lna1_gain_db);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN1, 4, 0x10,
				 8, lna2_gain_db);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN2, 4, 0x10,
				 8, lna2_gain_db);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN1, 10, 0x20,
				 8, tia_gain_db);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN2, 10, 0x20,
				 8, tia_gain_db);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAINBITS1, 10, 0x20,
				 8, tia_gainbits);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAINBITS2, 10, 0x20,
				 8, tia_gainbits);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN1, 6, 0x40,
				 8, &lpf_gain_db);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAIN2, 6, 0x40,
				 8, &lpf_gain_db);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAINBITS1, 6, 0x40,
				 8, &lpf_gainbits);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_GAINBITS2, 6, 0x40,
				 8, &lpf_gainbits);

	write_phy_reg(pi, 0x20, init_gaincode);
	write_phy_reg(pi, 0x2a7, init_gaincode);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ,
				 pi->pubpi.phy_corenum, 0x106, 16,
				 rfseq_init_gain);

	write_phy_reg(pi, 0x22, clip1hi_gaincode);
	write_phy_reg(pi, 0x2a9, clip1hi_gaincode);

	write_phy_reg(pi, 0x24, clip1md_gaincode);
	write_phy_reg(pi, 0x2ab, clip1md_gaincode);

	write_phy_reg(pi, 0x37, clip1lo_gaincode);
	write_phy_reg(pi, 0x2ad, clip1lo_gaincode);

	mod_phy_reg(pi, 0x27d, (0xff << 0), (crsmin_th << 0));
	mod_phy_reg(pi, 0x280, (0xff << 0), (crsminl_th << 0));
	mod_phy_reg(pi, 0x283, (0xff << 0), (crsminu_th << 0));

	write_phy_reg(pi, 0x2b, nbclip_th);
	write_phy_reg(pi, 0x41, nbclip_th);

	mod_phy_reg(pi, 0x27, (0x3f << 0), (w1clip_th << 0));
	mod_phy_reg(pi, 0x3d, (0x3f << 0), (w1clip_th << 0));

	write_phy_reg(pi, 0x150, 0x809c);
}

static void wlc_phy_workarounds_nphy_rev3(struct brcms_phy *pi)
{
	static const u8 rfseq_tx2rx_events_rev3[] = {
		NPHY_REV3_RFSEQ_CMD_EXT_PA,
		NPHY_REV3_RFSEQ_CMD_INT_PA_PU,
		NPHY_REV3_RFSEQ_CMD_TX_GAIN,
		NPHY_REV3_RFSEQ_CMD_RXPD_TXPD,
		NPHY_REV3_RFSEQ_CMD_TR_SWITCH,
		NPHY_REV3_RFSEQ_CMD_RXG_FBW,
		NPHY_REV3_RFSEQ_CMD_CLR_HIQ_DIS,
		NPHY_REV3_RFSEQ_CMD_END
	};
	static const u8 rfseq_tx2rx_dlys_rev3[] = { 8, 4, 2, 2, 4, 4, 6, 1 };
	u8 rfseq_rx2tx_events_rev3[] = {
		NPHY_REV3_RFSEQ_CMD_NOP,
		NPHY_REV3_RFSEQ_CMD_RXG_FBW,
		NPHY_REV3_RFSEQ_CMD_TR_SWITCH,
		NPHY_REV3_RFSEQ_CMD_CLR_HIQ_DIS,
		NPHY_REV3_RFSEQ_CMD_RXPD_TXPD,
		NPHY_REV3_RFSEQ_CMD_TX_GAIN,
		NPHY_REV3_RFSEQ_CMD_INT_PA_PU,
		NPHY_REV3_RFSEQ_CMD_EXT_PA,
		NPHY_REV3_RFSEQ_CMD_END
	};
	u8 rfseq_rx2tx_dlys_rev3[] = { 8, 6, 6, 4, 4, 18, 42, 1, 1 };
	static const u8 rfseq_rx2tx_events_rev3_ipa[] = {
		NPHY_REV3_RFSEQ_CMD_NOP,
		NPHY_REV3_RFSEQ_CMD_RXG_FBW,
		NPHY_REV3_RFSEQ_CMD_TR_SWITCH,
		NPHY_REV3_RFSEQ_CMD_CLR_HIQ_DIS,
		NPHY_REV3_RFSEQ_CMD_RXPD_TXPD,
		NPHY_REV3_RFSEQ_CMD_TX_GAIN,
		NPHY_REV3_RFSEQ_CMD_CLR_RXRX_BIAS,
		NPHY_REV3_RFSEQ_CMD_INT_PA_PU,
		NPHY_REV3_RFSEQ_CMD_END
	};
	static const u8 rfseq_rx2tx_dlys_rev3_ipa[] =
	    { 8, 6, 6, 4, 4, 16, 43, 1, 1 };
	s16 alpha0, alpha1, alpha2;
	s16 beta0, beta1, beta2;
	u32 leg_data_weights, ht_data_weights, nss1_data_weights,
	    stbc_data_weights;
	u8 chan_freq_range = 0;
	static const u16 dac_control = 0x0002;
	u16 aux_adc_vmid_rev4[] = { 0xa2, 0xb4, 0xb4, 0x89 };
	u16 *aux_adc_vmid;
	u16 aux_adc_gain_rev4[] = { 0x02, 0x02, 0x02, 0x00 };
	u16 *aux_adc_gain;
	static const u16 sk_adc_vmid[] = { 0xb4, 0xb4, 0xb4, 0x24 };
	static const u16 sk_adc_gain[] = { 0x02, 0x02, 0x02, 0x02 };
	s32 min_nvar_val = 0x18d;
	u8 pdetrange;
	u8 triso;

	write_phy_reg(pi, 0x23f, 0x1f8);
	write_phy_reg(pi, 0x240, 0x1f8);

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_CMPMETRICDATAWEIGHTTBL,
				1, 0, 32, &leg_data_weights);
	leg_data_weights = leg_data_weights & 0xffffff;
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CMPMETRICDATAWEIGHTTBL,
				 1, 0, 32, &leg_data_weights);

	alpha0 = 293;
	alpha1 = 435;
	alpha2 = 261;
	beta0 = 366;
	beta1 = 205;
	beta2 = 32;
	write_phy_reg(pi, 0x145, alpha0);
	write_phy_reg(pi, 0x146, alpha1);
	write_phy_reg(pi, 0x147, alpha2);
	write_phy_reg(pi, 0x148, beta0);
	write_phy_reg(pi, 0x149, beta1);
	write_phy_reg(pi, 0x14a, beta2);

	write_phy_reg(pi, 0x38, 0xC);
	write_phy_reg(pi, 0x2ae, 0xC);

	wlc_phy_set_rfseq_nphy(pi, NPHY_RFSEQ_TX2RX,
			       rfseq_tx2rx_events_rev3,
			       rfseq_tx2rx_dlys_rev3,
			       ARRAY_SIZE(rfseq_tx2rx_events_rev3));

	if (PHY_IPA(pi))
		wlc_phy_set_rfseq_nphy(pi, NPHY_RFSEQ_RX2TX,
				       rfseq_rx2tx_events_rev3_ipa,
				       rfseq_rx2tx_dlys_rev3_ipa,
				       ARRAY_SIZE (rfseq_rx2tx_events_rev3_ipa));

	if ((pi->sh->hw_phyrxchain != 0x3) &&
	    (pi->sh->hw_phyrxchain != pi->sh->hw_phytxchain)) {
		if (PHY_IPA(pi)) {
			rfseq_rx2tx_dlys_rev3[5] = 59;
			rfseq_rx2tx_dlys_rev3[6] = 1;
			rfseq_rx2tx_events_rev3[7] = NPHY_REV3_RFSEQ_CMD_END;
		}

		wlc_phy_set_rfseq_nphy(pi, NPHY_RFSEQ_RX2TX,
				       rfseq_rx2tx_events_rev3,
				       rfseq_rx2tx_dlys_rev3,
				       ARRAY_SIZE (rfseq_rx2tx_events_rev3));
	}

	if (CHSPEC_IS2G(pi->radio_chanspec))
		write_phy_reg(pi, 0x6a, 0x2);
	else
		write_phy_reg(pi, 0x6a, 0x9c40);

	mod_phy_reg(pi, 0x294, (0xf << 8), (7 << 8));

	if (CHSPEC_IS40(pi->radio_chanspec) == 0) {
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_NOISEVAR, 1, 3,
					 32, &min_nvar_val);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_NOISEVAR, 1,
					 127, 32, &min_nvar_val);
	} else {
		min_nvar_val = noise_var_tbl_rev3[3];
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_NOISEVAR, 1, 3,
					 32, &min_nvar_val);

		min_nvar_val = noise_var_tbl_rev3[127];
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_NOISEVAR, 1,
					 127, 32, &min_nvar_val);
	}

	wlc_phy_workarounds_nphy_gainctrl(pi);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 0x00, 16,
				 &dac_control);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 0x10, 16,
				 &dac_control);

	pdetrange = (CHSPEC_IS5G(pi->radio_chanspec)) ?
			pi->srom_fem5g.pdetrange : pi->srom_fem2g.pdetrange;

	if (pdetrange == 0) {
		aux_adc_vmid = aux_adc_vmid_rev4;
		aux_adc_gain = aux_adc_gain_rev4;
		chan_freq_range = wlc_phy_get_chan_freq_range_nphy(pi, 0);
		if (chan_freq_range != WL_CHAN_FREQ_RANGE_2G) {
			switch (chan_freq_range) {
			case WL_CHAN_FREQ_RANGE_5GL:
				aux_adc_vmid[3] = 0x89;
				aux_adc_gain[3] = 0;
				break;
			case WL_CHAN_FREQ_RANGE_5GM:
				aux_adc_vmid[3] = 0x89;
				aux_adc_gain[3] = 0;
				break;
			case WL_CHAN_FREQ_RANGE_5GH:
				aux_adc_vmid[3] = 0x89;
				aux_adc_gain[3] = 0;
				break;
			default:
				break;
			}
		}
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x08, 16, aux_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x18, 16, aux_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x0c, 16, aux_adc_gain);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x1c, 16, aux_adc_gain);
	} else if (pdetrange == 1) {
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x08, 16, sk_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x18, 16, sk_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x0c, 16, sk_adc_gain);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x1c, 16, sk_adc_gain);
	} else if (pdetrange == 2) {
		u16 bcm_adc_vmid[] = { 0xa2, 0xb4, 0xb4, 0x74 };
		u16 bcm_adc_gain[] = { 0x02, 0x02, 0x02, 0x04 };

		chan_freq_range =
		    wlc_phy_get_chan_freq_range_nphy(pi, 0);
		if (chan_freq_range != WL_CHAN_FREQ_RANGE_2G) {
			bcm_adc_vmid[3] = 0x8e;
			bcm_adc_gain[3] = 0x03;
		} else {
			bcm_adc_vmid[3] = 0x94;
			bcm_adc_gain[3] = 0x03;
		}

		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x08, 16, bcm_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x18, 16, bcm_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x0c, 16, bcm_adc_gain);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x1c, 16, bcm_adc_gain);
	} else if (pdetrange == 3) {
		chan_freq_range = wlc_phy_get_chan_freq_range_nphy(pi, 0);
		if ((NREV_GE(pi->pubpi.phy_rev, 4)) &&
		    (chan_freq_range == WL_CHAN_FREQ_RANGE_2G)) {
			u16 auxadc_vmid[] = { 0xa2, 0xb4, 0xb4, 0x270 };
			u16 auxadc_gain[] = { 0x02, 0x02, 0x02, 0x00 };

			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
						 0x08, 16, auxadc_vmid);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
						 0x18, 16, auxadc_vmid);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
						 0x0c, 16, auxadc_gain);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
						 0x1c, 16, auxadc_gain);
		}
	} else if ((pdetrange == 4) || (pdetrange == 5)) {
		u16 bcm_adc_vmid[] = { 0xa2, 0xb4, 0xb4, 0x0 };
		u16 bcm_adc_gain[] = { 0x02, 0x02, 0x02, 0x0 };
		u16 Vmid[2], Av[2];

		chan_freq_range = wlc_phy_get_chan_freq_range_nphy(pi, 0);
		if (chan_freq_range != WL_CHAN_FREQ_RANGE_2G) {
			Vmid[0] = (pdetrange == 4) ? 0x8e : 0x89;
			Vmid[1] = (pdetrange == 4) ? 0x96 : 0x89;
			Av[0] = (pdetrange == 4) ? 2 : 0;
			Av[1] = (pdetrange == 4) ? 2 : 0;
		} else {
			Vmid[0] = (pdetrange == 4) ? 0x89 : 0x74;
			Vmid[1] = (pdetrange == 4) ? 0x8b : 0x70;
			Av[0] = (pdetrange == 4) ? 2 : 0;
			Av[1] = (pdetrange == 4) ? 2 : 0;
		}

		bcm_adc_vmid[3] = Vmid[0];
		bcm_adc_gain[3] = Av[0];
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x08, 16, bcm_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x0c, 16, bcm_adc_gain);

		bcm_adc_vmid[3] = Vmid[1];
		bcm_adc_gain[3] = Av[1];
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x18, 16, bcm_adc_vmid);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 4,
					 0x1c, 16, bcm_adc_gain);
	}

	write_radio_reg(pi, (RADIO_2056_RX_MIXA_MAST_BIAS | RADIO_2056_RX0), 0x0);
	write_radio_reg(pi, (RADIO_2056_RX_MIXA_MAST_BIAS | RADIO_2056_RX1), 0x0);

	write_radio_reg(pi, (RADIO_2056_RX_MIXA_BIAS_MAIN | RADIO_2056_RX0), 0x6);
	write_radio_reg(pi, (RADIO_2056_RX_MIXA_BIAS_MAIN | RADIO_2056_RX1), 0x6);

	write_radio_reg(pi, (RADIO_2056_RX_MIXA_BIAS_AUX | RADIO_2056_RX0), 0x7);
	write_radio_reg(pi, (RADIO_2056_RX_MIXA_BIAS_AUX | RADIO_2056_RX1), 0x7);

	write_radio_reg(pi, (RADIO_2056_RX_MIXA_LOB_BIAS | RADIO_2056_RX0), 0x88);
	write_radio_reg(pi, (RADIO_2056_RX_MIXA_LOB_BIAS | RADIO_2056_RX1), 0x88);

	write_radio_reg(pi, (RADIO_2056_RX_MIXA_CMFB_IDAC | RADIO_2056_RX0), 0x0);
	write_radio_reg(pi, (RADIO_2056_RX_MIXA_CMFB_IDAC | RADIO_2056_RX1), 0x0);

	write_radio_reg(pi, (RADIO_2056_RX_MIXG_CMFB_IDAC | RADIO_2056_RX0), 0x0);
	write_radio_reg(pi, (RADIO_2056_RX_MIXG_CMFB_IDAC | RADIO_2056_RX1), 0x0);

	triso = (CHSPEC_IS5G(pi->radio_chanspec)) ?
		 pi->srom_fem5g.triso : pi->srom_fem2g.triso;
	if (triso == 7) {
		wlc_phy_war_force_trsw_to_R_cliplo_nphy(pi, PHY_CORE_0);
		wlc_phy_war_force_trsw_to_R_cliplo_nphy(pi, PHY_CORE_1);
	}

	wlc_phy_war_txchain_upd_nphy(pi, pi->sh->hw_phytxchain);

	if (((pi->sh->boardflags2 & BFL2_APLL_WAR) &&
	     (CHSPEC_IS5G(pi->radio_chanspec))) ||
	    (((pi->sh->boardflags2 & BFL2_GPLL_WAR) ||
	      (pi->sh->boardflags2 & BFL2_GPLL_WAR2)) &&
	     (CHSPEC_IS2G(pi->radio_chanspec)))) {
		nss1_data_weights = 0x00088888;
		ht_data_weights = 0x00088888;
		stbc_data_weights = 0x00088888;
	} else {
		nss1_data_weights = 0x88888888;
		ht_data_weights = 0x88888888;
		stbc_data_weights = 0x88888888;
	}
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CMPMETRICDATAWEIGHTTBL,
				 1, 1, 32, &nss1_data_weights);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CMPMETRICDATAWEIGHTTBL,
				 1, 2, 32, &ht_data_weights);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CMPMETRICDATAWEIGHTTBL,
				 1, 3, 32, &stbc_data_weights);

	if (!pi->edcrs_threshold_lock) {
		write_phy_reg(pi, 0x224, 0x3eb);
		write_phy_reg(pi, 0x225, 0x3eb);
		write_phy_reg(pi, 0x226, 0x341);
		write_phy_reg(pi, 0x227, 0x341);
		write_phy_reg(pi, 0x228, 0x42b);
		write_phy_reg(pi, 0x229, 0x42b);
		write_phy_reg(pi, 0x22a, 0x381);
		write_phy_reg(pi, 0x22b, 0x381);
		write_phy_reg(pi, 0x22c, 0x42b);
		write_phy_reg(pi, 0x22d, 0x42b);
		write_phy_reg(pi, 0x22e, 0x381);
		write_phy_reg(pi, 0x22f, 0x381);
	}

	if (pi->sh->boardflags2 & BFL2_SINGLEANT_CCK)
		wlapi_bmac_mhf(pi->sh->physhim, MHF4,
			       MHF4_BPHY_TXCORE0,
			       MHF4_BPHY_TXCORE0, BRCM_BAND_ALL);
}

static void wlc_phy_workarounds_nphy(struct brcms_phy *pi)
{
	if (CHSPEC_IS5G(pi->radio_chanspec))
		wlc_phy_classifier_nphy(pi, NPHY_ClassifierCtrl_cck_en, 0);
	else
		wlc_phy_classifier_nphy(pi, NPHY_ClassifierCtrl_cck_en, 1);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	or_phy_reg(pi, 0xb1, NPHY_IQFlip_ADC1 | NPHY_IQFlip_ADC2);

	wlc_phy_workarounds_nphy_rev3(pi);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static void wlc_phy_extpa_set_tx_digi_filts_nphy(struct brcms_phy *pi)
{
	int j, type = 2;
	u16 addr_offset = 0x2c5;

	for (j = 0; j < NPHY_NUM_DIG_FILT_COEFFS; j++)
		write_phy_reg(pi, addr_offset + j,
			      NPHY_IPA_REV4_txdigi_filtcoeffs[type][j]);
}

static void wlc_phy_clip_det_nphy(struct brcms_phy *pi, u8 write, u16 *vals)
{
	if (write == 0) {
		vals[0] = read_phy_reg(pi, 0x2c);
		vals[1] = read_phy_reg(pi, 0x42);
	} else {
		write_phy_reg(pi, 0x2c, vals[0]);
		write_phy_reg(pi, 0x42, vals[1]);
	}
}

static void wlc_phy_ipa_internal_tssi_setup_nphy(struct brcms_phy *pi)
{
	u8 core;

	WRITE_RADIO_SYN(pi, RADIO_2056, RESERVED_ADDR31,
			(CHSPEC_IS2G(pi->radio_chanspec)) ? 0x128 :
			0x80);
	WRITE_RADIO_SYN(pi, RADIO_2056, RESERVED_ADDR30, 0x0);
	WRITE_RADIO_SYN(pi, RADIO_2056, GPIO_MASTER1, 0x29);

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, IQCAL_VCM_HG,
				 0x0);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, IQCAL_IDAC,
				 0x0);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, TSSI_VCM,
				 0x3);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, TX_AMP_DET,
				 0x0);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, TSSI_MISC1,
				 0x8);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, TSSI_MISC2,
				 0x0);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, TSSI_MISC3,
				 0x0);

		if (CHSPEC_IS2G(pi->radio_chanspec)) {
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TX_SSI_MASTER, 0x5);

			if (pi->pubpi.radiorev != 5)
				WRITE_RADIO_REG2(pi, RADIO_2056, TX,
						 core, TSSIA, 0x0);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX,
					 core, TSSIG, 0x31);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TX_SSI_MUX, 0xe);
		} else {
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TX_SSI_MASTER, 0x9);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TSSIA, 0x31);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TSSIG, 0x0);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TX_SSI_MUX, 0xc);
		}
	}
}

static void
wlc_phy_rfctrl_override_nphy(struct brcms_phy *pi, u16 field, u16 value,
			     u8 core_mask, u8 off)
{
	u8 core_num;
	u16 addr = 0, en_addr = 0, val_addr = 0, en_mask =
		0, val_mask = 0;
	u8 val_shift = 0;

	en_mask = field;
	for (core_num = 0; core_num < 2; core_num++) {
		switch (field) {
		case (0x1 << 1):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 0);
			val_shift = 0;
			break;
		case (0x1 << 2):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 1);
			val_shift = 1;
			break;
		case (0x1 << 3):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 2);
			val_shift = 2;
			break;
		case (0x1 << 4):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 4);
			val_shift = 4;
			break;
		case (0x1 << 5):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 5);
			val_shift = 5;
			break;
		case (0x1 << 6):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 6);
			val_shift = 6;
			break;
		case (0x1 << 7):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x1 << 7);
			val_shift = 7;
			break;
		case (0x1 << 8):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x7 << 8);
			val_shift = 8;
			break;
		case (0x1 << 11):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7a : 0x7d;
			val_mask = (0x7 << 13);
			val_shift = 13;
			break;

		case (0x1 << 9):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0xf8 : 0xfa;
			val_mask = (0x7 << 0);
			val_shift = 0;
			break;

		case (0x1 << 10):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0xf8 : 0xfa;
			val_mask = (0x7 << 4);
			val_shift = 4;
			break;

		case (0x1 << 12):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7b : 0x7e;
			val_mask = (0xffff << 0);
			val_shift = 0;
			break;
		case (0x1 << 13):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0x7c : 0x7f;
			val_mask = (0xffff << 0);
			val_shift = 0;
			break;
		case (0x1 << 14):
			en_addr = (core_num == 0) ? 0xe7 : 0xec;
			val_addr = (core_num == 0) ? 0xf9 : 0xfb;
			val_mask = (0x3 << 6);
			val_shift = 6;
			break;
		case (0x1 << 0):
			en_addr = (core_num == 0) ? 0xe5 : 0xe6;
			val_addr = (core_num == 0) ? 0xf9 : 0xfb;
			val_mask = (0x1 << 15);
			val_shift = 15;
			break;
		default:
			addr = 0xffff;
			break;
		}

		if (off) {
			and_phy_reg(pi, en_addr, ~en_mask);
			and_phy_reg(pi, val_addr, ~val_mask);
		} else {
			if ((core_mask == 0)
			    || (core_mask & (1 << core_num))) {
				or_phy_reg(pi, en_addr, en_mask);

				if (addr != 0xffff)
					mod_phy_reg(pi, val_addr,
						    val_mask,
						    (value <<
						     val_shift));
			}
		}
	}
}

static void wlc_phy_txpwrctrl_idle_tssi_nphy(struct brcms_phy *pi)
{
	s32 rssi_buf[4];
	s32 int_val;

	if (SCAN_RM_IN_PROGRESS(pi) || PLT_INPROG_PHY(pi) || PHY_MUTED(pi))

		return;

	if (PHY_IPA(pi))
		wlc_phy_ipa_internal_tssi_setup_nphy(pi);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 13), 0, 3, 0);

	wlc_phy_stopplayback_nphy(pi);

	wlc_phy_tx_tone_nphy(pi, 4000, 0, 0, 0, false);

	udelay(20);
	int_val =
		wlc_phy_poll_rssi_nphy(pi, (u8) NPHY_RSSI_SEL_TSSI_2G, rssi_buf,
				       1);
	wlc_phy_stopplayback_nphy(pi);
	wlc_phy_rssisel_nphy(pi, RADIO_MIMO_CORESEL_OFF, 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 13), 0, 3, 1);

	pi->nphy_pwrctrl_info[PHY_CORE_0].idle_tssi_2g =
		(u8) ((int_val >> 24) & 0xff);
	pi->nphy_pwrctrl_info[PHY_CORE_0].idle_tssi_5g =
		(u8) ((int_val >> 24) & 0xff);

	pi->nphy_pwrctrl_info[PHY_CORE_1].idle_tssi_2g =
		(u8) ((int_val >> 8) & 0xff);
	pi->nphy_pwrctrl_info[PHY_CORE_1].idle_tssi_5g =
		(u8) ((int_val >> 8) & 0xff);
}

static void wlc_phy_txpwr_limit_to_tbl_nphy(struct brcms_phy *pi)
{
	u8 idx, idx2, i, delta_ind;

	for (idx = TXP_FIRST_CCK; idx <= TXP_LAST_CCK; idx++)
		pi->adj_pwr_tbl_nphy[idx] = pi->tx_power_offset[idx];

	for (i = 0; i < 4; i++) {
		idx2 = 0;

		delta_ind = 0;

		switch (i) {
		case 0:

			if (CHSPEC_IS40(pi->radio_chanspec)
			    && NPHY_IS_SROM_REINTERPRET) {
				idx = TXP_FIRST_MCS_40_SISO;
			} else {
				idx = (CHSPEC_IS40(pi->radio_chanspec)) ?
				      TXP_FIRST_OFDM_40_SISO : TXP_FIRST_OFDM;
				delta_ind = 1;
			}
			break;

		case 1:

			idx = (CHSPEC_IS40(pi->radio_chanspec)) ?
			      TXP_FIRST_MCS_40_CDD : TXP_FIRST_MCS_20_CDD;
			break;

		case 2:

			idx = (CHSPEC_IS40(pi->radio_chanspec)) ?
			      TXP_FIRST_MCS_40_STBC : TXP_FIRST_MCS_20_STBC;
			break;

		case 3:

			idx = (CHSPEC_IS40(pi->radio_chanspec)) ?
			      TXP_FIRST_MCS_40_SDM : TXP_FIRST_MCS_20_SDM;
			break;
		}

		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		idx = idx + delta_ind;
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx++];

		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx++];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx++];

		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx++];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx++];

		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx++];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		idx = idx + 1 - delta_ind;
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];

		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
		pi->adj_pwr_tbl_nphy[4 + 4 * (idx2++) + i] =
			pi->tx_power_offset[idx];
	}
}

static void wlc_phy_txpwrctrl_pwr_setup_nphy(struct brcms_phy *pi)
{
	u32 idx;
	s16 a1[2], b0[2], b1[2];
	s8 target_pwr_qtrdbm[2];
	s32 num, den, pwr_est;
	u8 chan_freq_range;
	u8 idle_tssi[2];
	u32 tbl_id, tbl_len, tbl_offset;
	u32 regval[64];

	if (D11REV_IS(pi->sh->corerev, 11) || D11REV_IS(pi->sh->corerev, 12)) {
		wlapi_bmac_mctrl(pi->sh->physhim, MCTL_PHYLOCK, MCTL_PHYLOCK);
		(void)bcma_read32(pi->d11core, D11REGOFFS(maccontrol));
		udelay(1);
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	or_phy_reg(pi, 0x122, (0x1 << 0));

	and_phy_reg(pi, 0x1e7, 0x7fff);

	if (D11REV_IS(pi->sh->corerev, 11) || D11REV_IS(pi->sh->corerev, 12))
		wlapi_bmac_mctrl(pi->sh->physhim, MCTL_PHYLOCK, 0);

	if (pi->sh->sromrev < 4) {
		idle_tssi[0] = pi->nphy_pwrctrl_info[0].idle_tssi_2g;
		idle_tssi[1] = pi->nphy_pwrctrl_info[1].idle_tssi_2g;
		a1[0] = -424;
		a1[1] = -424;
		b0[0] = 5612;
		b0[1] = 5612;
		b1[1] = -1393;
		b1[0] = -1393;
	} else {
		chan_freq_range = wlc_phy_get_chan_freq_range_nphy(pi, 0);
		switch (chan_freq_range) {
		case WL_CHAN_FREQ_RANGE_2G:
			idle_tssi[0] = pi->nphy_pwrctrl_info[0].idle_tssi_2g;
			idle_tssi[1] = pi->nphy_pwrctrl_info[1].idle_tssi_2g;
			a1[0] = pi->nphy_pwrctrl_info[0].pwrdet_2g_a1;
			a1[1] = pi->nphy_pwrctrl_info[1].pwrdet_2g_a1;
			b0[0] = pi->nphy_pwrctrl_info[0].pwrdet_2g_b0;
			b0[1] = pi->nphy_pwrctrl_info[1].pwrdet_2g_b0;
			b1[0] = pi->nphy_pwrctrl_info[0].pwrdet_2g_b1;
			b1[1] = pi->nphy_pwrctrl_info[1].pwrdet_2g_b1;
			break;
		case WL_CHAN_FREQ_RANGE_5GL:
			idle_tssi[0] = pi->nphy_pwrctrl_info[0].idle_tssi_5g;
			idle_tssi[1] = pi->nphy_pwrctrl_info[1].idle_tssi_5g;
			a1[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gl_a1;
			a1[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gl_a1;
			b0[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gl_b0;
			b0[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gl_b0;
			b1[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gl_b1;
			b1[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gl_b1;
			break;
		case WL_CHAN_FREQ_RANGE_5GM:
			idle_tssi[0] = pi->nphy_pwrctrl_info[0].idle_tssi_5g;
			idle_tssi[1] = pi->nphy_pwrctrl_info[1].idle_tssi_5g;
			a1[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gm_a1;
			a1[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gm_a1;
			b0[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gm_b0;
			b0[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gm_b0;
			b1[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gm_b1;
			b1[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gm_b1;
			break;
		case WL_CHAN_FREQ_RANGE_5GH:
			idle_tssi[0] = pi->nphy_pwrctrl_info[0].idle_tssi_5g;
			idle_tssi[1] = pi->nphy_pwrctrl_info[1].idle_tssi_5g;
			a1[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gh_a1;
			a1[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gh_a1;
			b0[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gh_b0;
			b0[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gh_b0;
			b1[0] = pi->nphy_pwrctrl_info[0].pwrdet_5gh_b1;
			b1[1] = pi->nphy_pwrctrl_info[1].pwrdet_5gh_b1;
			break;
		default:
			idle_tssi[0] = pi->nphy_pwrctrl_info[0].idle_tssi_2g;
			idle_tssi[1] = pi->nphy_pwrctrl_info[1].idle_tssi_2g;
			a1[0] = -424;
			a1[1] = -424;
			b0[0] = 5612;
			b0[1] = 5612;
			b1[1] = -1393;
			b1[0] = -1393;
			break;
		}
	}

	/* use the provided transmit power */
	target_pwr_qtrdbm[0] = (s8) pi->tx_power_max;
	target_pwr_qtrdbm[1] = (s8) pi->tx_power_max;

	if (pi->srom_fem2g.tssipos)
		or_phy_reg(pi, 0x1e9, (0x1 << 14));

	if (PHY_IPA(pi)) {
		write_radio_reg(pi, RADIO_2056_TX_TX_SSI_MUX |
				RADIO_2056_TX0,
				(CHSPEC_IS5G
				 (pi->radio_chanspec)) ?
				 0xc : 0xe);
		write_radio_reg(pi,
				RADIO_2056_TX_TX_SSI_MUX |
				RADIO_2056_TX1,
				(CHSPEC_IS5G
				 (pi->radio_chanspec)) ?
				 0xc : 0xe);
	} else {
		write_radio_reg(pi, RADIO_2056_TX_TX_SSI_MUX |
				RADIO_2056_TX0, 0x11);
		write_radio_reg(pi, RADIO_2056_TX_TX_SSI_MUX |
				RADIO_2056_TX1, 0x11);
	}

	if (D11REV_IS(pi->sh->corerev, 11) || D11REV_IS(pi->sh->corerev, 12)) {
		wlapi_bmac_mctrl(pi->sh->physhim, MCTL_PHYLOCK, MCTL_PHYLOCK);
		(void)bcma_read32(pi->d11core, D11REGOFFS(maccontrol));
		udelay(1);
	}

	mod_phy_reg(pi, 0x1e7, (0x7f << 0),
		    (NPHY_TxPwrCtrlCmd_pwrIndex_init << 0));

	mod_phy_reg(pi, 0x222, (0xff << 0),
		    (NPHY_TxPwrCtrlCmd_pwrIndex_init << 0));

	if (D11REV_IS(pi->sh->corerev, 11) || D11REV_IS(pi->sh->corerev, 12))
		wlapi_bmac_mctrl(pi->sh->physhim, MCTL_PHYLOCK, 0);

	write_phy_reg(pi, 0x1e8, (0x3 << 8) | (240 << 0));

	write_phy_reg(pi, 0x1e9,
		      (1 << 15) | (idle_tssi[0] << 0) | (idle_tssi[1] << 8));

	write_phy_reg(pi, 0x1ea,
		      (target_pwr_qtrdbm[0] << 0) |
		      (target_pwr_qtrdbm[1] << 8));

	tbl_len = 64;
	tbl_offset = 0;
	for (tbl_id = NPHY_TBL_ID_CORE1TXPWRCTL;
	     tbl_id <= NPHY_TBL_ID_CORE2TXPWRCTL; tbl_id++) {
		for (idx = 0; idx < tbl_len; idx++) {
			num = 8 *
			      (16 * b0[tbl_id - 26] + b1[tbl_id - 26] * idx);
			den = 32768 + a1[tbl_id - 26] * idx;
			pwr_est = max(DIV_ROUND_CLOSEST(4 * num, den), -8);
			regval[idx] = (u32) pwr_est;
		}
		wlc_phy_table_write_nphy(pi, tbl_id, tbl_len, tbl_offset, 32,
					 regval);
	}

	wlc_phy_txpwr_limit_to_tbl_nphy(pi);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CORE1TXPWRCTL, 84, 64, 8,
				 pi->adj_pwr_tbl_nphy);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CORE2TXPWRCTL, 84, 64, 8,
				 pi->adj_pwr_tbl_nphy);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static u32 *wlc_phy_get_ipa_gaintbl_nphy(struct brcms_phy *pi)
{
	u32 *tx_pwrctrl_tbl = NULL;

	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		tx_pwrctrl_tbl = nphy_tpc_txgain_ipa_rev6;
		if (pi->sh->chip == BCMA_CHIP_ID_BCM47162)
			tx_pwrctrl_tbl = nphy_tpc_txgain_ipa_rev5;
	} else {
		tx_pwrctrl_tbl = nphy_tpc_txgain_ipa_5g;
	}

	return tx_pwrctrl_tbl;
}

static void wlc_phy_restore_rssical_nphy(struct brcms_phy *pi)
{
	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		if (pi->nphy_rssical_chanspec_2G == 0)
			return;

		mod_radio_reg(pi,
			      RADIO_2056_RX_RSSI_MISC | RADIO_2056_RX0,
			      RADIO_2056_VCM_MASK,
			      pi->rssical_cache.
			      rssical_radio_regs_2G[0]);
		mod_radio_reg(pi,
			      RADIO_2056_RX_RSSI_MISC | RADIO_2056_RX1,
			      RADIO_2056_VCM_MASK,
			      pi->rssical_cache.
			      rssical_radio_regs_2G[1]);

		write_phy_reg(pi, 0x1a6,
			      pi->rssical_cache.rssical_phyregs_2G[0]);
		write_phy_reg(pi, 0x1ac,
			      pi->rssical_cache.rssical_phyregs_2G[1]);
		write_phy_reg(pi, 0x1b2,
			      pi->rssical_cache.rssical_phyregs_2G[2]);
		write_phy_reg(pi, 0x1b8,
			      pi->rssical_cache.rssical_phyregs_2G[3]);
		write_phy_reg(pi, 0x1a4,
			      pi->rssical_cache.rssical_phyregs_2G[4]);
		write_phy_reg(pi, 0x1aa,
			      pi->rssical_cache.rssical_phyregs_2G[5]);
		write_phy_reg(pi, 0x1b0,
			      pi->rssical_cache.rssical_phyregs_2G[6]);
		write_phy_reg(pi, 0x1b6,
			      pi->rssical_cache.rssical_phyregs_2G[7]);
		write_phy_reg(pi, 0x1a5,
			      pi->rssical_cache.rssical_phyregs_2G[8]);
		write_phy_reg(pi, 0x1ab,
			      pi->rssical_cache.rssical_phyregs_2G[9]);
		write_phy_reg(pi, 0x1b1,
			      pi->rssical_cache.rssical_phyregs_2G[10]);
		write_phy_reg(pi, 0x1b7,
			      pi->rssical_cache.rssical_phyregs_2G[11]);
	} else {
		if (pi->nphy_rssical_chanspec_5G == 0)
			return;

		mod_radio_reg(pi,
			      RADIO_2056_RX_RSSI_MISC | RADIO_2056_RX0,
			      RADIO_2056_VCM_MASK,
			      pi->rssical_cache.
			      rssical_radio_regs_5G[0]);
		mod_radio_reg(pi,
			      RADIO_2056_RX_RSSI_MISC | RADIO_2056_RX1,
			      RADIO_2056_VCM_MASK,
			      pi->rssical_cache.
			      rssical_radio_regs_5G[1]);

		write_phy_reg(pi, 0x1a6,
			      pi->rssical_cache.rssical_phyregs_5G[0]);
		write_phy_reg(pi, 0x1ac,
			      pi->rssical_cache.rssical_phyregs_5G[1]);
		write_phy_reg(pi, 0x1b2,
			      pi->rssical_cache.rssical_phyregs_5G[2]);
		write_phy_reg(pi, 0x1b8,
			      pi->rssical_cache.rssical_phyregs_5G[3]);
		write_phy_reg(pi, 0x1a4,
			      pi->rssical_cache.rssical_phyregs_5G[4]);
		write_phy_reg(pi, 0x1aa,
			      pi->rssical_cache.rssical_phyregs_5G[5]);
		write_phy_reg(pi, 0x1b0,
			      pi->rssical_cache.rssical_phyregs_5G[6]);
		write_phy_reg(pi, 0x1b6,
			      pi->rssical_cache.rssical_phyregs_5G[7]);
		write_phy_reg(pi, 0x1a5,
			      pi->rssical_cache.rssical_phyregs_5G[8]);
		write_phy_reg(pi, 0x1ab,
			      pi->rssical_cache.rssical_phyregs_5G[9]);
		write_phy_reg(pi, 0x1b1,
			      pi->rssical_cache.rssical_phyregs_5G[10]);
		write_phy_reg(pi, 0x1b7,
			      pi->rssical_cache.rssical_phyregs_5G[11]);
	}
}

static void wlc_phy_internal_cal_txgain_nphy(struct brcms_phy *pi)
{
	u16 txcal_gain[2];

	pi->nphy_txcal_pwr_idx[0] = pi->nphy_cal_orig_pwr_idx[0];
	pi->nphy_txcal_pwr_idx[1] = pi->nphy_cal_orig_pwr_idx[0];
	wlc_phy_txpwr_index_nphy(pi, 1, pi->nphy_cal_orig_pwr_idx[0], true);
	wlc_phy_txpwr_index_nphy(pi, 2, pi->nphy_cal_orig_pwr_idx[1], true);

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16,
				txcal_gain);

	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		txcal_gain[0] = (txcal_gain[0] & 0xF000) | 0x0F40;
		txcal_gain[1] = (txcal_gain[1] & 0xF000) | 0x0F40;
	} else {
		txcal_gain[0] = (txcal_gain[0] & 0xF000) | 0x0F60;
		txcal_gain[1] = (txcal_gain[1] & 0xF000) | 0x0F60;
	}

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16,
				 txcal_gain);
}

static void wlc_phy_precal_txgain_nphy(struct brcms_phy *pi)
{
	bool save_bbmult = false;

	if (pi->use_int_tx_iqlo_cal_nphy) {
		if (PHY_IPA(pi)) {
			if (CHSPEC_IS2G(pi->radio_chanspec))
				wlc_phy_cal_txgainctrl_nphy(pi, 12,
							    false);
			else
				wlc_phy_cal_txgainctrl_nphy(pi, 14,
							    false);
		} else {
			wlc_phy_internal_cal_txgain_nphy(pi);
			save_bbmult = true;
		}
	} else {
		wlc_phy_cal_txgainctrl_nphy(pi, 10, false);
	}

	if (save_bbmult)
		wlc_phy_table_read_nphy(pi, 15, 1, 87, 16,
					&pi->nphy_txcal_bbmult);
}

static void
wlc_phy_rfctrlintc_override_nphy(struct brcms_phy *pi, u8 field, u16 value,
				 u8 core_code)
{
	u16 mask;
	u16 val;
	u8 core;

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		if (core_code == RADIO_MIMO_CORESEL_CORE1
		    && core == PHY_CORE_1)
			continue;
		else if (core_code == RADIO_MIMO_CORESEL_CORE2
			 && core == PHY_CORE_0)
			continue;

		mask = (0x1 << 10);
		val = 1 << 10;
		mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x91 :
			    0x92, mask, val);

		if (field == NPHY_RfctrlIntc_override_OFF) {
			write_phy_reg(pi, (core == PHY_CORE_0) ? 0x91 :
				      0x92, 0);

			wlc_phy_force_rfseq_nphy(pi,
						 NPHY_RFSEQ_RESET2RX);
		} else if (field == NPHY_RfctrlIntc_override_TRSW) {
			mask = (0x1 << 6) |
			       (0x1 << 7) |
			       (0x1 << 8) | (0x1 << 9);
			val = value << 6;
			mod_phy_reg(pi,
				    (core ==
				     PHY_CORE_0) ? 0x91 : 0x92,
				    mask, val);

			mask = (0x1 << 0);
			val = 1 << 0;
			mod_phy_reg(pi,
				    (core ==
				     PHY_CORE_0) ? 0xe7 : 0xec,
				    mask, val);

			mask = (core == PHY_CORE_0) ?
			       (0x1 << 0) : (0x1 << 1);
			val = 1 << ((core == PHY_CORE_0) ?
				    0 : 1);
			mod_phy_reg(pi, 0x78, mask, val);

			SPINWAIT(((read_phy_reg(pi, 0x78) & val)
				  != 0), 10000);
			if (WARN(read_phy_reg(pi, 0x78) & val,
				 "HW error: override failed"))
				return;

			mask = (0x1 << 0);
			val = 0 << 0;
			mod_phy_reg(pi,
				    (core ==
				     PHY_CORE_0) ? 0xe7 : 0xec,
				    mask, val);
		} else if (field == NPHY_RfctrlIntc_override_PA) {
			if (CHSPEC_IS5G(pi->radio_chanspec)) {
				mask = (0x1 << 5);
				val = value << 5;
			} else {
				mask = (0x1 << 4);
				val = value << 4;
			}
			mod_phy_reg(pi,
				    (core ==
				     PHY_CORE_0) ? 0x91 : 0x92,
				    mask, val);
		} else if (field ==
			   NPHY_RfctrlIntc_override_EXT_LNA_PU) {
			if (CHSPEC_IS5G(pi->radio_chanspec)) {
				mask = (0x1 << 0);
				val = value << 0;
			} else {
				mask = (0x1 << 2);
				val = value << 2;
			}
			mod_phy_reg(pi,
				    (core ==
				     PHY_CORE_0) ? 0x91 : 0x92,
				    mask, val);
		} else if (field ==
			   NPHY_RfctrlIntc_override_EXT_LNA_GAIN) {
			if (CHSPEC_IS5G(pi->radio_chanspec)) {
				mask = (0x1 << 1);
				val = value << 1;
			} else {
				mask = (0x1 << 3);
				val = value << 3;
			}
			mod_phy_reg(pi,
				    (core ==
				     PHY_CORE_0) ? 0x91 : 0x92,
				    mask, val);
		}
	}
}

void
wlc_phy_cal_txgainctrl_nphy(struct brcms_phy *pi, s32 dBm_targetpower,
			    bool debug)
{
	int gainctrl_loopidx;
	uint core;
	u16 m0m1, curr_m0m1;
	s32 delta_power;
	s32 txpwrindex;
	s32 qdBm_power[2];
	u16 orig_BBConfig;
	u16 phy_saveregs[4];
	u32 freq_test;
	u16 ampl_test = 250;
	uint stepsize;
	bool phyhang_avoid_state = false;

	stepsize = 1;

	if (CHSPEC_IS40(pi->radio_chanspec))
		freq_test = 5000;
	else
		freq_test = 2500;

	wlc_phy_txpwr_index_nphy(pi, 1, pi->nphy_cal_orig_pwr_idx[0], true);
	wlc_phy_txpwr_index_nphy(pi, 2, pi->nphy_cal_orig_pwr_idx[1], true);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	phyhang_avoid_state = pi->phyhang_avoid;
	pi->phyhang_avoid = false;

	phy_saveregs[0] = read_phy_reg(pi, 0x91);
	phy_saveregs[1] = read_phy_reg(pi, 0x92);
	phy_saveregs[2] = read_phy_reg(pi, 0xe7);
	phy_saveregs[3] = read_phy_reg(pi, 0xec);
	wlc_phy_rfctrlintc_override_nphy(pi, NPHY_RfctrlIntc_override_PA, 1,
					 RADIO_MIMO_CORESEL_CORE1 |
					 RADIO_MIMO_CORESEL_CORE2);

	if (!debug) {
		wlc_phy_rfctrlintc_override_nphy(pi,
						 NPHY_RfctrlIntc_override_TRSW,
						 0x2, RADIO_MIMO_CORESEL_CORE1);
		wlc_phy_rfctrlintc_override_nphy(pi,
						 NPHY_RfctrlIntc_override_TRSW,
						 0x8, RADIO_MIMO_CORESEL_CORE2);
	} else {
		wlc_phy_rfctrlintc_override_nphy(pi,
						 NPHY_RfctrlIntc_override_TRSW,
						 0x1, RADIO_MIMO_CORESEL_CORE1);
		wlc_phy_rfctrlintc_override_nphy(pi,
						 NPHY_RfctrlIntc_override_TRSW,
						 0x7, RADIO_MIMO_CORESEL_CORE2);
	}

	orig_BBConfig = read_phy_reg(pi, 0x01);
	mod_phy_reg(pi, 0x01, (0x1 << 15), 0);

	wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &m0m1);

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		txpwrindex = (s32) pi->nphy_cal_orig_pwr_idx[core];

		for (gainctrl_loopidx = 0; gainctrl_loopidx < 2;
		     gainctrl_loopidx++) {
			wlc_phy_tx_tone_nphy(pi, freq_test, ampl_test, 0, 0,
					     false);

			if (core == PHY_CORE_0)
				curr_m0m1 = m0m1 & 0xff00;
			else
				curr_m0m1 = m0m1 & 0x00ff;

			wlc_phy_table_write_nphy(pi, 15, 1, 87, 16, &curr_m0m1);
			wlc_phy_table_write_nphy(pi, 15, 1, 95, 16, &curr_m0m1);

			udelay(50);

			wlc_phy_est_tonepwr_nphy(pi, qdBm_power,
						 NPHY_CAL_TSSISAMPS);

			pi->nphy_bb_mult_save = 0;
			wlc_phy_stopplayback_nphy(pi);

			delta_power = (dBm_targetpower * 4) - qdBm_power[core];

			txpwrindex -= stepsize * delta_power;
			if (txpwrindex < 0)
				txpwrindex = 0;
			else if (txpwrindex > 127)
				txpwrindex = 127;

			if (CHSPEC_IS5G(pi->radio_chanspec)) {
			} else {
				if (NREV_GE(pi->pubpi.phy_rev, 5) &&
				    (pi->srom_fem2g.extpagain == 3)) {
					if (txpwrindex < 50)
						txpwrindex = 50;
				}
			}

			wlc_phy_txpwr_index_nphy(pi, (1 << core),
						 (u8) txpwrindex, true);
		}

		pi->nphy_txcal_pwr_idx[core] = (u8) txpwrindex;

		if (debug) {
			u16 radio_gain;
			u16 dbg_m0m1;

			wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &dbg_m0m1);

			wlc_phy_tx_tone_nphy(pi, freq_test, ampl_test, 0, 0,
					     false);

			wlc_phy_table_write_nphy(pi, 15, 1, 87, 16, &dbg_m0m1);
			wlc_phy_table_write_nphy(pi, 15, 1, 95, 16, &dbg_m0m1);

			udelay(100);

			wlc_phy_est_tonepwr_nphy(pi, qdBm_power,
						 NPHY_CAL_TSSISAMPS);

			wlc_phy_table_read_nphy(pi, 7, 1, (0x110 + core), 16,
						&radio_gain);

			mdelay(4000);
			pi->nphy_bb_mult_save = 0;
			wlc_phy_stopplayback_nphy(pi);
		}
	}

	wlc_phy_txpwr_index_nphy(pi, 1, pi->nphy_txcal_pwr_idx[0], true);
	wlc_phy_txpwr_index_nphy(pi, 2, pi->nphy_txcal_pwr_idx[1], true);

	wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &pi->nphy_txcal_bbmult);

	write_phy_reg(pi, 0x01, orig_BBConfig);

	write_phy_reg(pi, 0x91, phy_saveregs[0]);
	write_phy_reg(pi, 0x92, phy_saveregs[1]);
	write_phy_reg(pi, 0xe7, phy_saveregs[2]);
	write_phy_reg(pi, 0xec, phy_saveregs[3]);

	pi->phyhang_avoid = phyhang_avoid_state;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static void wlc_phy_savecal_nphy(struct brcms_phy *pi)
{
	void *tbl_ptr;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		wlc_phy_rx_iq_coeffs_nphy(pi, 0,
					  &pi->calibration_cache.
					  rxcal_coeffs_2G);

		pi->calibration_cache.txcal_radio_regs_2G[0] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_I |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_2G[1] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_Q |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_2G[2] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_I |
				       RADIO_2056_TX1);
		pi->calibration_cache.txcal_radio_regs_2G[3] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_Q |
				       RADIO_2056_TX1);

		pi->calibration_cache.txcal_radio_regs_2G[4] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_I |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_2G[5] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_Q |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_2G[6] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_I |
				       RADIO_2056_TX1);
		pi->calibration_cache.txcal_radio_regs_2G[7] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_Q |
				       RADIO_2056_TX1);

		pi->nphy_iqcal_chanspec_2G = pi->radio_chanspec;
		tbl_ptr = pi->calibration_cache.txcal_coeffs_2G;
	} else {
		wlc_phy_rx_iq_coeffs_nphy(pi, 0,
					  &pi->calibration_cache.
					  rxcal_coeffs_5G);

		pi->calibration_cache.txcal_radio_regs_5G[0] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_I |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_5G[1] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_Q |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_5G[2] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_I |
				       RADIO_2056_TX1);
		pi->calibration_cache.txcal_radio_regs_5G[3] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_FINE_Q |
				       RADIO_2056_TX1);

		pi->calibration_cache.txcal_radio_regs_5G[4] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_I |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_5G[5] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_Q |
				       RADIO_2056_TX0);
		pi->calibration_cache.txcal_radio_regs_5G[6] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_I |
				       RADIO_2056_TX1);
		pi->calibration_cache.txcal_radio_regs_5G[7] =
			read_radio_reg(pi,
				       RADIO_2056_TX_LOFT_COARSE_Q |
				       RADIO_2056_TX1);

		pi->nphy_iqcal_chanspec_5G = pi->radio_chanspec;
		tbl_ptr = pi->calibration_cache.txcal_coeffs_5G;
	}

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL, 8, 80, 16, tbl_ptr);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static void wlc_phy_restorecal_nphy(struct brcms_phy *pi)
{
	u16 *loft_comp;
	u16 txcal_coeffs_bphy[4];
	u16 *tbl_ptr;

	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		if (pi->nphy_iqcal_chanspec_2G == 0)
			return;

		tbl_ptr = pi->calibration_cache.txcal_coeffs_2G;
		loft_comp = &pi->calibration_cache.txcal_coeffs_2G[5];
	} else {
		if (pi->nphy_iqcal_chanspec_5G == 0)
			return;

		tbl_ptr = pi->calibration_cache.txcal_coeffs_5G;
		loft_comp = &pi->calibration_cache.txcal_coeffs_5G[5];
	}

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 4, 80, 16, tbl_ptr);

	txcal_coeffs_bphy[0] = tbl_ptr[0];
	txcal_coeffs_bphy[1] = tbl_ptr[1];
	txcal_coeffs_bphy[2] = tbl_ptr[2];
	txcal_coeffs_bphy[3] = tbl_ptr[3];

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 4, 88, 16,
				 txcal_coeffs_bphy);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 2, 85, 16, loft_comp);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 2, 93, 16, loft_comp);

	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_I |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_2G[0]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_Q |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_2G[1]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_I |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_2G[2]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_Q |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_2G[3]);

		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_I |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_2G[4]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_Q |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_2G[5]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_I |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_2G[6]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_Q |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_2G[7]);

		wlc_phy_rx_iq_coeffs_nphy(pi, 1,
					  &pi->calibration_cache.
					  rxcal_coeffs_2G);
	} else {
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_I |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_5G[0]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_Q |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_5G[1]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_I |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_5G[2]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_FINE_Q |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_5G[3]);

		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_I |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_5G[4]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_Q |
				RADIO_2056_TX0,
				pi->calibration_cache.
				txcal_radio_regs_5G[5]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_I |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_5G[6]);
		write_radio_reg(pi,
				RADIO_2056_TX_LOFT_COARSE_Q |
				RADIO_2056_TX1,
				pi->calibration_cache.
				txcal_radio_regs_5G[7]);

		wlc_phy_rx_iq_coeffs_nphy(pi, 1,
					  &pi->calibration_cache.
					  rxcal_coeffs_5G);
	}
}

static void wlc_phy_txpwrctrl_coeff_setup_nphy(struct brcms_phy *pi)
{
	u32 idx;
	u16 iqloCalbuf[7];
	u32 iqcomp, locomp, curr_locomp;
	s8 locomp_i, locomp_q;
	s8 curr_locomp_i, curr_locomp_q;
	u32 tbl_id, tbl_len, tbl_offset;
	u32 regval[128];

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	wlc_phy_table_read_nphy(pi, 15, 7, 80, 16, iqloCalbuf);

	tbl_len = 128;
	tbl_offset = 320;
	for (tbl_id = NPHY_TBL_ID_CORE1TXPWRCTL;
	     tbl_id <= NPHY_TBL_ID_CORE2TXPWRCTL; tbl_id++) {
		iqcomp =
			(tbl_id ==
			 26) ? (((u32) (iqloCalbuf[0] & 0x3ff)) << 10) |
			(iqloCalbuf[1] & 0x3ff)
			: (((u32) (iqloCalbuf[2] & 0x3ff)) << 10) |
			(iqloCalbuf[3] & 0x3ff);

		for (idx = 0; idx < tbl_len; idx++)
			regval[idx] = iqcomp;
		wlc_phy_table_write_nphy(pi, tbl_id, tbl_len, tbl_offset, 32,
					 regval);
	}

	tbl_offset = 448;
	for (tbl_id = NPHY_TBL_ID_CORE1TXPWRCTL;
	     tbl_id <= NPHY_TBL_ID_CORE2TXPWRCTL; tbl_id++) {
		locomp =
			(u32) ((tbl_id == 26) ? iqloCalbuf[5] : iqloCalbuf[6]);
		locomp_i = (s8) ((locomp >> 8) & 0xff);
		locomp_q = (s8) ((locomp) & 0xff);
		for (idx = 0; idx < tbl_len; idx++) {
			curr_locomp_i = locomp_i;
			curr_locomp_q = locomp_q;
			curr_locomp = (u32) ((curr_locomp_i & 0xff) << 8);
			curr_locomp |= (u32) (curr_locomp_q & 0xff);
			regval[idx] = curr_locomp;
		}
		wlc_phy_table_write_nphy(pi, tbl_id, tbl_len, tbl_offset, 32,
					 regval);
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static void wlc_phy_txlpfbw_nphy(struct brcms_phy *pi)
{
	u8 tx_lpf_bw = 0;

	if (CHSPEC_IS40(pi->radio_chanspec))
		tx_lpf_bw = 3;
	else
		tx_lpf_bw = 1;

	if (PHY_IPA(pi)) {
		if (CHSPEC_IS40(pi->radio_chanspec))
			tx_lpf_bw = 5;
		else
			tx_lpf_bw = 4;
	}

	write_phy_reg(pi, 0xe8,
		      (tx_lpf_bw << 0) |
		      (tx_lpf_bw << 3) |
		      (tx_lpf_bw << 6) | (tx_lpf_bw << 9));

	if (PHY_IPA(pi)) {
		if (CHSPEC_IS40(pi->radio_chanspec))
			tx_lpf_bw = 4;
		else
			tx_lpf_bw = 1;

		write_phy_reg(pi, 0xe9,
			      (tx_lpf_bw << 0) |
			      (tx_lpf_bw << 3) |
			      (tx_lpf_bw << 6) | (tx_lpf_bw << 9));
	}
}

static void
wlc_phy_adjust_rx_analpfbw_nphy(struct brcms_phy *pi, u16 reduction_factr)
{
	if ((CHSPEC_CHANNEL(pi->radio_chanspec) == 11) &&
	    CHSPEC_IS40(pi->radio_chanspec)) {
		if (!pi->nphy_anarxlpf_adjusted) {
			write_radio_reg(pi,
					(RADIO_2056_RX_RXLPF_RCCAL_LPC |
					 RADIO_2056_RX0),
					((pi->nphy_rccal_value +
					  reduction_factr) | 0x80));

			pi->nphy_anarxlpf_adjusted = true;
		}
	} else {
		if (pi->nphy_anarxlpf_adjusted) {
			write_radio_reg(pi,
					(RADIO_2056_RX_RXLPF_RCCAL_LPC |
					 RADIO_2056_RX0),
					(pi->nphy_rccal_value | 0x80));

			pi->nphy_anarxlpf_adjusted = false;
		}
	}
}

static void
wlc_phy_adjust_min_noisevar_nphy(struct brcms_phy *pi, int ntones,
				 int *tone_id_buf, u32 *noise_var_buf)
{
	int i;
	u32 offset;
	int tone_id;
	int tbllen =
		CHSPEC_IS40(pi->radio_chanspec) ?
		NPHY_NOISEVAR_TBLLEN40 : NPHY_NOISEVAR_TBLLEN20;

	if (pi->nphy_noisevars_adjusted) {
		for (i = 0; i < pi->nphy_saved_noisevars.bufcount; i++) {
			tone_id = pi->nphy_saved_noisevars.tone_id[i];
			offset = (tone_id >= 0) ?
				 ((tone_id *
				   2) + 1) : (tbllen + (tone_id * 2) + 1);
			wlc_phy_table_write_nphy(
				pi, NPHY_TBL_ID_NOISEVAR, 1,
				offset, 32,
				&pi->nphy_saved_noisevars.min_noise_vars[i]);
		}

		pi->nphy_saved_noisevars.bufcount = 0;
		pi->nphy_noisevars_adjusted = false;
	}

	if ((noise_var_buf != NULL) && (tone_id_buf != NULL)) {
		pi->nphy_saved_noisevars.bufcount = 0;

		for (i = 0; i < ntones; i++) {
			tone_id = tone_id_buf[i];
			offset = (tone_id >= 0) ?
				 ((tone_id * 2) + 1) :
				 (tbllen + (tone_id * 2) + 1);
			pi->nphy_saved_noisevars.tone_id[i] = tone_id;
			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_NOISEVAR, 1,
						offset, 32,
						&pi->nphy_saved_noisevars.
						min_noise_vars[i]);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_NOISEVAR, 1,
						 offset, 32, &noise_var_buf[i]);
			pi->nphy_saved_noisevars.bufcount++;
		}

		pi->nphy_noisevars_adjusted = true;
	}
}

static void wlc_phy_adjust_crsminpwr_nphy(struct brcms_phy *pi, u8 minpwr)
{
	u16 regval;

	if ((CHSPEC_CHANNEL(pi->radio_chanspec) == 11) &&
	    CHSPEC_IS40(pi->radio_chanspec)) {
		if (!pi->nphy_crsminpwr_adjusted) {
			regval = read_phy_reg(pi, 0x27d);
			pi->nphy_crsminpwr[0] = regval & 0xff;
			regval &= 0xff00;
			regval |= (u16) minpwr;
			write_phy_reg(pi, 0x27d, regval);

			regval = read_phy_reg(pi, 0x280);
			pi->nphy_crsminpwr[1] = regval & 0xff;
			regval &= 0xff00;
			regval |= (u16) minpwr;
			write_phy_reg(pi, 0x280, regval);

			regval = read_phy_reg(pi, 0x283);
			pi->nphy_crsminpwr[2] = regval & 0xff;
			regval &= 0xff00;
			regval |= (u16) minpwr;
			write_phy_reg(pi, 0x283, regval);

			pi->nphy_crsminpwr_adjusted = true;
		}
	} else {
		if (pi->nphy_crsminpwr_adjusted) {
			regval = read_phy_reg(pi, 0x27d);
			regval &= 0xff00;
			regval |= pi->nphy_crsminpwr[0];
			write_phy_reg(pi, 0x27d, regval);

			regval = read_phy_reg(pi, 0x280);
			regval &= 0xff00;
			regval |= pi->nphy_crsminpwr[1];
			write_phy_reg(pi, 0x280, regval);

			regval = read_phy_reg(pi, 0x283);
			regval &= 0xff00;
			regval |= pi->nphy_crsminpwr[2];
			write_phy_reg(pi, 0x283, regval);

			pi->nphy_crsminpwr_adjusted = false;
		}
	}
}

static void wlc_phy_spurwar_nphy(struct brcms_phy *pi)
{
	u16 cur_channel = 0;
	int nphy_adj_tone_id_buf[] = { 57, 58 };
	u32 nphy_adj_noise_var_buf[] = { 0x3ff, 0x3ff };
	bool isAdjustNoiseVar = false;
	uint numTonesAdjust = 0;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	cur_channel = CHSPEC_CHANNEL(pi->radio_chanspec);

	if (pi->nphy_gband_spurwar_en) {
		wlc_phy_adjust_rx_analpfbw_nphy(
			pi,
			NPHY_ANARXLPFBW_REDUCTIONFACT);

		if (CHSPEC_IS2G(pi->radio_chanspec)) {
			if ((cur_channel == 11)
			    && CHSPEC_IS40(pi->radio_chanspec))
				wlc_phy_adjust_min_noisevar_nphy(
					pi, 2,
					nphy_adj_tone_id_buf,
					nphy_adj_noise_var_buf);
			else
				wlc_phy_adjust_min_noisevar_nphy(pi, 0,
								 NULL,
								 NULL);
		}

		wlc_phy_adjust_crsminpwr_nphy(pi,
					     NPHY_ADJUSTED_MINCRSPOWER);
	}

	if ((pi->nphy_gband_spurwar2_en)
	    && CHSPEC_IS2G(pi->radio_chanspec)) {
		if (CHSPEC_IS40(pi->radio_chanspec)) {
			switch (cur_channel) {
			case 3:
				nphy_adj_tone_id_buf[0] = 57;
				nphy_adj_tone_id_buf[1] = 58;
				nphy_adj_noise_var_buf[0] = 0x22f;
				nphy_adj_noise_var_buf[1] = 0x25f;
				isAdjustNoiseVar = true;
				break;
			case 4:
				nphy_adj_tone_id_buf[0] = 41;
				nphy_adj_tone_id_buf[1] = 42;
				nphy_adj_noise_var_buf[0] = 0x22f;
				nphy_adj_noise_var_buf[1] = 0x25f;
				isAdjustNoiseVar = true;
				break;
			case 5:
				nphy_adj_tone_id_buf[0] = 25;
				nphy_adj_tone_id_buf[1] = 26;
				nphy_adj_noise_var_buf[0] = 0x24f;
				nphy_adj_noise_var_buf[1] = 0x25f;
				isAdjustNoiseVar = true;
				break;
			case 6:
				nphy_adj_tone_id_buf[0] = 9;
				nphy_adj_tone_id_buf[1] = 10;
				nphy_adj_noise_var_buf[0] = 0x22f;
				nphy_adj_noise_var_buf[1] = 0x24f;
				isAdjustNoiseVar = true;
				break;
			case 7:
				nphy_adj_tone_id_buf[0] = 121;
				nphy_adj_tone_id_buf[1] = 122;
				nphy_adj_noise_var_buf[0] = 0x18f;
				nphy_adj_noise_var_buf[1] = 0x24f;
				isAdjustNoiseVar = true;
				break;
			case 8:
				nphy_adj_tone_id_buf[0] = 105;
				nphy_adj_tone_id_buf[1] = 106;
				nphy_adj_noise_var_buf[0] = 0x22f;
				nphy_adj_noise_var_buf[1] = 0x25f;
				isAdjustNoiseVar = true;
				break;
			case 9:
				nphy_adj_tone_id_buf[0] = 89;
				nphy_adj_tone_id_buf[1] = 90;
				nphy_adj_noise_var_buf[0] = 0x22f;
				nphy_adj_noise_var_buf[1] = 0x24f;
				isAdjustNoiseVar = true;
				break;
			case 10:
				nphy_adj_tone_id_buf[0] = 73;
				nphy_adj_tone_id_buf[1] = 74;
				nphy_adj_noise_var_buf[0] = 0x22f;
				nphy_adj_noise_var_buf[1] = 0x24f;
				isAdjustNoiseVar = true;
				break;
			default:
				isAdjustNoiseVar = false;
				break;
			}
		}

		if (isAdjustNoiseVar) {
			numTonesAdjust = ARRAY_SIZE(nphy_adj_tone_id_buf);

			wlc_phy_adjust_min_noisevar_nphy(
				pi,
				numTonesAdjust,
				nphy_adj_tone_id_buf,
				nphy_adj_noise_var_buf);
		} else {
			wlc_phy_adjust_min_noisevar_nphy(pi, 0, NULL,
							 NULL);
		}
	}

	if ((pi->nphy_aband_spurwar_en) &&
	    (CHSPEC_IS5G(pi->radio_chanspec))) {
		switch (cur_channel) {
		case 54:
			nphy_adj_tone_id_buf[0] = 32;
			nphy_adj_noise_var_buf[0] = 0x25f;
			break;
		case 38:
		case 102:
		case 118:
			if ((pi->sh->chip == BCMA_CHIP_ID_BCM4716) &&
			    (pi->sh->chippkg == BCMA_PKG_ID_BCM4717)) {
				nphy_adj_tone_id_buf[0] = 32;
				nphy_adj_noise_var_buf[0] = 0x21f;
			} else {
				nphy_adj_tone_id_buf[0] = 0;
				nphy_adj_noise_var_buf[0] = 0x0;
			}
			break;
		case 134:
			nphy_adj_tone_id_buf[0] = 32;
			nphy_adj_noise_var_buf[0] = 0x21f;
			break;
		case 151:
			nphy_adj_tone_id_buf[0] = 16;
			nphy_adj_noise_var_buf[0] = 0x23f;
			break;
		case 153:
		case 161:
			nphy_adj_tone_id_buf[0] = 48;
			nphy_adj_noise_var_buf[0] = 0x23f;
			break;
		default:
			nphy_adj_tone_id_buf[0] = 0;
			nphy_adj_noise_var_buf[0] = 0x0;
			break;
		}

		if (nphy_adj_tone_id_buf[0]
		    && nphy_adj_noise_var_buf[0])
			wlc_phy_adjust_min_noisevar_nphy(
				pi, 1,
				nphy_adj_tone_id_buf,
				nphy_adj_noise_var_buf);
		else
			wlc_phy_adjust_min_noisevar_nphy(pi, 0, NULL,
							 NULL);
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

void wlc_phy_init_nphy(struct brcms_phy *pi)
{
	u16 val;
	u16 clip1_ths[2];
	struct nphy_txgains target_gain;
	u8 tx_pwr_ctrl_state;
	bool do_nphy_cal = false;
	uint core;
	u32 d11_clk_ctl_st;
	bool do_rssi_cal = false;

	core = 0;

	if (!(pi->measure_hold & PHY_HOLD_FOR_SCAN))
		pi->measure_hold |= PHY_HOLD_FOR_NOT_ASSOC;

	if ((ISNPHY(pi)) && (NREV_GE(pi->pubpi.phy_rev, 5)) &&
	    ((pi->sh->chippkg == BCMA_PKG_ID_BCM4717) ||
	     (pi->sh->chippkg == BCMA_PKG_ID_BCM4718))) {
		if ((pi->sh->boardflags & BFL_EXTLNA) &&
		    (CHSPEC_IS2G(pi->radio_chanspec)))
			bcma_cc_set32(&pi->d11core->bus->drv_cc,
				      BCMA_CC_CHIPCTL, 0x40);
	}

	if ((!PHY_IPA(pi)) && (pi->sh->chip == BCMA_CHIP_ID_BCM5357))
		bcma_chipco_chipctl_maskset(&pi->d11core->bus->drv_cc, 1,
					    ~CCTRL5357_EXTPA, CCTRL5357_EXTPA);

	if ((pi->nphy_gband_spurwar2_en) && CHSPEC_IS2G(pi->radio_chanspec) &&
	    CHSPEC_IS40(pi->radio_chanspec)) {
		d11_clk_ctl_st = bcma_read32(pi->d11core,
					     D11REGOFFS(clk_ctl_st));
		bcma_mask32(pi->d11core, D11REGOFFS(clk_ctl_st),
			    ~(CCS_FORCEHT | CCS_HTAREQ));

		bcma_write32(pi->d11core, D11REGOFFS(clk_ctl_st),
			     d11_clk_ctl_st);
	}

	pi->use_int_tx_iqlo_cal_nphy =
		(PHY_IPA(pi) ||
		 (NREV_GE(pi->pubpi.phy_rev, 7) ||
		  (NREV_GE(pi->pubpi.phy_rev, 5)
		   && pi->sh->boardflags2 & BFL2_INTERNDET_TXIQCAL)));

	pi->internal_tx_iqlo_cal_tapoff_intpa_nphy = false;

	pi->nphy_deaf_count = 0;

	wlc_phy_tbl_init_nphy(pi);

	pi->nphy_crsminpwr_adjusted = false;
	pi->nphy_noisevars_adjusted = false;

	write_phy_reg(pi, 0xe7, 0);
	write_phy_reg(pi, 0xec, 0);
	write_phy_reg(pi, 0xe5, 0);
	write_phy_reg(pi, 0xe6, 0);

	write_phy_reg(pi, 0x91, 0);
	write_phy_reg(pi, 0x92, 0);

	and_phy_reg(pi, 0xa1, ~3);

	write_phy_reg(pi, 0x8f, 0);
	write_phy_reg(pi, 0xa5, 0);

	write_phy_reg(pi, 0x203, 32);
	write_phy_reg(pi, 0x201, 32);

	if (pi->sh->boardflags2 & BFL2_SKWRKFEM_BRD)
		write_phy_reg(pi, 0x20d, 160);
	else
		write_phy_reg(pi, 0x20d, 184);

	write_phy_reg(pi, 0x13a, 200);

	write_phy_reg(pi, 0x70, 80);

	write_phy_reg(pi, 0x1ff, 48);

	wlc_phy_update_mimoconfig_nphy(pi, pi->n_preamble_override);

	wlc_phy_stf_chain_upd_nphy(pi);

	if (PHY_IPA(pi)) {
		for (core = 0; core < pi->pubpi.phy_corenum; core++) {
			mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
				    0x29b, (0x1 << 0), (1) << 0);

			mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x298 :
				    0x29c, (0x1ff << 7),
				    (pi->nphy_papd_epsilon_offset[core]) << 7);
		}

		wlc_phy_ipa_set_tx_digi_filts_nphy(pi);
	} else {
		wlc_phy_extpa_set_tx_digi_filts_nphy(pi);
	}

	wlc_phy_workarounds_nphy(pi);

	wlapi_bmac_phyclk_fgc(pi->sh->physhim, ON);

	val = read_phy_reg(pi, 0x01);
	write_phy_reg(pi, 0x01, val | BBCFG_RESETCCA);
	write_phy_reg(pi, 0x01, val & (~BBCFG_RESETCCA));
	wlapi_bmac_phyclk_fgc(pi->sh->physhim, OFF);

	wlapi_bmac_macphyclk_set(pi->sh->physhim, ON);

	wlc_phy_pa_override_nphy(pi, OFF);
	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RX2TX);
	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RESET2RX);
	wlc_phy_pa_override_nphy(pi, ON);

	wlc_phy_classifier_nphy(pi, 0, 0);
	wlc_phy_clip_det_nphy(pi, 0, clip1_ths);

	if (CHSPEC_IS2G(pi->radio_chanspec))
		wlc_phy_bphy_init_nphy(pi);

	tx_pwr_ctrl_state = pi->nphy_txpwrctrl;
	wlc_phy_txpwrctrl_enable_nphy(pi, PHY_TPC_HW_OFF);

	wlc_phy_txpwr_fixpower_nphy(pi);

	wlc_phy_txpwrctrl_idle_tssi_nphy(pi);

	wlc_phy_txpwrctrl_pwr_setup_nphy(pi);

	{
		u32 *tx_pwrctrl_tbl = NULL;
		u16 idx;
		s16 pga_gn = 0;
		s32 rfpwr_offset;

		if (PHY_IPA(pi)) {
			tx_pwrctrl_tbl = wlc_phy_get_ipa_gaintbl_nphy(pi);
		} else {
			if (CHSPEC_IS5G(pi->radio_chanspec)) {
				tx_pwrctrl_tbl =
					nphy_tpc_5GHz_txgain_rev5;
			} else {
				if (NREV_GE(pi->pubpi.phy_rev, 5) &&
				    (pi->srom_fem2g.extpagain == 3))
					tx_pwrctrl_tbl =
					       nphy_tpc_txgain_HiPwrEPA;
				else
					tx_pwrctrl_tbl =
						nphy_tpc_txgain_rev3;
			}
		}

		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CORE1TXPWRCTL, 128,
					 192, 32, tx_pwrctrl_tbl);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CORE2TXPWRCTL, 128,
					 192, 32, tx_pwrctrl_tbl);

		pi->nphy_gmval = (u16) ((*tx_pwrctrl_tbl >> 16) & 0x7000);

		for (idx = 0; idx < 128; idx++) {
			pga_gn = (tx_pwrctrl_tbl[idx] >> 24) & 0xf;
			if (CHSPEC_IS2G(pi->radio_chanspec))
				rfpwr_offset = (s16)
					 nphy_papd_pga_gain_delta_ipa_2g
							       [pga_gn];
			else
				rfpwr_offset = (s16)
					 nphy_papd_pga_gain_delta_ipa_5g
							       [pga_gn];

			wlc_phy_table_write_nphy(
				pi,
				NPHY_TBL_ID_CORE1TXPWRCTL,
				1, 576 + idx, 32,
				&rfpwr_offset);
			wlc_phy_table_write_nphy(
				pi,
				NPHY_TBL_ID_CORE2TXPWRCTL,
				1, 576 + idx, 32,
				&rfpwr_offset);
		}
	}

	if (pi->sh->phyrxchain != 0x3)
		wlc_phy_rxcore_setstate_nphy((struct brcms_phy_pub *) pi,
					     pi->sh->phyrxchain);

	if (PHY_PERICAL_MPHASE_PENDING(pi))
		wlc_phy_cal_perical_mphase_restart(pi);

	do_rssi_cal = (CHSPEC_IS2G(pi->radio_chanspec)) ?
		      (pi->nphy_rssical_chanspec_2G == 0) :
		      (pi->nphy_rssical_chanspec_5G == 0);

	if (do_rssi_cal)
		wlc_phy_rssi_cal_nphy(pi);
	else
		wlc_phy_restore_rssical_nphy(pi);

	if (!SCAN_RM_IN_PROGRESS(pi))
		do_nphy_cal = (CHSPEC_IS2G(pi->radio_chanspec)) ?
			      (pi->nphy_iqcal_chanspec_2G == 0) :
			      (pi->nphy_iqcal_chanspec_5G == 0);

	if (!pi->do_initcal)
		do_nphy_cal = false;

	if (do_nphy_cal) {
		target_gain = wlc_phy_get_tx_gain_nphy(pi);

		if (pi->antsel_type == ANTSEL_2x3)
			wlc_phy_antsel_init((struct brcms_phy_pub *) pi,
					    true);

		if (pi->nphy_perical != PHY_PERICAL_MPHASE) {
			wlc_phy_rssi_cal_nphy(pi);

			pi->nphy_cal_orig_pwr_idx[0] =
				pi->nphy_txpwrindex[PHY_CORE_0]
				.
				index_internal;
			pi->nphy_cal_orig_pwr_idx[1] =
				pi->nphy_txpwrindex[PHY_CORE_1]
				.
				index_internal;

			wlc_phy_precal_txgain_nphy(pi);
			target_gain =
				wlc_phy_get_tx_gain_nphy(pi);

			if (wlc_phy_cal_txiqlo_nphy
				    (pi, target_gain, true,
				    false) == 0) {
				if (wlc_phy_cal_rxiq_nphy
					    (pi, target_gain, 2,
					    false) == 0)
					wlc_phy_savecal_nphy(pi);
			}
		} else if (pi->mphase_cal_phase_id ==
			   MPHASE_CAL_STATE_IDLE) {
			wlc_phy_cal_perical((struct brcms_phy_pub *) pi,
					    PHY_PERICAL_PHYINIT);
		}
	} else {
		wlc_phy_restorecal_nphy(pi);
	}

	wlc_phy_txpwrctrl_coeff_setup_nphy(pi);

	wlc_phy_txpwrctrl_enable_nphy(pi, tx_pwr_ctrl_state);

	wlc_phy_nphy_tkip_rifs_war(pi, pi->sh->_rifs_phy);

	write_phy_reg(pi, 0x70, 50);

	wlc_phy_txlpfbw_nphy(pi);

	wlc_phy_spurwar_nphy(pi);
}

static void wlc_phy_resetcca_nphy(struct brcms_phy *pi)
{
	u16 val;

	wlapi_bmac_phyclk_fgc(pi->sh->physhim, ON);

	val = read_phy_reg(pi, 0x01);
	write_phy_reg(pi, 0x01, val | BBCFG_RESETCCA);
	udelay(1);
	write_phy_reg(pi, 0x01, val & (~BBCFG_RESETCCA));

	wlapi_bmac_phyclk_fgc(pi->sh->physhim, OFF);

	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RESET2RX);
}

void wlc_phy_pa_override_nphy(struct brcms_phy *pi, bool en)
{
	u16 rfctrlintc_override_val;

	if (!en) {
		pi->rfctrlIntc1_save = read_phy_reg(pi, 0x91);
		pi->rfctrlIntc2_save = read_phy_reg(pi, 0x92);

		rfctrlintc_override_val =
			CHSPEC_IS5G(pi->radio_chanspec) ? 0x600 : 0x480;

		write_phy_reg(pi, 0x91, rfctrlintc_override_val);
		write_phy_reg(pi, 0x92, rfctrlintc_override_val);
	} else {
		write_phy_reg(pi, 0x91, pi->rfctrlIntc1_save);
		write_phy_reg(pi, 0x92, pi->rfctrlIntc2_save);
	}
}

void wlc_phy_stf_chain_upd_nphy(struct brcms_phy *pi)
{
	u16 txrx_chain =
		(NPHY_RfseqCoreActv_TxRxChain0 | NPHY_RfseqCoreActv_TxRxChain1);
	bool CoreActv_override = false;

	if (pi->nphy_txrx_chain == BRCMS_N_TXRX_CHAIN0) {
		txrx_chain = NPHY_RfseqCoreActv_TxRxChain0;
		CoreActv_override = true;
	} else if (pi->nphy_txrx_chain == BRCMS_N_TXRX_CHAIN1) {
		txrx_chain = NPHY_RfseqCoreActv_TxRxChain1;
		CoreActv_override = true;
	}

	mod_phy_reg(pi, 0xa2, ((0xf << 0) | (0xf << 4)), txrx_chain);

	if (CoreActv_override) {
		pi->nphy_perical = PHY_PERICAL_DISABLE;
		or_phy_reg(pi, 0xa1, NPHY_RfseqMode_CoreActv_override);
	} else {
		pi->nphy_perical = PHY_PERICAL_MPHASE;
		and_phy_reg(pi, 0xa1, ~NPHY_RfseqMode_CoreActv_override);
	}
}

void wlc_phy_rxcore_setstate_nphy(struct brcms_phy_pub *pih, u8 rxcore_bitmask)
{
	u16 regval;
	u16 tbl_buf[16];
	uint i;
	struct brcms_phy *pi = container_of(pih, struct brcms_phy, pubpi_ro);
	u16 tbl_opcode;
	bool suspend;

	pi->sh->phyrxchain = rxcore_bitmask;

	if (!pi->sh->clk)
		return;

	suspend = (0 == (bcma_read32(pi->d11core, D11REGOFFS(maccontrol)) &
			 MCTL_EN_MAC));
	if (!suspend)
		wlapi_suspend_mac_and_wait(pi->sh->physhim);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	regval = read_phy_reg(pi, 0xa2);
	regval &= ~(0xf << 4);
	regval |= ((u16) (rxcore_bitmask & 0x3)) << 4;
	write_phy_reg(pi, 0xa2, regval);

	if ((rxcore_bitmask & 0x3) != 0x3) {
		write_phy_reg(pi, 0x20e, 1);

		if (pi->rx2tx_biasentry == -1) {
			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_RFSEQ,
						ARRAY_SIZE(tbl_buf), 80,
						16, tbl_buf);

			for (i = 0; i < ARRAY_SIZE(tbl_buf); i++) {
				if (tbl_buf[i] ==
				    NPHY_REV3_RFSEQ_CMD_CLR_RXRX_BIAS) {
					pi->rx2tx_biasentry = (u8) i;
					tbl_opcode =
						NPHY_REV3_RFSEQ_CMD_NOP;
					wlc_phy_table_write_nphy(
						pi,
						NPHY_TBL_ID_RFSEQ,
						1, i,
						16,
						&tbl_opcode);
					break;
				} else if (tbl_buf[i] ==
					   NPHY_REV3_RFSEQ_CMD_END)
					break;
			}
		}
	} else {
		write_phy_reg(pi, 0x20e, 30);

		if (pi->rx2tx_biasentry != -1) {
			tbl_opcode = NPHY_REV3_RFSEQ_CMD_CLR_RXRX_BIAS;
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ,
						 1, pi->rx2tx_biasentry,
						 16, &tbl_opcode);
			pi->rx2tx_biasentry = -1;
		}
	}

	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RESET2RX);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);

	if (!suspend)
		wlapi_enable_mac(pi->sh->physhim);
}

u8 wlc_phy_rxcore_getstate_nphy(struct brcms_phy_pub *pih)
{
	u16 regval, rxen_bits;
	struct brcms_phy *pi = container_of(pih, struct brcms_phy, pubpi_ro);

	regval = read_phy_reg(pi, 0xa2);
	rxen_bits = (regval >> 4) & 0xf;

	return (u8) rxen_bits;
}

bool wlc_phy_n_txpower_ipa_ison(struct brcms_phy *pi)
{
	return PHY_IPA(pi);
}

void wlc_phy_cal_init_nphy(struct brcms_phy *pi)
{
}

static void wlc_phy_radio_preinit_205x(struct brcms_phy *pi)
{
	and_phy_reg(pi, 0x78, ~RFCC_CHIP0_PU);
	and_phy_reg(pi, 0x78, RFCC_OE_POR_FORCE);

	or_phy_reg(pi, 0x78, ~RFCC_OE_POR_FORCE);
	or_phy_reg(pi, 0x78, RFCC_CHIP0_PU);
}

static u16 wlc_phy_radio205x_rcal(struct brcms_phy *pi)
{
	u16 rcal_reg = 0;

	return rcal_reg & 0x3e;
}

static void wlc_phy_radio_init_2056(struct brcms_phy *pi)
{
	wlc_phy_init_radio_regs(pi, regs_SYN_2056_rev11, RADIO_2056_SYN);
	wlc_phy_init_radio_regs(pi, regs_TX_2056_rev11, RADIO_2056_TX0);
	wlc_phy_init_radio_regs(pi, regs_TX_2056_rev11, RADIO_2056_TX1);
	wlc_phy_init_radio_regs(pi, regs_RX_2056_rev11, RADIO_2056_RX0);
	wlc_phy_init_radio_regs(pi, regs_RX_2056_rev11, RADIO_2056_RX1);
}

static void wlc_phy_radio_postinit_2056(struct brcms_phy *pi)
{
	mod_radio_reg(pi, RADIO_2056_SYN_COM_CTRL, 0xb, 0xb);

	mod_radio_reg(pi, RADIO_2056_SYN_COM_PU, 0x2, 0x2);
	mod_radio_reg(pi, RADIO_2056_SYN_COM_RESET, 0x2, 0x2);
	udelay(1000);
	mod_radio_reg(pi, RADIO_2056_SYN_COM_RESET, 0x2, 0x0);

	if ((pi->sh->boardflags2 & BFL2_LEGACY)
	    || (pi->sh->boardflags2 & BFL2_XTALBUFOUTEN))
		mod_radio_reg(pi, RADIO_2056_SYN_PLL_MAST2, 0xf4, 0x0);
	else
		mod_radio_reg(pi, RADIO_2056_SYN_PLL_MAST2, 0xfc, 0x0);

	mod_radio_reg(pi, RADIO_2056_SYN_RCCAL_CTRL0, 0x1, 0x0);

	if (pi->phy_init_por)
		wlc_phy_radio205x_rcal(pi);
}

void wlc_phy_switch_radio_nphy(struct brcms_phy *pi, bool on)
{
	if (on) {
		wlc_phy_radio_preinit_205x(pi);
		wlc_phy_radio_init_2056(pi);
		wlc_phy_radio_postinit_2056(pi);
		wlc_phy_chanspec_set((struct brcms_phy_pub *)pi, pi->radio_chanspec);
		pi->radio_is_on = true;
	} else {
		and_phy_reg(pi, 0x78, ~RFCC_CHIP0_PU);
		mod_radio_reg(pi, RADIO_2056_SYN_COM_PU, 0x2, 0x0);

		write_radio_reg(pi,
				RADIO_2056_TX_PADA_BOOST_TUNE |
				RADIO_2056_TX0, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_PADG_BOOST_TUNE |
				RADIO_2056_TX0, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_PGAA_BOOST_TUNE |
				RADIO_2056_TX0, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_PGAG_BOOST_TUNE |
				RADIO_2056_TX0, 0);
		mod_radio_reg(pi,
			      RADIO_2056_TX_MIXA_BOOST_TUNE |
			      RADIO_2056_TX0, 0xf0, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_MIXG_BOOST_TUNE |
				RADIO_2056_TX0, 0);

		write_radio_reg(pi,
				RADIO_2056_TX_PADA_BOOST_TUNE |
				RADIO_2056_TX1, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_PADG_BOOST_TUNE |
				RADIO_2056_TX1, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_PGAA_BOOST_TUNE |
				RADIO_2056_TX1, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_PGAG_BOOST_TUNE |
				RADIO_2056_TX1, 0);
		mod_radio_reg(pi,
			      RADIO_2056_TX_MIXA_BOOST_TUNE |
			      RADIO_2056_TX1, 0xf0, 0);
		write_radio_reg(pi,
				RADIO_2056_TX_MIXG_BOOST_TUNE |
				RADIO_2056_TX1, 0);

		pi->radio_is_on = false;
	}
}

static const struct chan_info_nphy_radio205x *wlc_phy_channel_2056(uint channel)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(chan_info_nphyrev6_2056v11); i++)
		if (chan_info_nphyrev6_2056v11[i].chan == channel)
			return &chan_info_nphyrev6_2056v11[i];
	return NULL;
}

u8 wlc_phy_get_chan_freq_range_nphy(struct brcms_phy *pi, uint channel)
{
	const struct chan_info_nphy_radio205x *entry;
	int freq;

	if (!channel)
		channel = CHSPEC_CHANNEL(pi->radio_chanspec);
	entry = wlc_phy_channel_2056(channel);
	freq = entry ? entry->freq : WL_CHAN_FREQ_RANGE_2G;

	if (CHSPEC_IS2G(pi->radio_chanspec))
		return WL_CHAN_FREQ_RANGE_2G;

	if ((freq >= BASE_LOW_5G_CHAN) && (freq < BASE_MID_5G_CHAN))
		return WL_CHAN_FREQ_RANGE_5GL;
	else if ((freq >= BASE_MID_5G_CHAN) && (freq < BASE_HIGH_5G_CHAN))
		return WL_CHAN_FREQ_RANGE_5GM;
	else
		return WL_CHAN_FREQ_RANGE_5GH;
}

static void
wlc_phy_chanspec_radio2056_setup(struct brcms_phy *pi,
				 const struct chan_info_nphy_radio205x *ci)
{
	write_radio_reg(pi,
			RADIO_2056_SYN_PLL_VCOCAL1 | RADIO_2056_SYN,
			ci->RF_SYN_pll_vcocal1);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_VCOCAL2 | RADIO_2056_SYN,
			ci->RF_SYN_pll_vcocal2);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_REFDIV | RADIO_2056_SYN,
			ci->RF_SYN_pll_refdiv);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_MMD2 | RADIO_2056_SYN,
			ci->RF_SYN_pll_mmd2);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_MMD1 | RADIO_2056_SYN,
			ci->RF_SYN_pll_mmd1);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER1 | RADIO_2056_SYN,
			ci->RF_SYN_pll_loopfilter1);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER2 | RADIO_2056_SYN,
			ci->RF_SYN_pll_loopfilter2);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER3 | RADIO_2056_SYN,
			ci->RF_SYN_pll_loopfilter3);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER4 | RADIO_2056_SYN,
			ci->RF_SYN_pll_loopfilter4);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER5 | RADIO_2056_SYN,
			ci->RF_SYN_pll_loopfilter5);
	write_radio_reg(pi, RADIO_2056_SYN_RESERVED_ADDR27 | RADIO_2056_SYN,
			ci->RF_SYN_reserved_addr27);
	write_radio_reg(pi, RADIO_2056_SYN_RESERVED_ADDR28 | RADIO_2056_SYN,
			ci->RF_SYN_reserved_addr28);
	write_radio_reg(pi, RADIO_2056_SYN_RESERVED_ADDR29 | RADIO_2056_SYN,
			ci->RF_SYN_reserved_addr29);
	write_radio_reg(pi, RADIO_2056_SYN_LOGEN_VCOBUF1 | RADIO_2056_SYN,
			ci->RF_SYN_logen_VCOBUF1);
	write_radio_reg(pi, RADIO_2056_SYN_LOGEN_MIXER2 | RADIO_2056_SYN,
			ci->RF_SYN_logen_MIXER2);
	write_radio_reg(pi, RADIO_2056_SYN_LOGEN_BUF3 | RADIO_2056_SYN,
			ci->RF_SYN_logen_BUF3);
	write_radio_reg(pi, RADIO_2056_SYN_LOGEN_BUF4 | RADIO_2056_SYN,
			ci->RF_SYN_logen_BUF4);

	write_radio_reg(pi,
			RADIO_2056_RX_LNAA_TUNE | RADIO_2056_RX0,
			ci->RF_RX0_lnaa_tune);
	write_radio_reg(pi, RADIO_2056_RX_LNAG_TUNE | RADIO_2056_RX0,
			ci->RF_RX0_lnag_tune);
	write_radio_reg(pi, RADIO_2056_TX_INTPAA_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_intpaa_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_INTPAG_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_intpag_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PADA_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_pada_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PADG_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_padg_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PGAA_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_pgaa_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PGAG_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_pgag_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_MIXA_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_mixa_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_MIXG_BOOST_TUNE | RADIO_2056_TX0,
			ci->RF_TX0_mixg_boost_tune);

	write_radio_reg(pi,
			RADIO_2056_RX_LNAA_TUNE | RADIO_2056_RX1,
			ci->RF_RX1_lnaa_tune);
	write_radio_reg(pi, RADIO_2056_RX_LNAG_TUNE | RADIO_2056_RX1,
			ci->RF_RX1_lnag_tune);
	write_radio_reg(pi, RADIO_2056_TX_INTPAA_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_intpaa_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_INTPAG_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_intpag_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PADA_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_pada_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PADG_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_padg_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PGAA_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_pgaa_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_PGAG_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_pgag_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_MIXA_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_mixa_boost_tune);
	write_radio_reg(pi, RADIO_2056_TX_MIXG_BOOST_TUNE | RADIO_2056_TX1,
			ci->RF_TX1_mixg_boost_tune);

	if (CHSPEC_IS2G(pi->radio_chanspec))
		write_radio_reg(pi, RADIO_2056_SYN_PLL_CP2 |
				RADIO_2056_SYN,
				(u16) regs_SYN_2056_rev11[0x49 - 2].init_g);
	else
		write_radio_reg(pi, RADIO_2056_SYN_PLL_CP2 |
				RADIO_2056_SYN,
				(u16) regs_SYN_2056_rev11[0x49 - 2].init_a);

	if (pi->sh->boardflags2 & BFL2_GPLL_WAR) {
		if (CHSPEC_IS2G(pi->radio_chanspec)) {
			write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER1 |
					RADIO_2056_SYN, 0x1f);
			write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER2 |
					RADIO_2056_SYN, 0x1f);

			if ((pi->sh->chip == BCMA_CHIP_ID_BCM4716) ||
			    (pi->sh->chip == BCMA_CHIP_ID_BCM47162)) {
				write_radio_reg(pi,
						RADIO_2056_SYN_PLL_LOOPFILTER4 |
						RADIO_2056_SYN, 0x14);
				write_radio_reg(pi,
						RADIO_2056_SYN_PLL_CP2 |
						RADIO_2056_SYN, 0x00);
			} else {
				write_radio_reg(pi,
						RADIO_2056_SYN_PLL_LOOPFILTER4 |
						RADIO_2056_SYN, 0xb);
				write_radio_reg(pi,
						RADIO_2056_SYN_PLL_CP2 |
						RADIO_2056_SYN, 0x14);
			}
		}
	}

	if ((pi->sh->boardflags2 & BFL2_GPLL_WAR2) &&
	    (CHSPEC_IS2G(pi->radio_chanspec))) {
		write_radio_reg(pi,
				RADIO_2056_SYN_PLL_LOOPFILTER1 | RADIO_2056_SYN,
				0x1f);
		write_radio_reg(pi,
				RADIO_2056_SYN_PLL_LOOPFILTER2 | RADIO_2056_SYN,
				0x1f);
		write_radio_reg(pi,
				RADIO_2056_SYN_PLL_LOOPFILTER4 | RADIO_2056_SYN,
				0xb);
		write_radio_reg(pi, RADIO_2056_SYN_PLL_CP2 | RADIO_2056_SYN,
				0x20);
	}

	if (pi->sh->boardflags2 & BFL2_APLL_WAR) {
		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER1 |
					RADIO_2056_SYN, 0x1f);
			write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER2 |
					RADIO_2056_SYN, 0x1f);
			write_radio_reg(pi, RADIO_2056_SYN_PLL_LOOPFILTER4 |
					RADIO_2056_SYN, 0x5);
			write_radio_reg(pi, RADIO_2056_SYN_PLL_CP2 |
					RADIO_2056_SYN, 0xc);
		}
	}

	if (PHY_IPA(pi) && CHSPEC_IS2G(pi->radio_chanspec)) {
		u16 pag_boost_tune;
		u16 padg_boost_tune;
		u16 pgag_boost_tune;
		u16 mixg_boost_tune;
		u16 bias, cascbias;
		uint core;

		for (core = 0; core < pi->pubpi.phy_corenum; core++) {
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PADG_IDAC, 0xcc);

			if ((pi->sh->chip == BCMA_CHIP_ID_BCM4716) ||
			    (pi->sh->chip == BCMA_CHIP_ID_BCM47162)) {
				bias = 0x40;
				cascbias = 0x45;
				pag_boost_tune = 0x5;
				pgag_boost_tune = 0x33;
				padg_boost_tune = 0x77;
				mixg_boost_tune = 0x55;
			} else {
				bias = 0x25;
				cascbias = 0x20;

				if ((pi->sh->chip == BCMA_CHIP_ID_BCM43224 ||
				     pi->sh->chip == BCMA_CHIP_ID_BCM43225) &&
				    pi->sh->chippkg == BCMA_PKG_ID_BCM43224_FAB_SMIC) {
					bias = 0x2a;
					cascbias = 0x38;
				}

				pag_boost_tune = 0x4;
				pgag_boost_tune = 0x03;
				padg_boost_tune = 0x77;
				mixg_boost_tune = 0x65;
			}

			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAG_IMAIN_STAT, bias);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAG_IAUX_STAT, bias);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAG_CASCBIAS, cascbias);

			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAG_BOOST_TUNE,
					 pag_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PGAG_BOOST_TUNE,
					 pgag_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PADG_BOOST_TUNE,
					 padg_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 MIXG_BOOST_TUNE,
					 mixg_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core, PA_SPARE1,
					 0xee);
		}
	}

	if (PHY_IPA(pi) && NREV_IS(pi->pubpi.phy_rev, 6)
	    && CHSPEC_IS5G(pi->radio_chanspec)) {
		u16 paa_boost_tune;
		u16 pada_boost_tune;
		u16 pgaa_boost_tune;
		u16 mixa_boost_tune;
		u16 freq, pabias, cascbias;
		uint core;

		freq = CHAN5G_FREQ(CHSPEC_CHANNEL(pi->radio_chanspec));

		if (freq < 5150) {
			paa_boost_tune = 0xa;
			pada_boost_tune = 0x77;
			pgaa_boost_tune = 0xf;
			mixa_boost_tune = 0xf;
		} else if (freq < 5340) {
			paa_boost_tune = 0x8;
			pada_boost_tune = 0x77;
			pgaa_boost_tune = 0xfb;
			mixa_boost_tune = 0xf;
		} else if (freq < 5650) {
			paa_boost_tune = 0x0;
			pada_boost_tune = 0x77;
			pgaa_boost_tune = 0xb;
			mixa_boost_tune = 0xf;
		} else {
			paa_boost_tune = 0x0;
			pada_boost_tune = 0x77;
			if (freq != 5825)
				pgaa_boost_tune = -(int)(freq - 18) / 36 + 168;
			else
				pgaa_boost_tune = 6;

			mixa_boost_tune = 0xf;
		}

		for (core = 0; core < pi->pubpi.phy_corenum; core++) {
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAA_BOOST_TUNE, paa_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PADA_BOOST_TUNE, pada_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PGAA_BOOST_TUNE, pgaa_boost_tune);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 MIXA_BOOST_TUNE, mixa_boost_tune);

			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 TXSPARE1, 0x30);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PA_SPARE2, 0xee);

			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 PADA_CASCBIAS, 0x3);

			cascbias = 0x30;

			if ((pi->sh->chip == BCMA_CHIP_ID_BCM43224 ||
			     pi->sh->chip == BCMA_CHIP_ID_BCM43225) &&
			    pi->sh->chippkg == BCMA_PKG_ID_BCM43224_FAB_SMIC)
				cascbias = 0x35;

			pabias = (pi->phy_pabias == 0) ? 0x30 : pi->phy_pabias;

			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAA_IAUX_STAT, pabias);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAA_IMAIN_STAT, pabias);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAA_CASCBIAS, cascbias);
		}
	}

	udelay(50);

	wlc_phy_radio205x_vcocal_nphy(pi);
}

void wlc_phy_radio205x_vcocal_nphy(struct brcms_phy *pi)
{
	write_radio_reg(pi, RADIO_2056_SYN_PLL_VCOCAL12, 0x0);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_MAST3, 0x38);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_MAST3, 0x18);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_MAST3, 0x38);
	write_radio_reg(pi, RADIO_2056_SYN_PLL_MAST3, 0x39);

	udelay(300);
}

static void
wlc_phy_chanspec_nphy_setup(struct brcms_phy *pi, u16 chanspec,
			    const struct nphy_sfo_cfg *ci)
{
	u16 val;

	val = read_phy_reg(pi, 0x09) & NPHY_BandControl_currentBand;
	if (CHSPEC_IS5G(chanspec) && !val) {
		val = bcma_read16(pi->d11core, D11REGOFFS(psm_phy_hdr_param));
		bcma_write16(pi->d11core, D11REGOFFS(psm_phy_hdr_param),
		      (val | MAC_PHY_FORCE_CLK));

		or_phy_reg(pi, (NPHY_TO_BPHY_OFF + BPHY_BB_CONFIG),
			   (BBCFG_RESETCCA | BBCFG_RESETRX));

		bcma_write16(pi->d11core, D11REGOFFS(psm_phy_hdr_param), val);

		or_phy_reg(pi, 0x09, NPHY_BandControl_currentBand);
	} else if (!CHSPEC_IS5G(chanspec) && val) {
		and_phy_reg(pi, 0x09, ~NPHY_BandControl_currentBand);

		val = bcma_read16(pi->d11core, D11REGOFFS(psm_phy_hdr_param));
		bcma_write16(pi->d11core, D11REGOFFS(psm_phy_hdr_param),
		      (val | MAC_PHY_FORCE_CLK));

		and_phy_reg(pi, (NPHY_TO_BPHY_OFF + BPHY_BB_CONFIG),
			    0xffff & ~(BBCFG_RESETCCA | BBCFG_RESETRX));

		bcma_write16(pi->d11core, D11REGOFFS(psm_phy_hdr_param), val);
	}

	write_phy_reg(pi, 0x1ce, ci->PHY_BW1a);
	write_phy_reg(pi, 0x1cf, ci->PHY_BW2);
	write_phy_reg(pi, 0x1d0, ci->PHY_BW3);

	write_phy_reg(pi, 0x1d1, ci->PHY_BW4);
	write_phy_reg(pi, 0x1d2, ci->PHY_BW5);
	write_phy_reg(pi, 0x1d3, ci->PHY_BW6);

	if (CHSPEC_CHANNEL(pi->radio_chanspec) == 14) {
		wlc_phy_classifier_nphy(pi, NPHY_ClassifierCtrl_ofdm_en, 0);

		or_phy_reg(pi, NPHY_TO_BPHY_OFF + BPHY_TEST, 0x800);
	} else {
		wlc_phy_classifier_nphy(pi, NPHY_ClassifierCtrl_ofdm_en,
					NPHY_ClassifierCtrl_ofdm_en);

		if (CHSPEC_IS2G(chanspec))
			and_phy_reg(pi, NPHY_TO_BPHY_OFF + BPHY_TEST, ~0x840);
	}

	if (pi->nphy_txpwrctrl == PHY_TPC_HW_OFF)
		wlc_phy_txpwr_fixpower_nphy(pi);

	wlc_phy_txlpfbw_nphy(pi);

	if (NREV_GE(pi->pubpi.phy_rev, 3)
	    && (pi->phy_spuravoid != SPURAVOID_DISABLE)) {
		u8 spuravoid = 0;

		val = CHSPEC_CHANNEL(chanspec);
		if (!CHSPEC_IS40(pi->radio_chanspec)) {
			if (((val >= 5) && (val <= 8)) || (val == 13)
				   || (val == 14)) {
				spuravoid = 1;
			}
		} else if (pi->nphy_aband_spurwar_en &&
		    ((val == 38) || (val == 102) || (val == 118))) {
			if ((pi->sh->chip == BCMA_CHIP_ID_BCM4716)
			    && (pi->sh->chippkg == BCMA_PKG_ID_BCM4717)) {
				spuravoid = 0;
			} else {
				spuravoid = 1;
			}
		}

		if (pi->phy_spuravoid == SPURAVOID_FORCEON)
			spuravoid = 1;

		if ((pi->sh->chip == BCMA_CHIP_ID_BCM4716) ||
		    (pi->sh->chip == BCMA_CHIP_ID_BCM43225)) {
			bcma_pmu_spuravoid_pllupdate(&pi->d11core->bus->drv_cc,
						     spuravoid);
		} else {
			wlapi_bmac_core_phypll_ctl(pi->sh->physhim, false);
			bcma_pmu_spuravoid_pllupdate(&pi->d11core->bus->drv_cc,
						     spuravoid);
			wlapi_bmac_core_phypll_ctl(pi->sh->physhim, true);
		}

		if ((pi->sh->chip == BCMA_CHIP_ID_BCM43224) ||
		    (pi->sh->chip == BCMA_CHIP_ID_BCM43225)) {
			if (spuravoid == 1) {
				bcma_write16(pi->d11core,
					     D11REGOFFS(tsf_clk_frac_l),
					     0x5341);
				bcma_write16(pi->d11core,
					     D11REGOFFS(tsf_clk_frac_h), 0x8);
			} else {
				bcma_write16(pi->d11core,
					     D11REGOFFS(tsf_clk_frac_l),
					     0x8889);
				bcma_write16(pi->d11core,
					     D11REGOFFS(tsf_clk_frac_h), 0x8);
			}
		}

		if (!((pi->sh->chip == BCMA_CHIP_ID_BCM4716) ||
		      (pi->sh->chip == BCMA_CHIP_ID_BCM47162)))
			wlapi_bmac_core_phypll_reset(pi->sh->physhim);

		mod_phy_reg(pi, 0x01, (0x1 << 15),
			    ((spuravoid > 0) ? (0x1 << 15) : 0));

		wlc_phy_resetcca_nphy(pi);

		pi->phy_isspuravoid = (spuravoid > 0);
	}

	write_phy_reg(pi, 0x17e, 0x3830);

	wlc_phy_spurwar_nphy(pi);
}

void wlc_phy_chanspec_set_nphy(struct brcms_phy *pi, u16 chanspec)
{
	const struct chan_info_nphy_radio205x *entry;

	entry = wlc_phy_channel_2056(CHSPEC_CHANNEL(chanspec));
	if (!entry)
		return;
	wlc_phy_chanspec_radio_set((struct brcms_phy_pub *)pi, chanspec);
	if (CHSPEC_BW(chanspec) != pi->bw)
		wlapi_bmac_bw_set(pi->sh->physhim, CHSPEC_BW(chanspec));
	if (CHSPEC_IS40(chanspec)) {
		if (CHSPEC_SB_UPPER(chanspec))
			or_phy_reg(pi, 0xa0, BPHY_BAND_SEL_UP20);
		else
			and_phy_reg(pi, 0xa0, ~BPHY_BAND_SEL_UP20);
	}
	mod_radio_reg(pi, RADIO_2056_SYN_COM_CTRL | RADIO_2056_SYN, 0x4,
		      CHSPEC_IS5G(chanspec) ? 0x4 : 0);
	wlc_phy_chanspec_radio2056_setup(pi, entry);
	wlc_phy_chanspec_nphy_setup(pi, chanspec,
		(const struct nphy_sfo_cfg *)&entry->PHY_BW1a);
}

void wlc_phy_antsel_init(struct brcms_phy_pub *ppi, bool lut_init)
{
	struct brcms_phy *pi = container_of(ppi, struct brcms_phy, pubpi_ro);

	{
		u16 v0 = 0x211, v1 = 0x222, v2 = 0x144, v3 = 0x188;

		if (!lut_init)
			return;

		if (pi->srom_fem2g.antswctrllut == 0) {
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x02, 16, &v0);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x03, 16, &v1);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x08, 16, &v2);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x0C, 16, &v3);
		}

		if (pi->srom_fem5g.antswctrllut == 0) {
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x12, 16, &v0);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x13, 16, &v1);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x18, 16, &v2);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_ANTSWCTRLLUT,
						 1, 0x1C, 16, &v3);
		}
	}
}

u16 wlc_phy_classifier_nphy(struct brcms_phy *pi, u16 mask, u16 val)
{
	u16 curr_ctl, new_ctl;
	bool suspended = false;

	if (D11REV_IS(pi->sh->corerev, 16)) {
		suspended = (bcma_read32(pi->d11core, D11REGOFFS(maccontrol)) &
			     MCTL_EN_MAC) ? false : true;
		if (!suspended)
			wlapi_suspend_mac_and_wait(pi->sh->physhim);
	}

	curr_ctl = read_phy_reg(pi, 0xb0) & (0x7 << 0);

	new_ctl = (curr_ctl & (~mask)) | (val & mask);

	mod_phy_reg(pi, 0xb0, (0x7 << 0), new_ctl);

	if (D11REV_IS(pi->sh->corerev, 16) && !suspended)
		wlapi_enable_mac(pi->sh->physhim);

	return new_ctl;
}

void wlc_phy_force_rfseq_nphy(struct brcms_phy *pi, u8 cmd)
{
	u16 trigger_mask, status_mask;
	u16 orig_RfseqCoreActv;

	switch (cmd) {
	case NPHY_RFSEQ_RX2TX:
		trigger_mask = NPHY_RfseqTrigger_rx2tx;
		status_mask = NPHY_RfseqStatus_rx2tx;
		break;
	case NPHY_RFSEQ_TX2RX:
		trigger_mask = NPHY_RfseqTrigger_tx2rx;
		status_mask = NPHY_RfseqStatus_tx2rx;
		break;
	case NPHY_RFSEQ_RESET2RX:
		trigger_mask = NPHY_RfseqTrigger_reset2rx;
		status_mask = NPHY_RfseqStatus_reset2rx;
		break;
	case NPHY_RFSEQ_UPDATEGAINH:
		trigger_mask = NPHY_RfseqTrigger_updategainh;
		status_mask = NPHY_RfseqStatus_updategainh;
		break;
	case NPHY_RFSEQ_UPDATEGAINL:
		trigger_mask = NPHY_RfseqTrigger_updategainl;
		status_mask = NPHY_RfseqStatus_updategainl;
		break;
	case NPHY_RFSEQ_UPDATEGAINU:
		trigger_mask = NPHY_RfseqTrigger_updategainu;
		status_mask = NPHY_RfseqStatus_updategainu;
		break;
	default:
		return;
	}

	orig_RfseqCoreActv = read_phy_reg(pi, 0xa1);
	or_phy_reg(pi, 0xa1,
		   (NPHY_RfseqMode_CoreActv_override |
		    NPHY_RfseqMode_Trigger_override));
	or_phy_reg(pi, 0xa3, trigger_mask);
	SPINWAIT((read_phy_reg(pi, 0xa4) & status_mask), 200000);
	write_phy_reg(pi, 0xa1, orig_RfseqCoreActv);
	WARN(read_phy_reg(pi, 0xa4) & status_mask, "HW error in rf");
}

static void
wlc_phy_scale_offset_rssi_nphy(struct brcms_phy *pi, u16 scale, s8 offset,
			       u8 coresel, u8 rail, u8 rssi_type)
{
	u16 valuetostuff;

	offset = (offset > NPHY_RSSICAL_MAXREAD) ?
		 NPHY_RSSICAL_MAXREAD : offset;
	offset = (offset < (-NPHY_RSSICAL_MAXREAD - 1)) ?
		 -NPHY_RSSICAL_MAXREAD - 1 : offset;

	valuetostuff = ((scale & 0x3f) << 8) | (offset & 0x3f);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_NB))
		write_phy_reg(pi, 0x1a6, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_NB))
		write_phy_reg(pi, 0x1ac, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_NB))
		write_phy_reg(pi, 0x1b2, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_NB))
		write_phy_reg(pi, 0x1b8, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_W1))
		write_phy_reg(pi, 0x1a4, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_W1))
		write_phy_reg(pi, 0x1aa, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_W1))
		write_phy_reg(pi, 0x1b0, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_W1))
		write_phy_reg(pi, 0x1b6, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_W2))
		write_phy_reg(pi, 0x1a5, valuetostuff);
	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_W2))
		write_phy_reg(pi, 0x1ab, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_W2))
		write_phy_reg(pi, 0x1b1, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_W2))
		write_phy_reg(pi, 0x1b7, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_TBD))
		write_phy_reg(pi, 0x1a7, valuetostuff);
	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_TBD))
		write_phy_reg(pi, 0x1ad, valuetostuff);
	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_TBD))
		write_phy_reg(pi, 0x1b3, valuetostuff);
	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_TBD))
		write_phy_reg(pi, 0x1b9, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_IQ))
		write_phy_reg(pi, 0x1a8, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_IQ))
		write_phy_reg(pi, 0x1ae, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_I) && (rssi_type == NPHY_RSSI_SEL_IQ))
		write_phy_reg(pi, 0x1b4, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rail == NPHY_RAIL_Q) && (rssi_type == NPHY_RSSI_SEL_IQ))
		write_phy_reg(pi, 0x1ba, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rssi_type == NPHY_RSSI_SEL_TSSI_2G))
		write_phy_reg(pi, 0x1a9, valuetostuff);
	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rssi_type == NPHY_RSSI_SEL_TSSI_2G))
		write_phy_reg(pi, 0x1b5, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE1) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rssi_type == NPHY_RSSI_SEL_TSSI_5G))
		write_phy_reg(pi, 0x1af, valuetostuff);

	if (((coresel == RADIO_MIMO_CORESEL_CORE2) ||
	     (coresel == RADIO_MIMO_CORESEL_ALLRX)) &&
	    (rssi_type == NPHY_RSSI_SEL_TSSI_5G))
		write_phy_reg(pi, 0x1bb, valuetostuff);
}

static void brcms_phy_wr_tx_mux(struct brcms_phy *pi, u8 core)
{
	if (PHY_IPA(pi)) {
		write_radio_reg(pi,
				RADIO_2056_TX_TX_SSI_MUX |
				((core == PHY_CORE_0) ?
				 RADIO_2056_TX0 : RADIO_2056_TX1),
				(CHSPEC_IS5G(pi->radio_chanspec) ?
				0xc : 0xe));
	} else {
		write_radio_reg(pi,
				RADIO_2056_TX_TX_SSI_MUX |
				((core == PHY_CORE_0) ?
				 RADIO_2056_TX0 : RADIO_2056_TX1),
				0x11);
	}
}

void wlc_phy_rssisel_nphy(struct brcms_phy *pi, u8 core_code, u8 rssi_type)
{
	u16 mask, val;
	u16 afectrlovr_rssi_val;
	u8 core;

	if (core_code == RADIO_MIMO_CORESEL_OFF) {
		mod_phy_reg(pi, 0x8f, (0x1 << 9), 0);
		mod_phy_reg(pi, 0xa5, (0x1 << 9), 0);

		mod_phy_reg(pi, 0xa6, (0x3 << 8), 0);
		mod_phy_reg(pi, 0xa7, (0x3 << 8), 0);

		mod_phy_reg(pi, 0xe5, (0x1 << 5), 0);
		mod_phy_reg(pi, 0xe6, (0x1 << 5), 0);

		mask = (0x1 << 2) |
		       (0x1 << 3) | (0x1 << 4) | (0x1 << 5);
		mod_phy_reg(pi, 0xf9, mask, 0);
		mod_phy_reg(pi, 0xfb, mask, 0);
	} else {
		for (core = 0; core < pi->pubpi.phy_corenum; core++) {
			if (core_code == RADIO_MIMO_CORESEL_CORE1
			    && core == PHY_CORE_1)
				continue;
			else if (core_code == RADIO_MIMO_CORESEL_CORE2
				 && core == PHY_CORE_0)
				continue;

			mod_phy_reg(pi, (core == PHY_CORE_0) ?
				    0x8f : 0xa5, (0x1 << 9), 1 << 9);

			if (rssi_type == NPHY_RSSI_SEL_W1 ||
			    rssi_type == NPHY_RSSI_SEL_W2 ||
			    rssi_type == NPHY_RSSI_SEL_NB) {
				mod_phy_reg(pi,
					    (core ==
					     PHY_CORE_0) ? 0xa6 : 0xa7,
					    (0x3 << 8), 0);

				mask = (0x1 << 2) |
				       (0x1 << 3) |
				       (0x1 << 4) | (0x1 << 5);
				mod_phy_reg(pi,
					    (core ==
					     PHY_CORE_0) ? 0xf9 : 0xfb,
					    mask, 0);

				if (rssi_type == NPHY_RSSI_SEL_W1) {
					if (CHSPEC_IS5G(
						  pi->radio_chanspec)) {
						mask = (0x1 << 2);
						val = 1 << 2;
					} else {
						mask = (0x1 << 3);
						val = 1 << 3;
					}
				} else if (rssi_type ==
					   NPHY_RSSI_SEL_W2) {
					mask = (0x1 << 4);
					val = 1 << 4;
				} else {
					mask = (0x1 << 5);
					val = 1 << 5;
				}
				mod_phy_reg(pi,
					    (core ==
					     PHY_CORE_0) ? 0xf9 : 0xfb,
					    mask, val);

				mask = (0x1 << 5);
				val = 1 << 5;
				mod_phy_reg(pi, (core == PHY_CORE_0) ?
					    0xe5 : 0xe6, mask, val);
			} else {
				if (rssi_type == NPHY_RSSI_SEL_TBD) {
					mask = (0x3 << 8);
					val = 1 << 8;
					mod_phy_reg(pi,
						    (core ==
						     PHY_CORE_0) ? 0xa6
						    : 0xa7, mask, val);
					mask = (0x3 << 10);
					val = 1 << 10;
					mod_phy_reg(pi,
						    (core ==
						     PHY_CORE_0) ? 0xa6
						    : 0xa7, mask, val);
				} else if (rssi_type ==
					   NPHY_RSSI_SEL_IQ) {
					mask = (0x3 << 8);
					val = 2 << 8;
					mod_phy_reg(pi,
						    (core ==
						     PHY_CORE_0) ? 0xa6
						    : 0xa7, mask, val);
					mask = (0x3 << 10);
					val = 2 << 10;
					mod_phy_reg(pi,
						    (core ==
						     PHY_CORE_0) ? 0xa6
						    : 0xa7, mask, val);
				} else {
					mask = (0x3 << 8);
					val = 3 << 8;
					mod_phy_reg(pi,
						    (core ==
						     PHY_CORE_0) ? 0xa6
						    : 0xa7, mask, val);
					mask = (0x3 << 10);
					val = 3 << 10;
					mod_phy_reg(pi,
						    (core ==
						     PHY_CORE_0) ? 0xa6
						    : 0xa7, mask, val);
					brcms_phy_wr_tx_mux(pi, core);
					afectrlovr_rssi_val = 1 << 9;
					mod_phy_reg(pi,
						   (core ==
						    PHY_CORE_0) ? 0x8f
						   : 0xa5, (0x1 << 9),
						   afectrlovr_rssi_val);
				}
			}
		}
	}
}

int
wlc_phy_poll_rssi_nphy(struct brcms_phy *pi, u8 rssi_type, s32 *rssi_buf,
		       u8 nsamps)
{
	s16 rssi0, rssi1;
	u16 afectrlCore1_save = 0;
	u16 afectrlCore2_save = 0;
	u16 afectrlOverride1_save = 0;
	u16 afectrlOverride2_save = 0;
	u16 rfctrlOverrideAux0_save = 0;
	u16 rfctrlOverrideAux1_save = 0;
	u16 rfctrlMiscReg1_save = 0;
	u16 rfctrlMiscReg2_save = 0;
	s8 tmp_buf[4];
	u8 ctr = 0, samp = 0;
	s32 rssi_out_val;
	u16 gpiosel_orig;

	afectrlCore1_save = read_phy_reg(pi, 0xa6);
	afectrlCore2_save = read_phy_reg(pi, 0xa7);
	rfctrlMiscReg1_save = read_phy_reg(pi, 0xf9);
	rfctrlMiscReg2_save = read_phy_reg(pi, 0xfb);
	afectrlOverride1_save = read_phy_reg(pi, 0x8f);
	afectrlOverride2_save = read_phy_reg(pi, 0xa5);
	rfctrlOverrideAux0_save = read_phy_reg(pi, 0xe5);
	rfctrlOverrideAux1_save = read_phy_reg(pi, 0xe6);

	wlc_phy_rssisel_nphy(pi, RADIO_MIMO_CORESEL_ALLRX, rssi_type);

	gpiosel_orig = read_phy_reg(pi, 0xca);

	for (ctr = 0; ctr < 4; ctr++)
		rssi_buf[ctr] = 0;

	for (samp = 0; samp < nsamps; samp++) {
		rssi0 = read_phy_reg(pi, 0x219);
		rssi1 = read_phy_reg(pi, 0x21a);

		ctr = 0;
		tmp_buf[ctr++] = ((s8) ((rssi0 & 0x3f) << 2)) >> 2;
		tmp_buf[ctr++] = ((s8) (((rssi0 >> 8) & 0x3f) << 2)) >> 2;
		tmp_buf[ctr++] = ((s8) ((rssi1 & 0x3f) << 2)) >> 2;
		tmp_buf[ctr++] = ((s8) (((rssi1 >> 8) & 0x3f) << 2)) >> 2;

		for (ctr = 0; ctr < 4; ctr++)
			rssi_buf[ctr] += tmp_buf[ctr];
	}

	rssi_out_val = rssi_buf[3] & 0xff;
	rssi_out_val |= (rssi_buf[2] & 0xff) << 8;
	rssi_out_val |= (rssi_buf[1] & 0xff) << 16;
	rssi_out_val |= (rssi_buf[0] & 0xff) << 24;

	write_phy_reg(pi, 0xa6, afectrlCore1_save);
	write_phy_reg(pi, 0xa7, afectrlCore2_save);
	write_phy_reg(pi, 0xf9, rfctrlMiscReg1_save);
	write_phy_reg(pi, 0xfb, rfctrlMiscReg2_save);
	write_phy_reg(pi, 0x8f, afectrlOverride1_save);
	write_phy_reg(pi, 0xa5, afectrlOverride2_save);
	write_phy_reg(pi, 0xe5, rfctrlOverrideAux0_save);
	write_phy_reg(pi, 0xe6, rfctrlOverrideAux1_save);

	return rssi_out_val;
}

s16 wlc_phy_tempsense_nphy(struct brcms_phy *pi)
{
	u16 afectrlCore1_save;
	u16 afectrlCore2_save;
	u16 afectrlOverride_save;
	u16 afectrlOverride2_save;
	u16 gpioSel_save;
	s32 radio_temp[4];
	s32 radio_temp2[4];
	u16 syn_tempprocsense_save;
	s16 offset = 0;

	syn_tempprocsense_save =
		read_radio_reg(pi, RADIO_2056_SYN_TEMPPROCSENSE);

	afectrlCore1_save = read_phy_reg(pi, 0xa6);
	afectrlCore2_save = read_phy_reg(pi, 0xa7);
	afectrlOverride_save = read_phy_reg(pi, 0x8f);
	afectrlOverride2_save = read_phy_reg(pi, 0xa5);
	gpioSel_save = read_phy_reg(pi, 0xca);

	write_radio_reg(pi, RADIO_2056_SYN_TEMPPROCSENSE, 0x01);

	wlc_phy_poll_rssi_nphy(pi, NPHY_RSSI_SEL_IQ, radio_temp, 1);
	write_radio_reg(pi, RADIO_2056_SYN_TEMPPROCSENSE, 0x05);

	wlc_phy_poll_rssi_nphy(pi, NPHY_RSSI_SEL_IQ, radio_temp2, 1);
	write_radio_reg(pi, RADIO_2056_SYN_TEMPPROCSENSE, 0x01);

	radio_temp[0] =
		(126 * (radio_temp[1] + radio_temp2[1]) + 3987) / 64;

	write_radio_reg(pi, RADIO_2056_SYN_TEMPPROCSENSE,
			syn_tempprocsense_save);

	write_phy_reg(pi, 0xca, gpioSel_save);
	write_phy_reg(pi, 0xa6, afectrlCore1_save);
	write_phy_reg(pi, 0xa7, afectrlCore2_save);
	write_phy_reg(pi, 0x8f, afectrlOverride_save);
	write_phy_reg(pi, 0xa5, afectrlOverride2_save);

	offset = (s16) pi->phy_tempsense_offset;

	return (s16) radio_temp[0] + offset;
}

static void wlc_phy_rssi_cal_nphy_rev3(struct brcms_phy *pi)
{
	u16 classif_state;
	u16 clip_state[2];
	u16 clip_off[] = { 0xffff, 0xffff };
	s32 target_code;
	u8 vcm, min_vcm;
	u8 vcm_final = 0;
	u8 result_idx;
	s32 poll_results[8][4] = {
		{0, 0, 0, 0},
		{0, 0, 0, 0},
		{0, 0, 0, 0},
		{0, 0, 0, 0},
		{0, 0, 0, 0},
		{0, 0, 0, 0},
		{0, 0, 0, 0},
		{0, 0, 0, 0}
	};
	s32 poll_result_core[4] = { 0, 0, 0, 0 };
	s32 min_d = NPHY_RSSICAL_MAXD, curr_d;
	s32 fine_digital_offset[4];
	s32 poll_results_min[4] = { 0, 0, 0, 0 };
	s32 min_poll;
	u8 vcm_level_max;
	u8 core;
	u8 wb_cnt;
	u8 rssi_type;
	u16 NPHY_Rfctrlintc1_save, NPHY_Rfctrlintc2_save;
	u16 NPHY_AfectrlOverride1_save, NPHY_AfectrlOverride2_save;
	u16 NPHY_AfectrlCore1_save, NPHY_AfectrlCore2_save;
	u16 NPHY_RfctrlOverride0_save, NPHY_RfctrlOverride1_save;
	u16 NPHY_RfctrlOverrideAux0_save, NPHY_RfctrlOverrideAux1_save;
	u16 NPHY_RfctrlCmd_save;
	u16 NPHY_RfctrlMiscReg1_save, NPHY_RfctrlMiscReg2_save;
	u16 NPHY_RfctrlRSSIOTHERS1_save, NPHY_RfctrlRSSIOTHERS2_save;
	u8 rxcore_state;
	u16 NPHY_REV7_RfctrlOverride3_save, NPHY_REV7_RfctrlOverride4_save;
	u16 NPHY_REV7_RfctrlOverride5_save, NPHY_REV7_RfctrlOverride6_save;
	u16 NPHY_REV7_RfctrlMiscReg3_save, NPHY_REV7_RfctrlMiscReg4_save;
	u16 NPHY_REV7_RfctrlMiscReg5_save, NPHY_REV7_RfctrlMiscReg6_save;

	NPHY_REV7_RfctrlOverride3_save =
		NPHY_REV7_RfctrlOverride4_save =
		NPHY_REV7_RfctrlOverride5_save =
		NPHY_REV7_RfctrlOverride6_save =
		NPHY_REV7_RfctrlMiscReg3_save =
		NPHY_REV7_RfctrlMiscReg4_save =
		NPHY_REV7_RfctrlMiscReg5_save =
		NPHY_REV7_RfctrlMiscReg6_save = 0;

	classif_state = wlc_phy_classifier_nphy(pi, 0, 0);
	wlc_phy_classifier_nphy(pi, (0x7 << 0), 4);
	wlc_phy_clip_det_nphy(pi, 0, clip_state);
	wlc_phy_clip_det_nphy(pi, 1, clip_off);

	NPHY_Rfctrlintc1_save = read_phy_reg(pi, 0x91);
	NPHY_Rfctrlintc2_save = read_phy_reg(pi, 0x92);
	NPHY_AfectrlOverride1_save = read_phy_reg(pi, 0x8f);
	NPHY_AfectrlOverride2_save = read_phy_reg(pi, 0xa5);
	NPHY_AfectrlCore1_save = read_phy_reg(pi, 0xa6);
	NPHY_AfectrlCore2_save = read_phy_reg(pi, 0xa7);
	NPHY_RfctrlOverride0_save = read_phy_reg(pi, 0xe7);
	NPHY_RfctrlOverride1_save = read_phy_reg(pi, 0xec);
	NPHY_RfctrlOverrideAux0_save = read_phy_reg(pi, 0xe5);
	NPHY_RfctrlOverrideAux1_save = read_phy_reg(pi, 0xe6);
	NPHY_RfctrlCmd_save = read_phy_reg(pi, 0x78);
	NPHY_RfctrlMiscReg1_save = read_phy_reg(pi, 0xf9);
	NPHY_RfctrlMiscReg2_save = read_phy_reg(pi, 0xfb);
	NPHY_RfctrlRSSIOTHERS1_save = read_phy_reg(pi, 0x7a);
	NPHY_RfctrlRSSIOTHERS2_save = read_phy_reg(pi, 0x7d);

	wlc_phy_rfctrlintc_override_nphy(pi, NPHY_RfctrlIntc_override_OFF, 0,
					 RADIO_MIMO_CORESEL_ALLRXTX);
	wlc_phy_rfctrlintc_override_nphy(pi, NPHY_RfctrlIntc_override_TRSW, 1,
					 RADIO_MIMO_CORESEL_ALLRXTX);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 0), 0, 0, 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 1), 1, 0, 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 7), 1, 0, 0);
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 6), 1, 0, 0);

	if (CHSPEC_IS5G(pi->radio_chanspec)) {
		wlc_phy_rfctrl_override_nphy(pi, (0x1 << 5), 0, 0, 0);
		wlc_phy_rfctrl_override_nphy(pi, (0x1 << 4), 1, 0, 0);
	} else {
		wlc_phy_rfctrl_override_nphy(pi, (0x1 << 4), 0, 0, 0);
		wlc_phy_rfctrl_override_nphy(pi, (0x1 << 5), 1, 0, 0);
	}

	rxcore_state = wlc_phy_rxcore_getstate_nphy(
		(struct brcms_phy_pub *) pi);

	vcm_level_max = 8;

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		if ((rxcore_state & (1 << core)) == 0)
			continue;

		wlc_phy_scale_offset_rssi_nphy(pi, 0x0, 0x0,
					       core ==
					       PHY_CORE_0 ?
					       RADIO_MIMO_CORESEL_CORE1 :
					       RADIO_MIMO_CORESEL_CORE2,
					       NPHY_RAIL_I, NPHY_RSSI_SEL_NB);
		wlc_phy_scale_offset_rssi_nphy(pi, 0x0, 0x0,
					       core ==
					       PHY_CORE_0 ?
					       RADIO_MIMO_CORESEL_CORE1 :
					       RADIO_MIMO_CORESEL_CORE2,
					       NPHY_RAIL_Q, NPHY_RSSI_SEL_NB);

		for (vcm = 0; vcm < vcm_level_max; vcm++) {
			mod_radio_reg(pi, RADIO_2056_RX_RSSI_MISC |
				      ((core ==
					PHY_CORE_0) ? RADIO_2056_RX0 :
				       RADIO_2056_RX1),
				      RADIO_2056_VCM_MASK,
				      vcm << RADIO_2056_RSSI_VCM_SHIFT);

			wlc_phy_poll_rssi_nphy(pi, NPHY_RSSI_SEL_NB,
					       &poll_results[vcm][0],
					       NPHY_RSSICAL_NPOLL);
		}

		for (result_idx = 0; result_idx < 4; result_idx++) {
			if ((core == result_idx / 2) &&
			    (result_idx % 2 == 0)) {
				min_d = NPHY_RSSICAL_MAXD;
				min_vcm = 0;
				min_poll =
					NPHY_RSSICAL_MAXREAD *
					NPHY_RSSICAL_NPOLL + 1;
				for (vcm = 0; vcm < vcm_level_max; vcm++) {
					curr_d =
						poll_results[vcm][result_idx] *
						poll_results[vcm][result_idx] +
						poll_results[vcm][result_idx +
								  1] *
						poll_results[vcm][result_idx +
								  1];
					if (curr_d < min_d) {
						min_d = curr_d;
						min_vcm = vcm;
					}
					if (poll_results[vcm][result_idx] <
					    min_poll)
						min_poll =
							poll_results[vcm]
							[result_idx];
				}
				vcm_final = min_vcm;
				poll_results_min[result_idx] = min_poll;
			}
		}

		mod_radio_reg(pi, RADIO_2056_RX_RSSI_MISC |
			      ((core ==
				PHY_CORE_0) ? RADIO_2056_RX0 :
			       RADIO_2056_RX1), RADIO_2056_VCM_MASK,
			      vcm_final << RADIO_2056_RSSI_VCM_SHIFT);

		for (result_idx = 0; result_idx < 4; result_idx++) {
			if (core == result_idx / 2) {
				fine_digital_offset[result_idx] =
					(NPHY_RSSICAL_NB_TARGET *
					 NPHY_RSSICAL_NPOLL) -
					poll_results[vcm_final][result_idx];
				if (fine_digital_offset[result_idx] < 0) {
					fine_digital_offset[result_idx] =
						abs(fine_digital_offset
						    [result_idx]);
					fine_digital_offset[result_idx] +=
						(NPHY_RSSICAL_NPOLL / 2);
					fine_digital_offset[result_idx] /=
						NPHY_RSSICAL_NPOLL;
					fine_digital_offset[result_idx] =
						-fine_digital_offset[
								    result_idx];
				} else {
					fine_digital_offset[result_idx] +=
						(NPHY_RSSICAL_NPOLL / 2);
					fine_digital_offset[result_idx] /=
						NPHY_RSSICAL_NPOLL;
				}

				if (poll_results_min[result_idx] ==
				    NPHY_RSSICAL_MAXREAD * NPHY_RSSICAL_NPOLL)
					fine_digital_offset[result_idx] =
						(NPHY_RSSICAL_NB_TARGET -
						 NPHY_RSSICAL_MAXREAD - 1);

				wlc_phy_scale_offset_rssi_nphy(
					pi, 0x0,
					(s8)
					fine_digital_offset
					[result_idx],
					(result_idx / 2 == 0) ?
					RADIO_MIMO_CORESEL_CORE1 :
					RADIO_MIMO_CORESEL_CORE2,
					(result_idx % 2 == 0) ?
					NPHY_RAIL_I : NPHY_RAIL_Q,
					NPHY_RSSI_SEL_NB);
			}
		}
	}

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		if ((rxcore_state & (1 << core)) == 0)
			continue;

		for (wb_cnt = 0; wb_cnt < 2; wb_cnt++) {
			if (wb_cnt == 0) {
				rssi_type = NPHY_RSSI_SEL_W1;
				target_code = NPHY_RSSICAL_W1_TARGET_REV3;
			} else {
				rssi_type = NPHY_RSSI_SEL_W2;
				target_code = NPHY_RSSICAL_W2_TARGET_REV3;
			}

			wlc_phy_scale_offset_rssi_nphy(pi, 0x0, 0x0,
						       core ==
						       PHY_CORE_0 ?
						       RADIO_MIMO_CORESEL_CORE1
						       :
						       RADIO_MIMO_CORESEL_CORE2,
						       NPHY_RAIL_I, rssi_type);
			wlc_phy_scale_offset_rssi_nphy(pi, 0x0, 0x0,
						       core ==
						       PHY_CORE_0 ?
						       RADIO_MIMO_CORESEL_CORE1
						       :
						       RADIO_MIMO_CORESEL_CORE2,
						       NPHY_RAIL_Q, rssi_type);

			wlc_phy_poll_rssi_nphy(pi, rssi_type, poll_result_core,
					       NPHY_RSSICAL_NPOLL);

			for (result_idx = 0; result_idx < 4; result_idx++) {
				if (core == result_idx / 2) {
					fine_digital_offset[result_idx] =
						(target_code *
						 NPHY_RSSICAL_NPOLL) -
						poll_result_core[result_idx];
					if (fine_digital_offset[result_idx] <
					    0) {
						fine_digital_offset[result_idx]
							= abs(
							    fine_digital_offset
							    [result_idx]);
						fine_digital_offset[result_idx]
							+= (NPHY_RSSICAL_NPOLL
							    / 2);
						fine_digital_offset[result_idx]
							/= NPHY_RSSICAL_NPOLL;
						fine_digital_offset[result_idx]
							= -fine_digital_offset
								[result_idx];
					} else {
						fine_digital_offset[result_idx]
							+= (NPHY_RSSICAL_NPOLL
							    / 2);
						fine_digital_offset[result_idx]
							/= NPHY_RSSICAL_NPOLL;
					}

					wlc_phy_scale_offset_rssi_nphy(
						pi, 0x0,
						(s8)
						fine_digital_offset
						[core *
						 2],
						(core == PHY_CORE_0) ?
						RADIO_MIMO_CORESEL_CORE1 :
						RADIO_MIMO_CORESEL_CORE2,
						(result_idx % 2 == 0) ?
						NPHY_RAIL_I :
						NPHY_RAIL_Q,
						rssi_type);
				}
			}
		}
	}

	write_phy_reg(pi, 0x91, NPHY_Rfctrlintc1_save);
	write_phy_reg(pi, 0x92, NPHY_Rfctrlintc2_save);

	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RESET2RX);

	mod_phy_reg(pi, 0xe7, (0x1 << 0), 1 << 0);
	mod_phy_reg(pi, 0x78, (0x1 << 0), 1 << 0);
	mod_phy_reg(pi, 0xe7, (0x1 << 0), 0);

	mod_phy_reg(pi, 0xec, (0x1 << 0), 1 << 0);
	mod_phy_reg(pi, 0x78, (0x1 << 1), 1 << 1);
	mod_phy_reg(pi, 0xec, (0x1 << 0), 0);

	write_phy_reg(pi, 0x8f, NPHY_AfectrlOverride1_save);
	write_phy_reg(pi, 0xa5, NPHY_AfectrlOverride2_save);
	write_phy_reg(pi, 0xa6, NPHY_AfectrlCore1_save);
	write_phy_reg(pi, 0xa7, NPHY_AfectrlCore2_save);
	write_phy_reg(pi, 0xe7, NPHY_RfctrlOverride0_save);
	write_phy_reg(pi, 0xec, NPHY_RfctrlOverride1_save);
	write_phy_reg(pi, 0xe5, NPHY_RfctrlOverrideAux0_save);
	write_phy_reg(pi, 0xe6, NPHY_RfctrlOverrideAux1_save);
	write_phy_reg(pi, 0x78, NPHY_RfctrlCmd_save);
	write_phy_reg(pi, 0xf9, NPHY_RfctrlMiscReg1_save);
	write_phy_reg(pi, 0xfb, NPHY_RfctrlMiscReg2_save);
	write_phy_reg(pi, 0x7a, NPHY_RfctrlRSSIOTHERS1_save);
	write_phy_reg(pi, 0x7d, NPHY_RfctrlRSSIOTHERS2_save);

	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		pi->rssical_cache.rssical_radio_regs_2G[0] =
			read_radio_reg(pi,
				       RADIO_2056_RX_RSSI_MISC |
				       RADIO_2056_RX0);
		pi->rssical_cache.rssical_radio_regs_2G[1] =
			read_radio_reg(pi,
				       RADIO_2056_RX_RSSI_MISC |
				       RADIO_2056_RX1);

		pi->rssical_cache.rssical_phyregs_2G[0] =
			read_phy_reg(pi, 0x1a6);
		pi->rssical_cache.rssical_phyregs_2G[1] =
			read_phy_reg(pi, 0x1ac);
		pi->rssical_cache.rssical_phyregs_2G[2] =
			read_phy_reg(pi, 0x1b2);
		pi->rssical_cache.rssical_phyregs_2G[3] =
			read_phy_reg(pi, 0x1b8);
		pi->rssical_cache.rssical_phyregs_2G[4] =
			read_phy_reg(pi, 0x1a4);
		pi->rssical_cache.rssical_phyregs_2G[5] =
			read_phy_reg(pi, 0x1aa);
		pi->rssical_cache.rssical_phyregs_2G[6] =
			read_phy_reg(pi, 0x1b0);
		pi->rssical_cache.rssical_phyregs_2G[7] =
			read_phy_reg(pi, 0x1b6);
		pi->rssical_cache.rssical_phyregs_2G[8] =
			read_phy_reg(pi, 0x1a5);
		pi->rssical_cache.rssical_phyregs_2G[9] =
			read_phy_reg(pi, 0x1ab);
		pi->rssical_cache.rssical_phyregs_2G[10] =
			read_phy_reg(pi, 0x1b1);
		pi->rssical_cache.rssical_phyregs_2G[11] =
			read_phy_reg(pi, 0x1b7);

		pi->nphy_rssical_chanspec_2G = pi->radio_chanspec;
	} else {
		pi->rssical_cache.rssical_radio_regs_5G[0] =
			read_radio_reg(pi,
				       RADIO_2056_RX_RSSI_MISC |
				       RADIO_2056_RX0);
		pi->rssical_cache.rssical_radio_regs_5G[1] =
			read_radio_reg(pi,
				       RADIO_2056_RX_RSSI_MISC |
				       RADIO_2056_RX1);

		pi->rssical_cache.rssical_phyregs_5G[0] =
			read_phy_reg(pi, 0x1a6);
		pi->rssical_cache.rssical_phyregs_5G[1] =
			read_phy_reg(pi, 0x1ac);
		pi->rssical_cache.rssical_phyregs_5G[2] =
			read_phy_reg(pi, 0x1b2);
		pi->rssical_cache.rssical_phyregs_5G[3] =
			read_phy_reg(pi, 0x1b8);
		pi->rssical_cache.rssical_phyregs_5G[4] =
			read_phy_reg(pi, 0x1a4);
		pi->rssical_cache.rssical_phyregs_5G[5] =
			read_phy_reg(pi, 0x1aa);
		pi->rssical_cache.rssical_phyregs_5G[6] =
			read_phy_reg(pi, 0x1b0);
		pi->rssical_cache.rssical_phyregs_5G[7] =
			read_phy_reg(pi, 0x1b6);
		pi->rssical_cache.rssical_phyregs_5G[8] =
			read_phy_reg(pi, 0x1a5);
		pi->rssical_cache.rssical_phyregs_5G[9] =
			read_phy_reg(pi, 0x1ab);
		pi->rssical_cache.rssical_phyregs_5G[10] =
			read_phy_reg(pi, 0x1b1);
		pi->rssical_cache.rssical_phyregs_5G[11] =
			read_phy_reg(pi, 0x1b7);

		pi->nphy_rssical_chanspec_5G = pi->radio_chanspec;
	}

	wlc_phy_classifier_nphy(pi, (0x7 << 0), classif_state);
	wlc_phy_clip_det_nphy(pi, 1, clip_state);
}

void wlc_phy_rssi_cal_nphy(struct brcms_phy *pi)
{
	wlc_phy_rssi_cal_nphy_rev3(pi);
}

int
wlc_phy_rssi_compute_nphy(struct brcms_phy *pi, struct d11rxhdr *rxh)
{
	s16 rxpwr, rxpwr0, rxpwr1;
	s16 phyRx2_l;

	rxpwr = 0;
	rxpwr0 = rxh->PhyRxStatus_1 & PRXS1_nphy_PWR0_MASK;
	rxpwr1 = (rxh->PhyRxStatus_1 & PRXS1_nphy_PWR1_MASK) >> 8;

	if (rxpwr0 > 127)
		rxpwr0 -= 256;
	if (rxpwr1 > 127)
		rxpwr1 -= 256;

	phyRx2_l = rxh->PhyRxStatus_2 & 0x00ff;
	if (phyRx2_l > 127)
		phyRx2_l -= 256;

	if (((rxpwr0 == 16) || (rxpwr0 == 32))) {
		rxpwr0 = rxpwr1;
		rxpwr1 = phyRx2_l;
	}

	if (pi->sh->rssi_mode == RSSI_ANT_MERGE_MAX)
		rxpwr = (rxpwr0 > rxpwr1) ? rxpwr0 : rxpwr1;
	else if (pi->sh->rssi_mode == RSSI_ANT_MERGE_MIN)
		rxpwr = (rxpwr0 < rxpwr1) ? rxpwr0 : rxpwr1;
	else if (pi->sh->rssi_mode == RSSI_ANT_MERGE_AVG)
		rxpwr = (rxpwr0 + rxpwr1) >> 1;

	return rxpwr;
}

static void
wlc_phy_loadsampletable_nphy(struct brcms_phy *pi, struct cordic_iq *tone_buf,
			     u16 num_samps)
{
	u16 t;
	u32 *data_buf = NULL;

	data_buf = kmalloc_array(num_samps, sizeof(u32), GFP_ATOMIC);
	if (data_buf == NULL)
		return;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	for (t = 0; t < num_samps; t++)
		data_buf[t] = ((((unsigned int)tone_buf[t].i) & 0x3ff) << 10) |
			      (((unsigned int)tone_buf[t].q) & 0x3ff);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_SAMPLEPLAY, num_samps, 0, 32,
				 data_buf);

	kfree(data_buf);

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static u16
wlc_phy_gen_load_samples_nphy(struct brcms_phy *pi, u32 f_kHz, u16 max_val,
			      u8 dac_test_mode)
{
	u8 phy_bw, is_phybw40;
	u16 num_samps, t, spur;
	s32 theta = 0, rot = 0;
	u32 tbl_len;
	struct cordic_iq *tone_buf = NULL;

	is_phybw40 = CHSPEC_IS40(pi->radio_chanspec);
	phy_bw = (is_phybw40 == 1) ? 40 : 20;
	tbl_len = (phy_bw << 3);

	if (dac_test_mode == 1) {
		spur = read_phy_reg(pi, 0x01);
		spur = (spur >> 15) & 1;
		phy_bw = (spur == 1) ? 82 : 80;
		phy_bw = (is_phybw40 == 1) ? (phy_bw << 1) : phy_bw;

		tbl_len = (phy_bw << 1);
	}

	tone_buf = kmalloc_array(tbl_len, sizeof(struct cordic_iq),
				 GFP_ATOMIC);
	if (tone_buf == NULL)
		return 0;

	num_samps = (u16) tbl_len;
	rot = ((f_kHz * 36) / phy_bw) / 100;
	theta = 0;

	for (t = 0; t < num_samps; t++) {
		tone_buf[t] = cordic_calc_iq(theta);

		theta += rot;

		tone_buf[t].q = (s32)CORDIC_FLOAT(tone_buf[t].q * max_val);
		tone_buf[t].i = (s32)CORDIC_FLOAT(tone_buf[t].i * max_val);
	}

	wlc_phy_loadsampletable_nphy(pi, tone_buf, num_samps);

	kfree(tone_buf);

	return num_samps;
}

static void
wlc_phy_runsamples_nphy(struct brcms_phy *pi, u16 num_samps, u16 loops,
			u16 wait, u8 iqmode, u8 dac_test_mode,
			bool modify_bbmult)
{
	u16 bb_mult;
	u8 phy_bw, sample_cmd;
	u16 orig_RfseqCoreActv;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	phy_bw = 20;
	if (CHSPEC_IS40(pi->radio_chanspec))
		phy_bw = 40;

	if ((pi->nphy_bb_mult_save & BB_MULT_VALID_MASK) == 0) {
		wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL, 1, 87, 16,
					&bb_mult);
		pi->nphy_bb_mult_save =
			BB_MULT_VALID_MASK | (bb_mult & BB_MULT_MASK);
	}

	if (modify_bbmult) {
		bb_mult = (phy_bw == 20) ? 100 : 71;
		bb_mult = (bb_mult << 8) + bb_mult;
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 1, 87, 16,
					 &bb_mult);
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);

	write_phy_reg(pi, 0xc6, num_samps - 1);

	if (loops != 0xffff)
		write_phy_reg(pi, 0xc4, loops - 1);
	else
		write_phy_reg(pi, 0xc4, loops);

	write_phy_reg(pi, 0xc5, wait);

	orig_RfseqCoreActv = read_phy_reg(pi, 0xa1);
	or_phy_reg(pi, 0xa1, NPHY_RfseqMode_CoreActv_override);
	if (iqmode) {
		and_phy_reg(pi, 0xc2, 0x7FFF);

		or_phy_reg(pi, 0xc2, 0x8000);
	} else {
		sample_cmd = (dac_test_mode == 1) ? 0x5 : 0x1;
		write_phy_reg(pi, 0xc3, sample_cmd);
	}

	SPINWAIT(((read_phy_reg(pi, 0xa4) & 0x1) == 1), 1000);

	write_phy_reg(pi, 0xa1, orig_RfseqCoreActv);
}

int
wlc_phy_tx_tone_nphy(struct brcms_phy *pi, u32 f_kHz, u16 max_val,
		     u8 iqmode, u8 dac_test_mode, bool modify_bbmult)
{
	u16 num_samps;
	u16 loops = 0xffff;
	u16 wait = 0;

	num_samps = wlc_phy_gen_load_samples_nphy(pi, f_kHz, max_val,
						  dac_test_mode);
	if (num_samps == 0)
		return -EBADE;

	wlc_phy_runsamples_nphy(pi, num_samps, loops, wait, iqmode,
				dac_test_mode, modify_bbmult);

	return 0;
}

void wlc_phy_stopplayback_nphy(struct brcms_phy *pi)
{
	u16 playback_status;
	u16 bb_mult;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	playback_status = read_phy_reg(pi, 0xc7);
	if (playback_status & 0x1)
		or_phy_reg(pi, 0xc3, NPHY_sampleCmd_STOP);
	else if (playback_status & 0x2)
		and_phy_reg(pi, 0xc2,
			    0xffff & ~NPHY_iqloCalCmdGctl_IQLO_CAL_EN);

	and_phy_reg(pi, 0xc3, (u16) ~(0x1 << 2));

	if ((pi->nphy_bb_mult_save & BB_MULT_VALID_MASK) != 0) {
		bb_mult = pi->nphy_bb_mult_save & BB_MULT_MASK;
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 1, 87, 16,
					 &bb_mult);

		pi->nphy_bb_mult_save = 0;
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static u32 *brcms_phy_get_tx_pwrctrl_tbl(struct brcms_phy *pi)
{
	u32 *tx_pwrctrl_tbl = NULL;
	uint phyrev = pi->pubpi.phy_rev;

	if (PHY_IPA(pi)) {
		tx_pwrctrl_tbl =
			wlc_phy_get_ipa_gaintbl_nphy(pi);
	} else {
		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			tx_pwrctrl_tbl = nphy_tpc_5GHz_txgain_rev5;
		} else {
			if (NREV_GE(phyrev, 5) &&
			   (pi->srom_fem2g.extpagain ==	3))
				tx_pwrctrl_tbl =
					nphy_tpc_txgain_HiPwrEPA;
			else
				tx_pwrctrl_tbl =
					nphy_tpc_txgain_rev3;
		}
	}
	return tx_pwrctrl_tbl;
}

struct nphy_txgains wlc_phy_get_tx_gain_nphy(struct brcms_phy *pi)
{
	u16 base_idx[2], curr_gain[2];
	u8 core_no;
	struct nphy_txgains target_gain;
	u32 *tx_pwrctrl_tbl = NULL;

	if (pi->nphy_txpwrctrl == PHY_TPC_HW_OFF) {
		if (pi->phyhang_avoid)
			wlc_phy_stay_in_carriersearch_nphy(pi, true);

		wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16,
					curr_gain);

		if (pi->phyhang_avoid)
			wlc_phy_stay_in_carriersearch_nphy(pi, false);

		for (core_no = 0; core_no < 2; core_no++) {
			target_gain.ipa[core_no] =
				curr_gain[core_no] & 0x000F;
			target_gain.pad[core_no] =
				((curr_gain[core_no] & 0x00F0) >> 4);
			target_gain.pga[core_no] =
				((curr_gain[core_no] & 0x0F00) >> 8);
			target_gain.txgm[core_no] =
				((curr_gain[core_no] & 0x7000) >> 12);
		}
	} else {
		base_idx[0] = (read_phy_reg(pi, 0x1ed) >> 8) & 0x7f;
		base_idx[1] = (read_phy_reg(pi, 0x1ee) >> 8) & 0x7f;
		for (core_no = 0; core_no < 2; core_no++) {
			tx_pwrctrl_tbl =
				brcms_phy_get_tx_pwrctrl_tbl(pi);
			target_gain.ipa[core_no] =
				(tx_pwrctrl_tbl
				 [base_idx[core_no]]
				 >> 16) & 0xf;
			target_gain.pad[core_no] =
				(tx_pwrctrl_tbl
				 [base_idx[core_no]]
				 >> 20) & 0xf;
			target_gain.pga[core_no] =
				(tx_pwrctrl_tbl
				 [base_idx[core_no]]
				 >> 24) & 0xf;
			target_gain.txgm[core_no] =
				(tx_pwrctrl_tbl
				[base_idx[core_no]]
				 >> 28) & 0x7;
		}
	}

	return target_gain;
}

static void
wlc_phy_iqcal_gainparams_nphy(struct brcms_phy *pi, u16 core_no,
			      struct nphy_txgains target_gain,
			      struct nphy_iqcal_params *params)
{
	params->txgm = target_gain.txgm[core_no];
	params->pga = target_gain.pga[core_no];
	params->pad = target_gain.pad[core_no];
	params->ipa = target_gain.ipa[core_no];
	params->cal_gain =
		((params->txgm << 12) | (params->pga << 8) |
		 (params->pad << 4) | (params->ipa));

	params->ncorr[0] = 0x79;
	params->ncorr[1] = 0x79;
	params->ncorr[2] = 0x79;
	params->ncorr[3] = 0x79;
	params->ncorr[4] = 0x79;
}

static void wlc_phy_txcal_radio_setup_nphy(struct brcms_phy *pi)
{
	u16 jtag_core, core;

	for (core = 0; core <= 1; core++) {
		jtag_core =
			(core ==
			 PHY_CORE_0) ? RADIO_2056_TX0 : RADIO_2056_TX1;

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 0] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TX_SSI_MASTER |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 1] =
			read_radio_reg(pi,
				       RADIO_2056_TX_IQCAL_VCM_HG |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 2] =
			read_radio_reg(pi,
				       RADIO_2056_TX_IQCAL_IDAC |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 3] =
			read_radio_reg(
				pi,
				RADIO_2056_TX_TSSI_VCM |
				jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 4] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TX_AMP_DET |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 5] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TX_SSI_MUX |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 6] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TSSIA | jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 7] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TSSIG | jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 8] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TSSI_MISC1 |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 9] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TSSI_MISC2 |
				       jtag_core);

		pi->tx_rx_cal_radio_saveregs[(core * 11) + 10] =
			read_radio_reg(pi,
				       RADIO_2056_TX_TSSI_MISC3 |
				       jtag_core);

		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			write_radio_reg(pi,
					RADIO_2056_TX_TX_SSI_MASTER |
					jtag_core, 0x0a);
			write_radio_reg(pi,
					RADIO_2056_TX_IQCAL_VCM_HG |
					jtag_core, 0x40);
			write_radio_reg(pi,
					RADIO_2056_TX_IQCAL_IDAC |
					jtag_core, 0x55);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_VCM |
					jtag_core, 0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TX_AMP_DET |
					jtag_core, 0x00);

			if (PHY_IPA(pi)) {
				write_radio_reg(
					pi,
					RADIO_2056_TX_TX_SSI_MUX
					| jtag_core, 0x4);
				write_radio_reg(pi,
						RADIO_2056_TX_TSSIA |
						jtag_core, 0x1);
			} else {
				write_radio_reg(
					pi,
					RADIO_2056_TX_TX_SSI_MUX
					| jtag_core, 0x00);
				write_radio_reg(pi,
						RADIO_2056_TX_TSSIA |
						jtag_core, 0x2f);
			}
			write_radio_reg(pi,
					RADIO_2056_TX_TSSIG | jtag_core,
					0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_MISC1 |
					jtag_core, 0x00);

			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_MISC2 |
					jtag_core, 0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_MISC3 |
					jtag_core, 0x00);
		} else {
			write_radio_reg(pi,
					RADIO_2056_TX_TX_SSI_MASTER |
					jtag_core, 0x06);
			write_radio_reg(pi,
					RADIO_2056_TX_IQCAL_VCM_HG |
					jtag_core, 0x40);
			write_radio_reg(pi,
					RADIO_2056_TX_IQCAL_IDAC |
					jtag_core, 0x55);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_VCM |
					jtag_core, 0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TX_AMP_DET |
					jtag_core, 0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSIA | jtag_core,
					0x00);

			if (PHY_IPA(pi)) {
				write_radio_reg(
					pi,
					RADIO_2056_TX_TX_SSI_MUX
					| jtag_core, 0x06);
				write_radio_reg(
					pi,
					RADIO_2056_TX_TSSIG
					| jtag_core,
					0x1);
			} else {
				write_radio_reg(
					pi,
					RADIO_2056_TX_TX_SSI_MUX
					| jtag_core, 0x00);
				write_radio_reg(pi,
						RADIO_2056_TX_TSSIG |
						jtag_core, 0x20);
			}

			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_MISC1 |
					jtag_core, 0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_MISC2 |
					jtag_core, 0x00);
			write_radio_reg(pi,
					RADIO_2056_TX_TSSI_MISC3 |
					jtag_core, 0x00);
		}
	}
}

static void wlc_phy_txcal_radio_cleanup_nphy(struct brcms_phy *pi)
{
	u16 jtag_core, core;

	for (core = 0; core <= 1; core++) {
		jtag_core = (core == PHY_CORE_0) ?
			     RADIO_2056_TX0 : RADIO_2056_TX1;

		write_radio_reg(pi,
				RADIO_2056_TX_TX_SSI_MASTER | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 0]);

		write_radio_reg(pi,
				RADIO_2056_TX_IQCAL_VCM_HG | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 1]);

		write_radio_reg(pi,
				RADIO_2056_TX_IQCAL_IDAC | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 2]);

		write_radio_reg(pi, RADIO_2056_TX_TSSI_VCM | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 3]);

		write_radio_reg(pi,
				RADIO_2056_TX_TX_AMP_DET | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 4]);

		write_radio_reg(pi,
				RADIO_2056_TX_TX_SSI_MUX | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 5]);

		write_radio_reg(pi, RADIO_2056_TX_TSSIA | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 6]);

		write_radio_reg(pi, RADIO_2056_TX_TSSIG | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 7]);

		write_radio_reg(pi,
				RADIO_2056_TX_TSSI_MISC1 | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 8]);

		write_radio_reg(pi,
				RADIO_2056_TX_TSSI_MISC2 | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 9]);

		write_radio_reg(pi,
				RADIO_2056_TX_TSSI_MISC3 | jtag_core,
				pi->
				tx_rx_cal_radio_saveregs[(core * 11) +
							 10]);
	}
}

static void wlc_phy_txcal_physetup_nphy(struct brcms_phy *pi)
{
	u16 val, mask;

	pi->tx_rx_cal_phy_saveregs[0] = read_phy_reg(pi, 0xa6);
	pi->tx_rx_cal_phy_saveregs[1] = read_phy_reg(pi, 0xa7);

	mask = ((0x3 << 8) | (0x3 << 10));
	val = (0x2 << 8);
	val |= (0x2 << 10);
	mod_phy_reg(pi, 0xa6, mask, val);
	mod_phy_reg(pi, 0xa7, mask, val);

	val = read_phy_reg(pi, 0x8f);
	pi->tx_rx_cal_phy_saveregs[2] = val;
	val |= ((0x1 << 9) | (0x1 << 10));
	write_phy_reg(pi, 0x8f, val);

	val = read_phy_reg(pi, 0xa5);
	pi->tx_rx_cal_phy_saveregs[3] = val;
	val |= ((0x1 << 9) | (0x1 << 10));
	write_phy_reg(pi, 0xa5, val);

	pi->tx_rx_cal_phy_saveregs[4] = read_phy_reg(pi, 0x01);
	mod_phy_reg(pi, 0x01, (0x1 << 15), 0);

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 3, 16,
				&val);
	pi->tx_rx_cal_phy_saveregs[5] = val;
	val = 0;
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 3, 16,
				 &val);

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 19, 16,
				&val);
	pi->tx_rx_cal_phy_saveregs[6] = val;
	val = 0;
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 19, 16,
				 &val);

	pi->tx_rx_cal_phy_saveregs[7] = read_phy_reg(pi, 0x91);
	pi->tx_rx_cal_phy_saveregs[8] = read_phy_reg(pi, 0x92);

	if (!(pi->use_int_tx_iqlo_cal_nphy))
		wlc_phy_rfctrlintc_override_nphy(
			pi,
			NPHY_RfctrlIntc_override_PA,
			1,
			RADIO_MIMO_CORESEL_CORE1
			|
			RADIO_MIMO_CORESEL_CORE2);
	else
		wlc_phy_rfctrlintc_override_nphy(
			pi,
			NPHY_RfctrlIntc_override_PA,
			0,
			RADIO_MIMO_CORESEL_CORE1
			|
			RADIO_MIMO_CORESEL_CORE2);

	wlc_phy_rfctrlintc_override_nphy(pi,
					 NPHY_RfctrlIntc_override_TRSW,
					 0x2, RADIO_MIMO_CORESEL_CORE1);
	wlc_phy_rfctrlintc_override_nphy(pi,
					 NPHY_RfctrlIntc_override_TRSW,
					 0x8, RADIO_MIMO_CORESEL_CORE2);

	pi->tx_rx_cal_phy_saveregs[9] = read_phy_reg(pi, 0x297);
	pi->tx_rx_cal_phy_saveregs[10] = read_phy_reg(pi, 0x29b);
	mod_phy_reg(pi, (0 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (0) << 0);

	mod_phy_reg(pi, (1 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (0) << 0);

	if (pi->use_int_tx_iqlo_cal_nphy
	    && !(pi->internal_tx_iqlo_cal_tapoff_intpa_nphy)) {
	}
}

static void wlc_phy_txcal_phycleanup_nphy(struct brcms_phy *pi)
{
	write_phy_reg(pi, 0xa6, pi->tx_rx_cal_phy_saveregs[0]);
	write_phy_reg(pi, 0xa7, pi->tx_rx_cal_phy_saveregs[1]);
	write_phy_reg(pi, 0x8f, pi->tx_rx_cal_phy_saveregs[2]);
	write_phy_reg(pi, 0xa5, pi->tx_rx_cal_phy_saveregs[3]);
	write_phy_reg(pi, 0x01, pi->tx_rx_cal_phy_saveregs[4]);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 3, 16,
				 &pi->tx_rx_cal_phy_saveregs[5]);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_AFECTRL, 1, 19, 16,
				 &pi->tx_rx_cal_phy_saveregs[6]);

	write_phy_reg(pi, 0x91, pi->tx_rx_cal_phy_saveregs[7]);
	write_phy_reg(pi, 0x92, pi->tx_rx_cal_phy_saveregs[8]);

	write_phy_reg(pi, 0x297, pi->tx_rx_cal_phy_saveregs[9]);
	write_phy_reg(pi, 0x29b, pi->tx_rx_cal_phy_saveregs[10]);

	wlc_phy_resetcca_nphy(pi);

	if (pi->use_int_tx_iqlo_cal_nphy
	    && !(pi->internal_tx_iqlo_cal_tapoff_intpa_nphy)) {
	}
}

void
wlc_phy_est_tonepwr_nphy(struct brcms_phy *pi, s32 *qdBm_pwrbuf, u8 num_samps)
{
	u16 tssi_reg;
	s32 temp, pwrindex[2];
	s32 idle_tssi[2];
	s32 rssi_buf[4];
	s32 tssival[2];
	u8 tssi_type;

	tssi_reg = read_phy_reg(pi, 0x1e9);

	temp = (s32) (tssi_reg & 0x3f);
	idle_tssi[0] = (temp <= 31) ? temp : (temp - 64);

	temp = (s32) ((tssi_reg >> 8) & 0x3f);
	idle_tssi[1] = (temp <= 31) ? temp : (temp - 64);

	tssi_type =
		CHSPEC_IS5G(pi->radio_chanspec) ?
		(u8)NPHY_RSSI_SEL_TSSI_5G : (u8)NPHY_RSSI_SEL_TSSI_2G;

	wlc_phy_poll_rssi_nphy(pi, tssi_type, rssi_buf, num_samps);

	tssival[0] = rssi_buf[0] / ((s32) num_samps);
	tssival[1] = rssi_buf[2] / ((s32) num_samps);

	pwrindex[0] = idle_tssi[0] - tssival[0] + 64;
	pwrindex[1] = idle_tssi[1] - tssival[1] + 64;

	if (pwrindex[0] < 0)
		pwrindex[0] = 0;
	else if (pwrindex[0] > 63)
		pwrindex[0] = 63;

	if (pwrindex[1] < 0)
		pwrindex[1] = 0;
	else if (pwrindex[1] > 63)
		pwrindex[1] = 63;

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_CORE1TXPWRCTL, 1,
				(u32) pwrindex[0], 32, &qdBm_pwrbuf[0]);
	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_CORE2TXPWRCTL, 1,
				(u32) pwrindex[1], 32, &qdBm_pwrbuf[1]);
}

static void wlc_phy_update_txcal_ladder_nphy(struct brcms_phy *pi, u16 core)
{
	int index;
	u32 bbmult_scale;
	u16 bbmult;
	u16 tblentry;

	static const struct nphy_txiqcal_ladder ladder_lo[] = {
		{3, 0}, {4, 0}, {6, 0}, {9, 0}, {13, 0}, {18, 0},
		{25, 0}, {25, 1}, {25, 2}, {25, 3}, {25, 4}, {25, 5},
		{25, 6}, {25, 7}, {35, 7}, {50, 7}, {71, 7}, {100, 7}
	};

	static const struct nphy_txiqcal_ladder ladder_iq[] = {
		{3, 0}, {4, 0}, {6, 0}, {9, 0}, {13, 0}, {18, 0},
		{25, 0}, {35, 0}, {50, 0}, {71, 0}, {100, 0}, {100, 1},
		{100, 2}, {100, 3}, {100, 4}, {100, 5}, {100, 6}, {100, 7}
	};

	bbmult = (core == PHY_CORE_0) ?
		 ((pi->nphy_txcal_bbmult >> 8) & 0xff) :
		 (pi->nphy_txcal_bbmult & 0xff);

	for (index = 0; index < 18; index++) {
		bbmult_scale = ladder_lo[index].percent * bbmult;
		bbmult_scale /= 100;

		tblentry =
			((bbmult_scale & 0xff) << 8) | ladder_lo[index].g_env;
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 1, index, 16,
					 &tblentry);

		bbmult_scale = ladder_iq[index].percent * bbmult;
		bbmult_scale /= 100;

		tblentry =
			((bbmult_scale & 0xff) << 8) | ladder_iq[index].g_env;
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 1, index + 32,
					 16, &tblentry);
	}
}

static u8 wlc_phy_txpwr_idx_cur_get_nphy(struct brcms_phy *pi, u8 core)
{
	u16 tmp;
	tmp = read_phy_reg(pi, ((core == PHY_CORE_0) ? 0x1ed : 0x1ee));

	tmp = (tmp & (0x7f << 8)) >> 8;
	return (u8) tmp;
}

static void
wlc_phy_txpwr_idx_cur_set_nphy(struct brcms_phy *pi, u8 idx0, u8 idx1)
{
	mod_phy_reg(pi, 0x1e7, (0x7f << 0), idx0);

	mod_phy_reg(pi, 0x222, (0xff << 0), idx1);
}

static u16 wlc_phy_ipa_get_bbmult_nphy(struct brcms_phy *pi)
{
	u16 m0m1;

	wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &m0m1);

	return m0m1;
}

static void wlc_phy_ipa_set_bbmult_nphy(struct brcms_phy *pi, u8 m0, u8 m1)
{
	u16 m0m1 = (u16) ((m0 << 8) | m1);

	wlc_phy_table_write_nphy(pi, 15, 1, 87, 16, &m0m1);
	wlc_phy_table_write_nphy(pi, 15, 1, 95, 16, &m0m1);
}

static void
wlc_phy_papd_cal_setup_nphy(struct brcms_phy *pi,
			    struct nphy_papd_restore_state *state, u8 core)
{
	s32 tone_freq;
	u8 off_core;

	off_core = core ^ 0x1;
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 12), 0, 0x3, 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 3), 1, 0, 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 0), 0, 0x3, 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 2), 1, 0x3, 0);
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 1), 1, 0x3, 0);

	state->afectrl[core] = read_phy_reg(pi, (core == PHY_CORE_0) ?
					    0xa6 : 0xa7);
	state->afeoverride[core] =
		read_phy_reg(pi, (core == PHY_CORE_0) ? 0x8f : 0xa5);

	mod_phy_reg(pi, ((core == PHY_CORE_0) ? 0xa6 : 0xa7),
		    (0x1 << 0) | (0x1 << 1) | (0x1 << 2), 0);
	mod_phy_reg(pi, ((core == PHY_CORE_0) ? 0x8f :
			 0xa5),
		    (0x1 << 0) |
		    (0x1 << 1) |
		    (0x1 << 2), (0x1 << 0) | (0x1 << 1) | (0x1 << 2));

	state->vga_master[core] =
		READ_RADIO_REG2(pi, RADIO_2056, RX, core, VGA_MASTER);
	WRITE_RADIO_REG2(pi, RADIO_2056, RX, core, VGA_MASTER, 0x2b);
	if (CHSPEC_IS2G(pi->radio_chanspec)) {
		state->fbmix[core] =
			READ_RADIO_REG2(pi, RADIO_2056, RX, core,
					TXFBMIX_G);
		state->intpa_master[core] =
			READ_RADIO_REG2(pi, RADIO_2056, TX, core,
					INTPAG_MASTER);

		WRITE_RADIO_REG2(pi, RADIO_2056, RX, core, TXFBMIX_G,
				 0x03);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
				 INTPAG_MASTER, 0x04);
	} else {
		state->fbmix[core] =
			READ_RADIO_REG2(pi, RADIO_2056, RX, core,
					TXFBMIX_A);
		state->intpa_master[core] =
			READ_RADIO_REG2(pi, RADIO_2056, TX, core,
					INTPAA_MASTER);

		WRITE_RADIO_REG2(pi, RADIO_2056, RX, core, TXFBMIX_A,
				 0x03);
		WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
				 INTPAA_MASTER, 0x04);
	}

	tone_freq = 4000;

	wlc_phy_tx_tone_nphy(pi, tone_freq, 181, 0, 0, false);

	mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (1) << 0);

	mod_phy_reg(pi, (off_core == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (0) << 0);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 3), 0, 0x3, 0);
}

static void
wlc_phy_papd_cal_cleanup_nphy(struct brcms_phy *pi,
			      struct nphy_papd_restore_state *state)
{
	u8 core;

	wlc_phy_stopplayback_nphy(pi);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 12), 0, 0x3, 1);
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 13), 0, 0x3, 1);
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 0), 0, 0x3, 1);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 2), 0, 0x3, 1);
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 1), 0, 0x3, 1);

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		WRITE_RADIO_REG2(pi, RADIO_2056, RX, core, VGA_MASTER,
				 state->vga_master[core]);
		if (CHSPEC_IS2G(pi->radio_chanspec)) {
			WRITE_RADIO_REG2(pi, RADIO_2056, RX, core,
					 TXFBMIX_G, state->fbmix[core]);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAG_MASTER,
					 state->intpa_master[core]);
		} else {
			WRITE_RADIO_REG2(pi, RADIO_2056, RX, core,
					 TXFBMIX_A, state->fbmix[core]);
			WRITE_RADIO_REG2(pi, RADIO_2056, TX, core,
					 INTPAA_MASTER,
					 state->intpa_master[core]);
		}

		write_phy_reg(pi, (core == PHY_CORE_0) ?
			      0xa6 : 0xa7, state->afectrl[core]);
		write_phy_reg(pi, (core == PHY_CORE_0) ? 0x8f :
			      0xa5, state->afeoverride[core]);
	}

	wlc_phy_ipa_set_bbmult_nphy(pi, (state->mm >> 8) & 0xff,
				    (state->mm & 0xff));

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 3), 0, 0x3, 1);
}

static void
wlc_phy_a1_nphy(struct brcms_phy *pi, u8 core, u32 winsz, u32 start,
		u32 end)
{
	u32 *buf, *src, *dst, sz;

	sz = end - start + 1;

	buf = kmalloc(2 * sizeof(u32) * NPHY_PAPD_EPS_TBL_SIZE, GFP_ATOMIC);
	if (NULL == buf)
		return;

	src = buf;
	dst = buf + NPHY_PAPD_EPS_TBL_SIZE;

	wlc_phy_table_read_nphy(pi,
				(core ==
				 PHY_CORE_0 ? NPHY_TBL_ID_EPSILONTBL0 :
				 NPHY_TBL_ID_EPSILONTBL1),
				NPHY_PAPD_EPS_TBL_SIZE, 0, 32, src);

	do {
		u32 phy_a1, phy_a2;
		s32 phy_a3, phy_a4, phy_a5, phy_a6, phy_a7;

		phy_a1 = end - min(end, (winsz >> 1));
		phy_a2 = min_t(u32, NPHY_PAPD_EPS_TBL_SIZE - 1,
			       end + (winsz >> 1));
		phy_a3 = phy_a2 - phy_a1 + 1;
		phy_a6 = 0;
		phy_a7 = 0;

		do {
			wlc_phy_papd_decode_epsilon(src[phy_a2], &phy_a4,
						    &phy_a5);
			phy_a6 += phy_a4;
			phy_a7 += phy_a5;
		} while (phy_a2-- != phy_a1);

		phy_a6 /= phy_a3;
		phy_a7 /= phy_a3;
		dst[end] = ((u32) phy_a7 << 13) | ((u32) phy_a6 & 0x1fff);
	} while (end-- != start);

	wlc_phy_table_write_nphy(pi,
				 (core ==
				  PHY_CORE_0) ? NPHY_TBL_ID_EPSILONTBL0 :
				 NPHY_TBL_ID_EPSILONTBL1, sz, start, 32, dst);

	kfree(buf);
}

static void
wlc_phy_a2_nphy(struct brcms_phy *pi, struct nphy_ipa_txcalgains *txgains,
		enum phy_cal_mode cal_mode, u8 core)
{
	u16 phy_a1, phy_a2, phy_a3;
	u16 phy_a4, phy_a5;
	u8 phy_a7, m[2];
	u32 phy_a8 = 0;

	phy_a7 = (core == PHY_CORE_0) ? 1 : 0;

	if (txgains) {
		if (txgains->useindex) {
			phy_a4 = 15 - ((txgains->index) >> 3);
			if (CHSPEC_IS2G(pi->radio_chanspec)) {
				if (NREV_GE(pi->pubpi.phy_rev, 6) &&
				    pi->sh->chip == BCMA_CHIP_ID_BCM47162) {
					phy_a5 = 0x10f7 | (phy_a4 << 8);
				} else {
					phy_a5 = 0x00f7 | (phy_a4 << 8);
				}
			} else {
				phy_a5 = 0x70f7 | (phy_a4 << 8);
			}
			wlc_phy_rfctrl_override_nphy(pi,
						     (0x1 << 13),
						     phy_a5,
						     (1 << core), 0);
		} else {
			wlc_phy_rfctrl_override_nphy(pi,
						     (0x1 << 13),
						     0x5bf7,
						     (1 << core), 0);
		}
	}

	if (CHSPEC_IS2G(pi->radio_chanspec))
		m[core] = (pi->bw == WL_CHANSPEC_BW_40) ? 45 : 64;
	else
		m[core] = (pi->bw == WL_CHANSPEC_BW_40) ? 75 : 107;

	m[phy_a7] = 0;
	wlc_phy_ipa_set_bbmult_nphy(pi, m[0], m[1]);

	phy_a2 = 63;

	if (cal_mode == CAL_FULL) {
		phy_a1 = 25;
		phy_a3 = 25;
	} else if (cal_mode == CAL_SOFT) {
		phy_a1 = 25;
		phy_a3 = 25;
	} else if (cal_mode == CAL_GCTRL) {
		phy_a1 = 63;
		phy_a3 = 25;
	} else {
		phy_a1 = 25;
		phy_a3 = 25;
	}

	mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (1) << 0);

	mod_phy_reg(pi, (phy_a7 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (0) << 0);

	mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0x1 << 13), (1) << 13);

	mod_phy_reg(pi, (phy_a7 == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0x1 << 13), (0) << 13);

	write_phy_reg(pi, 0x2a1, 0x20);
	write_phy_reg(pi, 0x2a2, 0x60);

	mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0xf << 4), (9) << 4);

	mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0xf << 8), (9) << 8);

	mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0xf << 0), (0x2) << 0);

	write_phy_reg(pi, 0x2e5, 0x20);

	mod_phy_reg(pi, 0x2a0, (0x3f << 0), (phy_a3) << 0);

	mod_phy_reg(pi, 0x29f, (0x3f << 0), (phy_a1) << 0);

	mod_phy_reg(pi, 0x29f, (0x3f << 8), (phy_a2) << 8);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 3), 1, 0x3, 0);

	write_phy_reg(pi, 0x2be, 1);
	SPINWAIT(read_phy_reg(pi, 0x2be), 10 * 1000 * 1000);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 3), 0, 0x3, 0);

	wlc_phy_table_write_nphy(pi,
				 (core ==
				  PHY_CORE_0) ? NPHY_TBL_ID_EPSILONTBL0
				 : NPHY_TBL_ID_EPSILONTBL1, 1, phy_a3,
				 32, &phy_a8);

	if (cal_mode != CAL_GCTRL)
		wlc_phy_a1_nphy(pi, core, 5, 0, 40);
}

static u8 wlc_phy_a3_nphy(struct brcms_phy *pi, u8 start_gain, u8 core)
{
	int phy_a1;
	int phy_a2;
	bool phy_a3;
	struct nphy_ipa_txcalgains phy_a4;
	bool phy_a5 = false;
	bool phy_a6 = true;
	s32 phy_a7, phy_a8;
	u32 phy_a9;
	int phy_a10;
	int phy_a12;

	phy_a4.useindex = true;
	phy_a12 = start_gain;

	phy_a2 = 10;
	phy_a1 = 8;
	for (phy_a10 = 0; phy_a10 < phy_a2; phy_a10++) {
		phy_a4.index = (u8) phy_a12;
		wlc_phy_a2_nphy(pi, &phy_a4, CAL_GCTRL, core);

		wlc_phy_table_read_nphy(pi,
					(core ==
					 PHY_CORE_0 ?
					 NPHY_TBL_ID_EPSILONTBL0 :
					 NPHY_TBL_ID_EPSILONTBL1), 1,
					63, 32, &phy_a9);

		wlc_phy_papd_decode_epsilon(phy_a9, &phy_a7, &phy_a8);

		phy_a3 = ((phy_a7 == 4095) || (phy_a7 == -4096) ||
			  (phy_a8 == 4095) || (phy_a8 == -4096));

		if (!phy_a6 && (phy_a3 != phy_a5)) {
			if (!phy_a3)
				phy_a12 -= (u8) phy_a1;
			break;
		}

		if (phy_a3)
			phy_a12 += (u8) phy_a1;
		else
			phy_a12 -= (u8) phy_a1;

		if ((phy_a12 < 0) || (phy_a12 > 127)) {
			if (phy_a12 < 0)
				phy_a12 = 0;
			else
				phy_a12 = 127;
			break;
		}

		phy_a6 = false;
		phy_a5 = phy_a3;
	}

	return (u8) phy_a12;
}

static void wlc_phy_a4(struct brcms_phy *pi, bool full_cal)
{
	struct nphy_ipa_txcalgains phy_b1[2];
	struct nphy_papd_restore_state phy_b2;
	bool phy_b3;
	u8 phy_b4;
	u8 phy_b5;
	s16 phy_b6, phy_b7, phy_b8;
	u16 phy_b9;
	s16 phy_b10, phy_b11, phy_b12;

	phy_b11 = 0;
	phy_b12 = 0;
	phy_b7 = 0;
	phy_b8 = 0;
	phy_b6 = 0;

	if (pi->nphy_papd_skip == 1)
		return;

	phy_b3 = (0 == (bcma_read32(pi->d11core, D11REGOFFS(maccontrol)) &
			MCTL_EN_MAC));
	if (!phy_b3)
		wlapi_suspend_mac_and_wait(pi->sh->physhim);

	wlc_phy_stay_in_carriersearch_nphy(pi, true);

	pi->nphy_force_papd_cal = false;

	for (phy_b5 = 0; phy_b5 < pi->pubpi.phy_corenum; phy_b5++)
		pi->nphy_papd_tx_gain_at_last_cal[phy_b5] =
			wlc_phy_txpwr_idx_cur_get_nphy(pi, phy_b5);

	pi->nphy_papd_last_cal = pi->sh->now;
	pi->nphy_papd_recal_counter++;

	phy_b4 = pi->nphy_txpwrctrl;
	wlc_phy_txpwrctrl_enable_nphy(pi, PHY_TPC_HW_OFF);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_SCALARTBL0, 64, 0, 32,
				 nphy_papd_scaltbl);
	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_SCALARTBL1, 64, 0, 32,
				 nphy_papd_scaltbl);

	phy_b9 = read_phy_reg(pi, 0x01);
	mod_phy_reg(pi, 0x01, (0x1 << 15), 0);

	for (phy_b5 = 0; phy_b5 < pi->pubpi.phy_corenum; phy_b5++) {
		s32 i, val = 0;
		for (i = 0; i < 64; i++)
			wlc_phy_table_write_nphy(pi,
						 ((phy_b5 ==
						   PHY_CORE_0) ?
						  NPHY_TBL_ID_EPSILONTBL0 :
						  NPHY_TBL_ID_EPSILONTBL1), 1,
						 i, 32, &val);
	}

	wlc_phy_ipa_restore_tx_digi_filts_nphy(pi);

	phy_b2.mm = wlc_phy_ipa_get_bbmult_nphy(pi);
	for (phy_b5 = 0; phy_b5 < pi->pubpi.phy_corenum; phy_b5++) {
		wlc_phy_papd_cal_setup_nphy(pi, &phy_b2, phy_b5);

		phy_b1[phy_b5].useindex = true;
		phy_b1[phy_b5].index = 16;
		phy_b1[phy_b5].index =
			wlc_phy_a3_nphy(pi, phy_b1[phy_b5].index,
					phy_b5);

		pi->nphy_papd_cal_gain_index[phy_b5] =
			15 - ((phy_b1[phy_b5].index) >> 3);

		switch (pi->nphy_papd_cal_type) {
		case 0:
			wlc_phy_a2_nphy(pi, &phy_b1[phy_b5], CAL_FULL, phy_b5);
			break;
		case 1:
			wlc_phy_a2_nphy(pi, &phy_b1[phy_b5], CAL_SOFT, phy_b5);
			break;
		}
	}

	wlc_phy_papd_cal_cleanup_nphy(pi, &phy_b2);

	for (phy_b5 = 0; phy_b5 < pi->pubpi.phy_corenum; phy_b5++) {
		int eps_offset = 0;

		eps_offset = 2;

		phy_b7 = 15 - ((phy_b1[phy_b5].index) >> 3);

		if (CHSPEC_IS2G(pi->radio_chanspec)) {
			phy_b11 =
				-(nphy_papd_pga_gain_delta_ipa_2g[
					  phy_b7] +
				  1) / 2;
			phy_b10 = 0;
		} else {
			phy_b11 =
				-(nphy_papd_pga_gain_delta_ipa_5g[
					  phy_b7] +
				  1) / 2;
			phy_b10 = -9;
		}

		phy_b6 = -60 + 27 + eps_offset + phy_b11 + phy_b10;

		mod_phy_reg(pi, (phy_b5 == PHY_CORE_0) ? 0x298 :
			    0x29c, (0x1ff << 7), (phy_b6) << 7);

		pi->nphy_papd_epsilon_offset[phy_b5] = phy_b6;
	}

	mod_phy_reg(pi, (0 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (NPHY_PAPD_COMP_ON) << 0);

	mod_phy_reg(pi, (1 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (NPHY_PAPD_COMP_ON) << 0);

	mod_phy_reg(pi, (0 == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0x1 << 13), (0) << 13);

	mod_phy_reg(pi, (1 == PHY_CORE_0) ? 0x2a3 :
		    0x2a4, (0x1 << 13), (0) << 13);
	pi->nphy_papdcomp = NPHY_PAPD_COMP_ON;

	write_phy_reg(pi, 0x01, phy_b9);

	wlc_phy_ipa_set_tx_digi_filts_nphy(pi);

	wlc_phy_txpwrctrl_enable_nphy(pi, phy_b4);
	if (phy_b4 == PHY_TPC_HW_OFF) {
		wlc_phy_txpwr_index_nphy(pi, (1 << 0),
					 (s8) (pi->nphy_txpwrindex[0].
					       index_internal), false);
		wlc_phy_txpwr_index_nphy(pi, (1 << 1),
					 (s8) (pi->nphy_txpwrindex[1].
					       index_internal), false);
	}

	wlc_phy_stay_in_carriersearch_nphy(pi, false);

	if (!phy_b3)
		wlapi_enable_mac(pi->sh->physhim);
}

void wlc_phy_cal_perical_nphy_run(struct brcms_phy *pi, u8 caltype)
{
	struct nphy_txgains target_gain;
	u8 tx_pwr_ctrl_state;
	bool fullcal = true;
	bool restore_tx_gain = false;
	bool mphase;

	if (PHY_MUTED(pi))
		return;

	if (caltype == PHY_PERICAL_AUTO)
		fullcal = (pi->radio_chanspec != pi->nphy_txiqlocal_chanspec);
	else if (caltype == PHY_PERICAL_PARTIAL)
		fullcal = false;

	if (pi->cal_type_override != PHY_PERICAL_AUTO)
		fullcal =
			(pi->cal_type_override ==
			 PHY_PERICAL_FULL) ? true : false;

	if (pi->mphase_cal_phase_id > MPHASE_CAL_STATE_INIT) {
		if (pi->nphy_txiqlocal_chanspec != pi->radio_chanspec)
			wlc_phy_cal_perical_mphase_restart(pi);
	}

	if (pi->mphase_cal_phase_id == MPHASE_CAL_STATE_RXCAL)
		wlapi_bmac_write_shm(pi->sh->physhim, M_CTS_DURATION, 10000);

	wlapi_suspend_mac_and_wait(pi->sh->physhim);

	wlc_phyreg_enter((struct brcms_phy_pub *) pi);

	if ((pi->mphase_cal_phase_id == MPHASE_CAL_STATE_IDLE) ||
	    (pi->mphase_cal_phase_id == MPHASE_CAL_STATE_INIT)) {
		pi->nphy_cal_orig_pwr_idx[0] =
			(u8) ((read_phy_reg(pi, 0x1ed) >> 8) & 0x7f);
		pi->nphy_cal_orig_pwr_idx[1] =
			(u8) ((read_phy_reg(pi, 0x1ee) >> 8) & 0x7f);

		if (pi->nphy_txpwrctrl != PHY_TPC_HW_OFF) {
			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_RFSEQ, 2,
						0x110, 16,
						pi->nphy_cal_orig_tx_gain);
		} else {
			pi->nphy_cal_orig_tx_gain[0] = 0;
			pi->nphy_cal_orig_tx_gain[1] = 0;
		}
	}
	target_gain = wlc_phy_get_tx_gain_nphy(pi);
	tx_pwr_ctrl_state = pi->nphy_txpwrctrl;
	wlc_phy_txpwrctrl_enable_nphy(pi, PHY_TPC_HW_OFF);

	if (pi->antsel_type == ANTSEL_2x3)
		wlc_phy_antsel_init((struct brcms_phy_pub *) pi, true);

	mphase = (pi->mphase_cal_phase_id != MPHASE_CAL_STATE_IDLE);
	if (!mphase) {
		wlc_phy_precal_txgain_nphy(pi);
		pi->nphy_cal_target_gain = wlc_phy_get_tx_gain_nphy(pi);
		restore_tx_gain = true;

		target_gain = pi->nphy_cal_target_gain;
		if (0 ==
		    wlc_phy_cal_txiqlo_nphy(pi, target_gain, fullcal,
					    mphase)) {
			if (PHY_IPA(pi))
				wlc_phy_a4(pi, true);

			wlc_phyreg_exit((struct brcms_phy_pub *) pi);
			wlapi_enable_mac(pi->sh->physhim);
			wlapi_bmac_write_shm(pi->sh->physhim, M_CTS_DURATION,
					     10000);
			wlapi_suspend_mac_and_wait(pi->sh->physhim);
			wlc_phyreg_enter((struct brcms_phy_pub *) pi);

			if (0 == wlc_phy_cal_rxiq_nphy(pi, target_gain,
					(pi->first_cal_after_assoc ||
					(pi->cal_type_override ==
					 PHY_PERICAL_FULL)) ? 2 : 0, false)) {
				wlc_phy_savecal_nphy(pi);

				wlc_phy_txpwrctrl_coeff_setup_nphy(pi);

				pi->nphy_perical_last = pi->sh->now;
			}
		}
		if (caltype != PHY_PERICAL_AUTO)
			wlc_phy_rssi_cal_nphy(pi);

		if (pi->first_cal_after_assoc
		    || (pi->cal_type_override == PHY_PERICAL_FULL)) {
			pi->first_cal_after_assoc = false;
			wlc_phy_txpwrctrl_idle_tssi_nphy(pi);
			wlc_phy_txpwrctrl_pwr_setup_nphy(pi);
		}

		wlc_phy_radio205x_vcocal_nphy(pi);
	} else {
		switch (pi->mphase_cal_phase_id) {
		case MPHASE_CAL_STATE_INIT:
			pi->nphy_perical_last = pi->sh->now;
			pi->nphy_txiqlocal_chanspec = pi->radio_chanspec;

			wlc_phy_precal_txgain_nphy(pi);

			pi->nphy_cal_target_gain = wlc_phy_get_tx_gain_nphy(pi);
			pi->mphase_cal_phase_id++;
			break;

		case MPHASE_CAL_STATE_TXPHASE0:
		case MPHASE_CAL_STATE_TXPHASE1:
		case MPHASE_CAL_STATE_TXPHASE2:
		case MPHASE_CAL_STATE_TXPHASE3:
		case MPHASE_CAL_STATE_TXPHASE4:
		case MPHASE_CAL_STATE_TXPHASE5:
			if ((pi->radar_percal_mask & 0x10) != 0)
				pi->nphy_rxcal_active = true;

			if (wlc_phy_cal_txiqlo_nphy
				    (pi, pi->nphy_cal_target_gain, fullcal,
				    true) != 0) {
				wlc_phy_cal_perical_mphase_reset(pi);
				break;
			}

			pi->mphase_cal_phase_id++;
			break;

		case MPHASE_CAL_STATE_PAPDCAL:
			if ((pi->radar_percal_mask & 0x2) != 0)
				pi->nphy_rxcal_active = true;

			if (PHY_IPA(pi))
				wlc_phy_a4(pi, true);

			pi->mphase_cal_phase_id++;
			break;

		case MPHASE_CAL_STATE_RXCAL:
			if ((pi->radar_percal_mask & 0x1) != 0)
				pi->nphy_rxcal_active = true;
			if (wlc_phy_cal_rxiq_nphy(pi, target_gain,
						  (pi->first_cal_after_assoc ||
						   (pi->cal_type_override ==
						    PHY_PERICAL_FULL)) ? 2 : 0,
						  false) == 0)
				wlc_phy_savecal_nphy(pi);

			pi->mphase_cal_phase_id++;
			break;

		case MPHASE_CAL_STATE_RSSICAL:
			if ((pi->radar_percal_mask & 0x4) != 0)
				pi->nphy_rxcal_active = true;
			wlc_phy_txpwrctrl_coeff_setup_nphy(pi);
			wlc_phy_rssi_cal_nphy(pi);

			wlc_phy_radio205x_vcocal_nphy(pi);

			restore_tx_gain = true;

			if (pi->first_cal_after_assoc)
				pi->mphase_cal_phase_id++;
			else
				wlc_phy_cal_perical_mphase_reset(pi);

			break;

		case MPHASE_CAL_STATE_IDLETSSI:
			if ((pi->radar_percal_mask & 0x8) != 0)
				pi->nphy_rxcal_active = true;

			if (pi->first_cal_after_assoc) {
				pi->first_cal_after_assoc = false;
				wlc_phy_txpwrctrl_idle_tssi_nphy(pi);
				wlc_phy_txpwrctrl_pwr_setup_nphy(pi);
			}

			wlc_phy_cal_perical_mphase_reset(pi);
			break;

		default:
			wlc_phy_cal_perical_mphase_reset(pi);
			break;
		}
	}

	if (restore_tx_gain) {
		if (tx_pwr_ctrl_state != PHY_TPC_HW_OFF) {
			wlc_phy_txpwr_index_nphy(pi, 1,
						 pi->
						 nphy_cal_orig_pwr_idx
						 [0], false);
			wlc_phy_txpwr_index_nphy(pi, 2,
						 pi->
						 nphy_cal_orig_pwr_idx
						 [1], false);

			pi->nphy_txpwrindex[0].index = -1;
			pi->nphy_txpwrindex[1].index = -1;
		} else {
			wlc_phy_txpwr_index_nphy(pi, (1 << 0),
						 (s8) (pi->
						       nphy_txpwrindex
						       [0].
						       index_internal),
						 false);
			wlc_phy_txpwr_index_nphy(pi, (1 << 1),
						 (s8) (pi->
						       nphy_txpwrindex
						       [1].
						       index_internal),
						 false);
		}
	}

	wlc_phy_txpwrctrl_enable_nphy(pi, tx_pwr_ctrl_state);
	wlc_phyreg_exit((struct brcms_phy_pub *) pi);
	wlapi_enable_mac(pi->sh->physhim);
}

int
wlc_phy_cal_txiqlo_nphy(struct brcms_phy *pi, struct nphy_txgains target_gain,
			bool fullcal, bool mphase)
{
	u16 val;
	u16 tbl_buf[11];
	u8 cal_cnt;
	u16 cal_cmd;
	u8 num_cals, max_cal_cmds;
	u16 core_no, cal_type;
	u16 diq_start = 0;
	u8 phy_bw;
	u16 max_val;
	u16 tone_freq;
	u16 gain_save[2];
	u16 cal_gain[2];
	struct nphy_iqcal_params cal_params[2];
	u32 tbl_len;
	const void *tbl_ptr;
	bool ladder_updated[2];
	u8 mphase_cal_lastphase = 0;
	int bcmerror = 0;
	bool phyhang_avoid_state = false;

	static const u16 tbl_tx_iqlo_cal_cmds_fullcal[] = {
		0x8123, 0x8264, 0x8086, 0x8245, 0x8056,
		0x9123, 0x9264, 0x9086, 0x9245, 0x9056
	};

	static const u16 tbl_tx_iqlo_cal_cmds_recal[] = {
		0x8101, 0x8253, 0x8053, 0x8234, 0x8034,
		0x9101, 0x9253, 0x9053, 0x9234, 0x9034
	};

	static const u16 tbl_tx_iqlo_cal_startcoefs_nphyrev3[] = {
		0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
		0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
		0x0000
	};

	static const u16 tbl_tx_iqlo_cal_cmds_fullcal_nphyrev3[] = {
		0x8434, 0x8334, 0x8084, 0x8267, 0x8056, 0x8234,
		0x9434, 0x9334, 0x9084, 0x9267, 0x9056, 0x9234
	};

	static const u16 tbl_tx_iqlo_cal_cmds_recal_nphyrev3[] = {
		0x8423, 0x8323, 0x8073, 0x8256, 0x8045, 0x8223,
		0x9423, 0x9323, 0x9073, 0x9256, 0x9045, 0x9223
	};

	wlc_phy_stay_in_carriersearch_nphy(pi, true);

	phyhang_avoid_state = pi->phyhang_avoid;
	pi->phyhang_avoid = false;

	if (CHSPEC_IS40(pi->radio_chanspec))
		phy_bw = 40;
	else
		phy_bw = 20;

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16, gain_save);

	for (core_no = 0; core_no <= 1; core_no++) {
		wlc_phy_iqcal_gainparams_nphy(pi, core_no, target_gain,
					      &cal_params[core_no]);
		cal_gain[core_no] = cal_params[core_no].cal_gain;
	}

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16, cal_gain);

	wlc_phy_txcal_radio_setup_nphy(pi);

	wlc_phy_txcal_physetup_nphy(pi);

	ladder_updated[0] = ladder_updated[1] = false;

	write_phy_reg(pi, 0xc2, 0x8aa9);

	max_val = 250;
	tone_freq = (phy_bw == 20) ? 2500 : 5000;

	if (pi->mphase_cal_phase_id > MPHASE_CAL_STATE_TXPHASE0) {
		wlc_phy_runsamples_nphy(pi, phy_bw * 8, 0xffff, 0, 1, 0, false);
		bcmerror = 0;
	} else {
		bcmerror =
			wlc_phy_tx_tone_nphy(pi, tone_freq, max_val, 1, 0,
					     false);
	}

	if (bcmerror == 0) {
		if (pi->mphase_cal_phase_id > MPHASE_CAL_STATE_TXPHASE0) {
			tbl_ptr = pi->mphase_txcal_bestcoeffs;
			tbl_len = ARRAY_SIZE(pi->mphase_txcal_bestcoeffs);
		} else {
			if ((!fullcal) && (pi->nphy_txiqlocal_coeffsvalid)) {
				tbl_ptr = pi->nphy_txiqlocal_bestc;
				tbl_len = ARRAY_SIZE(pi->nphy_txiqlocal_bestc);
			} else {
				fullcal = true;

				tbl_ptr =
				    tbl_tx_iqlo_cal_startcoefs_nphyrev3;
				tbl_len = ARRAY_SIZE(
				   tbl_tx_iqlo_cal_startcoefs_nphyrev3);
			}
		}
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, tbl_len, 64,
					 16, tbl_ptr);

		if (fullcal) {
			max_cal_cmds = (NREV_GE(pi->pubpi.phy_rev, 3)) ?
				       ARRAY_SIZE(
				tbl_tx_iqlo_cal_cmds_fullcal_nphyrev3) :
				       ARRAY_SIZE(tbl_tx_iqlo_cal_cmds_fullcal);
		} else {
			max_cal_cmds = (NREV_GE(pi->pubpi.phy_rev, 3)) ?
				       ARRAY_SIZE(
				tbl_tx_iqlo_cal_cmds_recal_nphyrev3) :
				       ARRAY_SIZE(tbl_tx_iqlo_cal_cmds_recal);
		}

		if (mphase) {
			cal_cnt = pi->mphase_txcal_cmdidx;
			if ((cal_cnt + pi->mphase_txcal_numcmds) < max_cal_cmds)
				num_cals = cal_cnt + pi->mphase_txcal_numcmds;
			else
				num_cals = max_cal_cmds;
		} else {
			cal_cnt = 0;
			num_cals = max_cal_cmds;
		}

		for (; cal_cnt < num_cals; cal_cnt++) {
			if (fullcal) {
				cal_cmd = (NREV_GE(pi->pubpi.phy_rev, 3)) ?
					  tbl_tx_iqlo_cal_cmds_fullcal_nphyrev3
					  [cal_cnt] :
					  tbl_tx_iqlo_cal_cmds_fullcal[cal_cnt];
			} else {
				cal_cmd = (NREV_GE(pi->pubpi.phy_rev, 3)) ?
					  tbl_tx_iqlo_cal_cmds_recal_nphyrev3[
					cal_cnt]
					  : tbl_tx_iqlo_cal_cmds_recal[cal_cnt];
			}

			core_no = ((cal_cmd & 0x3000) >> 12);
			cal_type = ((cal_cmd & 0x0F00) >> 8);

			if (!ladder_updated[core_no]) {
				wlc_phy_update_txcal_ladder_nphy(
					pi,
					core_no);
				ladder_updated[core_no] = true;
			}

			val =
				(cal_params[core_no].
				 ncorr[cal_type] << 8) | NPHY_N_GCTL;
			write_phy_reg(pi, 0xc1, val);

			if ((cal_type == 1) || (cal_type == 3)
			    || (cal_type == 4)) {
				wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL,
							1, 69 + core_no, 16,
							tbl_buf);

				diq_start = tbl_buf[0];

				tbl_buf[0] = 0;
				wlc_phy_table_write_nphy(pi,
							 NPHY_TBL_ID_IQLOCAL, 1,
							 69 + core_no, 16,
							 tbl_buf);
			}

			write_phy_reg(pi, 0xc0, cal_cmd);

			SPINWAIT(((read_phy_reg(pi, 0xc0) & 0xc000) != 0),
				 20000);
			if (WARN(read_phy_reg(pi, 0xc0) & 0xc000,
				 "HW error: txiq calib"))
				return -EIO;

			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL,
						tbl_len, 96, 16, tbl_buf);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL,
						 tbl_len, 64, 16, tbl_buf);

			if ((cal_type == 1) || (cal_type == 3)
			    || (cal_type == 4)) {
				tbl_buf[0] = diq_start;
			}
		}

		if (mphase) {
			pi->mphase_txcal_cmdidx = num_cals;
			if (pi->mphase_txcal_cmdidx >= max_cal_cmds)
				pi->mphase_txcal_cmdidx = 0;
		}

		mphase_cal_lastphase =
			(NREV_LE(pi->pubpi.phy_rev, 2)) ?
			MPHASE_CAL_STATE_TXPHASE4 : MPHASE_CAL_STATE_TXPHASE5;

		if (!mphase
		    || (pi->mphase_cal_phase_id == mphase_cal_lastphase)) {
			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL, 4, 96,
						16, tbl_buf);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 4, 80,
						 16, tbl_buf);

			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 4, 88,
						 16, tbl_buf);

			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL, 2, 101,
						16, tbl_buf);
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 2, 85,
						 16, tbl_buf);

			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_IQLOCAL, 2, 93,
						 16, tbl_buf);

			tbl_len = ARRAY_SIZE(pi->nphy_txiqlocal_bestc);

			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL,
						tbl_len, 96, 16,
						pi->nphy_txiqlocal_bestc);

			pi->nphy_txiqlocal_coeffsvalid = true;
			pi->nphy_txiqlocal_chanspec = pi->radio_chanspec;
		} else {
			tbl_len = ARRAY_SIZE(pi->mphase_txcal_bestcoeffs);

			wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_IQLOCAL,
						tbl_len, 96, 16,
						pi->mphase_txcal_bestcoeffs);
		}

		wlc_phy_stopplayback_nphy(pi);

		write_phy_reg(pi, 0xc2, 0x0000);
	}

	wlc_phy_txcal_phycleanup_nphy(pi);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16,
				 gain_save);

	wlc_phy_txcal_radio_cleanup_nphy(pi);

	pi->phyhang_avoid = phyhang_avoid_state;

	wlc_phy_stay_in_carriersearch_nphy(pi, false);

	return bcmerror;
}

void
wlc_phy_rx_iq_coeffs_nphy(struct brcms_phy *pi, u8 write,
			  struct nphy_iq_comp *pcomp)
{
	if (write) {
		write_phy_reg(pi, 0x9a, pcomp->a0);
		write_phy_reg(pi, 0x9b, pcomp->b0);
		write_phy_reg(pi, 0x9c, pcomp->a1);
		write_phy_reg(pi, 0x9d, pcomp->b1);
	} else {
		pcomp->a0 = read_phy_reg(pi, 0x9a);
		pcomp->b0 = read_phy_reg(pi, 0x9b);
		pcomp->a1 = read_phy_reg(pi, 0x9c);
		pcomp->b1 = read_phy_reg(pi, 0x9d);
	}
}

void
wlc_phy_rx_iq_est_nphy(struct brcms_phy *pi, struct phy_iq_est *est,
		       u16 num_samps, u8 wait_time, u8 wait_for_crs)
{
	u8 core;

	write_phy_reg(pi, 0x12b, num_samps);
	mod_phy_reg(pi, 0x12a, (0xff << 0), (wait_time << 0));
	mod_phy_reg(pi, 0x129, NPHY_IqestCmd_iqMode,
		    (wait_for_crs) ? NPHY_IqestCmd_iqMode : 0);

	mod_phy_reg(pi, 0x129, NPHY_IqestCmd_iqstart, NPHY_IqestCmd_iqstart);

	SPINWAIT(((read_phy_reg(pi, 0x129) & NPHY_IqestCmd_iqstart) != 0),
		 10000);
	if (WARN(read_phy_reg(pi, 0x129) & NPHY_IqestCmd_iqstart,
		 "HW error: rxiq est"))
		return;

	if ((read_phy_reg(pi, 0x129) & NPHY_IqestCmd_iqstart) == 0) {
		for (core = 0; core < pi->pubpi.phy_corenum; core++) {
			est[core].i_pwr =
				(read_phy_reg(pi,
					      NPHY_IqestipwrAccHi(core)) << 16)
				| read_phy_reg(pi, NPHY_IqestipwrAccLo(core));
			est[core].q_pwr =
				(read_phy_reg(pi,
					      NPHY_IqestqpwrAccHi(core)) << 16)
				| read_phy_reg(pi, NPHY_IqestqpwrAccLo(core));
			est[core].iq_prod =
				(read_phy_reg(pi,
					      NPHY_IqestIqAccHi(core)) << 16) |
				read_phy_reg(pi, NPHY_IqestIqAccLo(core));
		}
	}
}

#define CAL_RETRY_CNT 2
static void wlc_phy_calc_rx_iq_comp_nphy(struct brcms_phy *pi, u8 core_mask)
{
	u8 curr_core;
	struct phy_iq_est est[PHY_CORE_MAX];
	struct nphy_iq_comp old_comp, new_comp;
	s32 iq = 0;
	u32 ii = 0, qq = 0;
	s16 iq_nbits, qq_nbits, brsh, arsh;
	s32 a, b, temp;
	int bcmerror = 0;
	uint cal_retry = 0;

	if (core_mask == 0x0)
		return;

	wlc_phy_rx_iq_coeffs_nphy(pi, 0, &old_comp);
	new_comp.a0 = new_comp.b0 = new_comp.a1 = new_comp.b1 = 0x0;
	wlc_phy_rx_iq_coeffs_nphy(pi, 1, &new_comp);

cal_try:
	wlc_phy_rx_iq_est_nphy(pi, est, 0x4000, 32, 0);

	new_comp = old_comp;

	for (curr_core = 0; curr_core < pi->pubpi.phy_corenum; curr_core++) {
		if ((curr_core == PHY_CORE_0) && (core_mask & 0x1)) {
			iq = est[curr_core].iq_prod;
			ii = est[curr_core].i_pwr;
			qq = est[curr_core].q_pwr;
		} else if ((curr_core == PHY_CORE_1) && (core_mask & 0x2)) {
			iq = est[curr_core].iq_prod;
			ii = est[curr_core].i_pwr;
			qq = est[curr_core].q_pwr;
		} else {
			continue;
		}

		if ((ii + qq) < NPHY_MIN_RXIQ_PWR) {
			bcmerror = -EBADE;
			break;
		}

		iq_nbits = wlc_phy_nbits(iq);
		qq_nbits = wlc_phy_nbits(qq);

		arsh = 10 - (30 - iq_nbits);
		if (arsh >= 0) {
			a = (-(iq << (30 - iq_nbits)) + (ii >> (1 + arsh)));
			temp = (s32) (ii >> arsh);
			if (temp == 0) {
				bcmerror = -EBADE;
				break;
			}
		} else {
			a = (-(iq << (30 - iq_nbits)) + (ii << (-1 - arsh)));
			temp = (s32) (ii << -arsh);
			if (temp == 0) {
				bcmerror = -EBADE;
				break;
			}
		}

		a /= temp;

		brsh = qq_nbits - 31 + 20;
		if (brsh >= 0) {
			b = (qq << (31 - qq_nbits));
			temp = (s32) (ii >> brsh);
			if (temp == 0) {
				bcmerror = -EBADE;
				break;
			}
		} else {
			b = (qq << (31 - qq_nbits));
			temp = (s32) (ii << -brsh);
			if (temp == 0) {
				bcmerror = -EBADE;
				break;
			}
		}
		b /= temp;
		b -= a * a;
		b = (s32) int_sqrt((unsigned long) b);
		b -= (1 << 10);

		if ((curr_core == PHY_CORE_0) && (core_mask & 0x1)) {
			new_comp.a0 = (s16) a & 0x3ff;
			new_comp.b0 = (s16) b & 0x3ff;
		}
		if ((curr_core == PHY_CORE_1) && (core_mask & 0x2)) {
			new_comp.a1 = (s16) a & 0x3ff;
			new_comp.b1 = (s16) b & 0x3ff;
		}
	}

	if (bcmerror != 0) {
		pr_debug("%s: Failed, cnt = %d\n", __func__, cal_retry);

		if (cal_retry < CAL_RETRY_CNT) {
			cal_retry++;
			goto cal_try;
		}

		new_comp = old_comp;
	}

	wlc_phy_rx_iq_coeffs_nphy(pi, 1, &new_comp);
}

static void wlc_phy_rxcal_radio_setup_nphy(struct brcms_phy *pi, u8 rx_core)
{
	u16 offtune_val;
	u16 bias_g = 0;
	u16 bias_a = 0;

	if (rx_core == PHY_CORE_0) {
		pi->tx_rx_cal_radio_saveregs[0] =
			read_radio_reg(pi,
				       RADIO_2056_TX_RXIQCAL_TXMUX |
				       RADIO_2056_TX1);
		pi->tx_rx_cal_radio_saveregs[1] =
			read_radio_reg(pi,
				       RADIO_2056_RX_RXIQCAL_RXMUX |
				       RADIO_2056_RX0);

		if (pi->pubpi.radiorev >= 5) {
			pi->tx_rx_cal_radio_saveregs[2] =
				read_radio_reg(pi,
					       RADIO_2056_RX_RXSPARE2 |
					       RADIO_2056_RX0);
			pi->tx_rx_cal_radio_saveregs[3] =
				read_radio_reg(pi,
					       RADIO_2056_TX_TXSPARE2 |
					       RADIO_2056_TX1);
		}

		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			if (pi->pubpi.radiorev >= 5) {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(pi,
					      RADIO_2056_RX_LNAA_MASTER
					      | RADIO_2056_RX0);

				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAA_MASTER
					| RADIO_2056_RX0, 0x40);

				write_radio_reg(pi,
					RADIO_2056_TX_TXSPARE2 |
					RADIO_2056_TX1, bias_a);

				write_radio_reg(pi,
					RADIO_2056_RX_RXSPARE2 |
					RADIO_2056_RX0, bias_a);
			} else {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(pi,
						RADIO_2056_RX_LNAA_TUNE
						| RADIO_2056_RX0);

				offtune_val =
					(pi->tx_rx_cal_radio_saveregs
					 [2] & 0xF0) >> 8;
				offtune_val =
					(offtune_val <= 0x7) ? 0xF : 0;

				mod_radio_reg(pi,
					      RADIO_2056_RX_LNAA_TUNE |
					      RADIO_2056_RX0, 0xF0,
					      (offtune_val << 8));
			}

			write_radio_reg(pi,
					RADIO_2056_TX_RXIQCAL_TXMUX |
					RADIO_2056_TX1, 0x9);
			write_radio_reg(pi,
					RADIO_2056_RX_RXIQCAL_RXMUX |
					RADIO_2056_RX0, 0x9);
		} else {
			if (pi->pubpi.radiorev >= 5) {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(
					      pi,
					      RADIO_2056_RX_LNAG_MASTER
					    | RADIO_2056_RX0);

				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAG_MASTER
					| RADIO_2056_RX0, 0x40);

				write_radio_reg(
					pi,
					RADIO_2056_TX_TXSPARE2
					|
					RADIO_2056_TX1, bias_g);

				write_radio_reg(
					pi,
					RADIO_2056_RX_RXSPARE2
					|
					RADIO_2056_RX0, bias_g);
			} else {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(
						pi,
						RADIO_2056_RX_LNAG_TUNE
						| RADIO_2056_RX0);

				offtune_val =
					(pi->
					 tx_rx_cal_radio_saveregs[2] &
					 0xF0) >> 8;
				offtune_val =
					(offtune_val <= 0x7) ? 0xF : 0;

				mod_radio_reg(pi,
					      RADIO_2056_RX_LNAG_TUNE |
					      RADIO_2056_RX0, 0xF0,
					      (offtune_val << 8));
			}

			write_radio_reg(pi,
					RADIO_2056_TX_RXIQCAL_TXMUX |
					RADIO_2056_TX1, 0x6);
			write_radio_reg(pi,
					RADIO_2056_RX_RXIQCAL_RXMUX |
					RADIO_2056_RX0, 0x6);
		}
	} else {
		pi->tx_rx_cal_radio_saveregs[0] =
			read_radio_reg(pi,
				       RADIO_2056_TX_RXIQCAL_TXMUX |
				       RADIO_2056_TX0);
		pi->tx_rx_cal_radio_saveregs[1] =
			read_radio_reg(pi,
				       RADIO_2056_RX_RXIQCAL_RXMUX |
				       RADIO_2056_RX1);

		if (pi->pubpi.radiorev >= 5) {
			pi->tx_rx_cal_radio_saveregs[2] =
				read_radio_reg(pi,
					       RADIO_2056_RX_RXSPARE2 |
					       RADIO_2056_RX1);
			pi->tx_rx_cal_radio_saveregs[3] =
				read_radio_reg(pi,
					       RADIO_2056_TX_TXSPARE2 |
					       RADIO_2056_TX0);
		}

		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			if (pi->pubpi.radiorev >= 5) {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(
					       pi,
					       RADIO_2056_RX_LNAA_MASTER
					       | RADIO_2056_RX1);

				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAA_MASTER |
					RADIO_2056_RX1, 0x40);

				write_radio_reg(
					pi,
					RADIO_2056_TX_TXSPARE2
					|
					RADIO_2056_TX0, bias_a);

				write_radio_reg(
					pi,
					RADIO_2056_RX_RXSPARE2
					|
					RADIO_2056_RX1, bias_a);
			} else {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(
						pi,
						RADIO_2056_RX_LNAA_TUNE
						| RADIO_2056_RX1);

				offtune_val =
					(pi->
					 tx_rx_cal_radio_saveregs[2] &
					 0xF0) >> 8;
				offtune_val =
					(offtune_val <= 0x7) ? 0xF : 0;

				mod_radio_reg(pi,
					      RADIO_2056_RX_LNAA_TUNE |
					      RADIO_2056_RX1, 0xF0,
					      (offtune_val << 8));
			}

			write_radio_reg(pi,
					RADIO_2056_TX_RXIQCAL_TXMUX |
					RADIO_2056_TX0, 0x9);
			write_radio_reg(pi,
					RADIO_2056_RX_RXIQCAL_RXMUX |
					RADIO_2056_RX1, 0x9);
		} else {
			if (pi->pubpi.radiorev >= 5) {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(
					      pi,
					      RADIO_2056_RX_LNAG_MASTER
					    | RADIO_2056_RX1);

				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAG_MASTER
					| RADIO_2056_RX1, 0x40);

				write_radio_reg(
					pi,
					RADIO_2056_TX_TXSPARE2
					|
					RADIO_2056_TX0, bias_g);

				write_radio_reg(
					pi,
					RADIO_2056_RX_RXSPARE2
					|
					RADIO_2056_RX1, bias_g);
			} else {
				pi->tx_rx_cal_radio_saveregs[4] =
					read_radio_reg(
						pi,
						RADIO_2056_RX_LNAG_TUNE
						| RADIO_2056_RX1);

				offtune_val =
					(pi->
					 tx_rx_cal_radio_saveregs[2] &
					 0xF0) >> 8;
				offtune_val =
					(offtune_val <= 0x7) ? 0xF : 0;

				mod_radio_reg(pi,
					      RADIO_2056_RX_LNAG_TUNE |
					      RADIO_2056_RX1, 0xF0,
					      (offtune_val << 8));
			}

			write_radio_reg(pi,
					RADIO_2056_TX_RXIQCAL_TXMUX |
					RADIO_2056_TX0, 0x6);
			write_radio_reg(pi,
					RADIO_2056_RX_RXIQCAL_RXMUX |
					RADIO_2056_RX1, 0x6);
		}
	}
}

static void wlc_phy_rxcal_radio_cleanup_nphy(struct brcms_phy *pi, u8 rx_core)
{
	if (rx_core == PHY_CORE_0) {
		write_radio_reg(pi,
				RADIO_2056_TX_RXIQCAL_TXMUX |
				RADIO_2056_TX1,
				pi->tx_rx_cal_radio_saveregs[0]);

		write_radio_reg(pi,
				RADIO_2056_RX_RXIQCAL_RXMUX |
				RADIO_2056_RX0,
				pi->tx_rx_cal_radio_saveregs[1]);

		if (pi->pubpi.radiorev >= 5) {
			write_radio_reg(pi,
					RADIO_2056_RX_RXSPARE2 |
					RADIO_2056_RX0,
					pi->
					tx_rx_cal_radio_saveregs[2]);

			write_radio_reg(pi,
					RADIO_2056_TX_TXSPARE2 |
					RADIO_2056_TX1,
					pi->
					tx_rx_cal_radio_saveregs[3]);
		}

		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			if (pi->pubpi.radiorev >= 5)
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAA_MASTER
					| RADIO_2056_RX0,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
			else
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAA_TUNE
					| RADIO_2056_RX0,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
		} else {
			if (pi->pubpi.radiorev >= 5)
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAG_MASTER
					| RADIO_2056_RX0,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
			else
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAG_TUNE
					| RADIO_2056_RX0,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
		}
	} else {
		write_radio_reg(pi,
				RADIO_2056_TX_RXIQCAL_TXMUX |
				RADIO_2056_TX0,
				pi->tx_rx_cal_radio_saveregs[0]);

		write_radio_reg(pi,
				RADIO_2056_RX_RXIQCAL_RXMUX |
				RADIO_2056_RX1,
				pi->tx_rx_cal_radio_saveregs[1]);

		if (pi->pubpi.radiorev >= 5) {
			write_radio_reg(pi,
					RADIO_2056_RX_RXSPARE2 |
					RADIO_2056_RX1,
					pi->
					tx_rx_cal_radio_saveregs[2]);

			write_radio_reg(pi,
					RADIO_2056_TX_TXSPARE2 |
					RADIO_2056_TX0,
					pi->
					tx_rx_cal_radio_saveregs[3]);
		}

		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			if (pi->pubpi.radiorev >= 5)
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAA_MASTER
					| RADIO_2056_RX1,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
			else
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAA_TUNE
					| RADIO_2056_RX1,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
		} else {
			if (pi->pubpi.radiorev >= 5)
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAG_MASTER
					| RADIO_2056_RX1,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
			else
				write_radio_reg(
					pi,
					RADIO_2056_RX_LNAG_TUNE
					| RADIO_2056_RX1,
					pi->
					tx_rx_cal_radio_saveregs
					[4]);
		}
	}
}

static void wlc_phy_rxcal_physetup_nphy(struct brcms_phy *pi, u8 rx_core)
{
	u8 tx_core;
	u16 rx_antval, tx_antval;

	tx_core = (rx_core == PHY_CORE_0) ? 1 : 0;

	pi->tx_rx_cal_phy_saveregs[0] = read_phy_reg(pi, 0xa2);
	pi->tx_rx_cal_phy_saveregs[1] =
		read_phy_reg(pi, (rx_core == PHY_CORE_0) ? 0xa6 : 0xa7);
	pi->tx_rx_cal_phy_saveregs[2] =
		read_phy_reg(pi, (rx_core == PHY_CORE_0) ? 0x8f : 0xa5);
	pi->tx_rx_cal_phy_saveregs[3] = read_phy_reg(pi, 0x91);
	pi->tx_rx_cal_phy_saveregs[4] = read_phy_reg(pi, 0x92);
	pi->tx_rx_cal_phy_saveregs[5] = read_phy_reg(pi, 0x7a);
	pi->tx_rx_cal_phy_saveregs[6] = read_phy_reg(pi, 0x7d);
	pi->tx_rx_cal_phy_saveregs[7] = read_phy_reg(pi, 0xe7);
	pi->tx_rx_cal_phy_saveregs[8] = read_phy_reg(pi, 0xec);

	pi->tx_rx_cal_phy_saveregs[9] = read_phy_reg(pi, 0x297);
	pi->tx_rx_cal_phy_saveregs[10] = read_phy_reg(pi, 0x29b);
	mod_phy_reg(pi, (0 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (0) << 0);

	mod_phy_reg(pi, (1 == PHY_CORE_0) ? 0x297 :
		    0x29b, (0x1 << 0), (0) << 0);

	mod_phy_reg(pi, 0xa2, (0xf << 12), (1 << tx_core) << 12);
	mod_phy_reg(pi, 0xa2, (0xf << 0), (1 << tx_core) << 0);
	mod_phy_reg(pi, 0xa2, (0xf << 4), (1 << rx_core) << 4);
	mod_phy_reg(pi, 0xa2, (0xf << 8), (1 << rx_core) << 8);

	mod_phy_reg(pi, ((rx_core == PHY_CORE_0) ? 0xa6 : 0xa7), (0x1 << 2), 0);
	mod_phy_reg(pi, (rx_core == PHY_CORE_0) ? 0x8f : 0xa5,
		    (0x1 << 2), (0x1 << 2));
	mod_phy_reg(pi, ((rx_core == PHY_CORE_0) ? 0xa6 : 0xa7),
		    (0x1 << 0) | (0x1 << 1), 0);
	mod_phy_reg(pi, (rx_core == PHY_CORE_0) ?
		    0x8f : 0xa5,
		    (0x1 << 0) | (0x1 << 1), (0x1 << 0) | (0x1 << 1));

	wlc_phy_rfctrlintc_override_nphy(pi, NPHY_RfctrlIntc_override_PA, 0,
					 RADIO_MIMO_CORESEL_CORE1 |
					 RADIO_MIMO_CORESEL_CORE2);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 3), 0, 3, 0);

	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RX2TX);

	if (rx_core == PHY_CORE_0) {
		rx_antval = 0x1;
		tx_antval = 0x8;
	} else {
		rx_antval = 0x4;
		tx_antval = 0x2;
	}

	wlc_phy_rfctrlintc_override_nphy(pi,
					 NPHY_RfctrlIntc_override_TRSW,
					 rx_antval, rx_core + 1);
	wlc_phy_rfctrlintc_override_nphy(pi,
					 NPHY_RfctrlIntc_override_TRSW,
					 tx_antval, tx_core + 1);
}

static void wlc_phy_rxcal_phycleanup_nphy(struct brcms_phy *pi, u8 rx_core)
{
	write_phy_reg(pi, 0xa2, pi->tx_rx_cal_phy_saveregs[0]);
	write_phy_reg(pi, (rx_core == PHY_CORE_0) ? 0xa6 : 0xa7,
		      pi->tx_rx_cal_phy_saveregs[1]);
	write_phy_reg(pi, (rx_core == PHY_CORE_0) ? 0x8f : 0xa5,
		      pi->tx_rx_cal_phy_saveregs[2]);
	write_phy_reg(pi, 0x91, pi->tx_rx_cal_phy_saveregs[3]);
	write_phy_reg(pi, 0x92, pi->tx_rx_cal_phy_saveregs[4]);

	write_phy_reg(pi, 0x7a, pi->tx_rx_cal_phy_saveregs[5]);
	write_phy_reg(pi, 0x7d, pi->tx_rx_cal_phy_saveregs[6]);
	write_phy_reg(pi, 0xe7, pi->tx_rx_cal_phy_saveregs[7]);
	write_phy_reg(pi, 0xec, pi->tx_rx_cal_phy_saveregs[8]);

	write_phy_reg(pi, 0x297, pi->tx_rx_cal_phy_saveregs[9]);
	write_phy_reg(pi, 0x29b, pi->tx_rx_cal_phy_saveregs[10]);
}

static void
wlc_phy_rxcal_gainctrl_nphy_rev5(struct brcms_phy *pi, u8 rx_core,
				 u16 *rxgain, u8 cal_type)
{
	u16 num_samps;
	struct phy_iq_est est[PHY_CORE_MAX];
	u8 tx_core;
	struct nphy_iq_comp save_comp, zero_comp;
	u32 i_pwr, q_pwr, curr_pwr, optim_pwr = 0, prev_pwr = 0,
	    thresh_pwr = 10000;
	s16 desired_log2_pwr, actual_log2_pwr, delta_pwr;
	bool gainctrl_done = false;
	u8 mix_tia_gain = 3;
	s8 optim_gaintbl_index = 0, prev_gaintbl_index = 0;
	s8 curr_gaintbl_index = 3;
	u8 gainctrl_dirn = NPHY_RXCAL_GAIN_INIT;
	const struct nphy_ipa_txrxgain *nphy_rxcal_gaintbl;
	u16 hpvga, lpf_biq1, lpf_biq0, lna2, lna1;
	s8 txpwrindex;
	u16 nphy_rxcal_txgain[2];

	tx_core = 1 - rx_core;

	num_samps = 1024;
	desired_log2_pwr = 13;

	wlc_phy_rx_iq_coeffs_nphy(pi, 0, &save_comp);
	zero_comp.a0 = zero_comp.b0 = zero_comp.a1 = zero_comp.b1 = 0x0;
	wlc_phy_rx_iq_coeffs_nphy(pi, 1, &zero_comp);

	if (CHSPEC_IS5G(pi->radio_chanspec)) {
		mix_tia_gain = 4;
		nphy_rxcal_gaintbl = nphy_ipa_rxcal_gaintbl_5GHz;
	} else {
		nphy_rxcal_gaintbl = nphy_ipa_rxcal_gaintbl_2GHz;
	}

	do {
		hpvga = (NREV_GE(pi->pubpi.phy_rev, 7)) ?
			0 : nphy_rxcal_gaintbl[curr_gaintbl_index].hpvga;
		lpf_biq1 = nphy_rxcal_gaintbl[curr_gaintbl_index].lpf_biq1;
		lpf_biq0 = nphy_rxcal_gaintbl[curr_gaintbl_index].lpf_biq0;
		lna2 = nphy_rxcal_gaintbl[curr_gaintbl_index].lna2;
		lna1 = nphy_rxcal_gaintbl[curr_gaintbl_index].lna1;
		txpwrindex = nphy_rxcal_gaintbl[curr_gaintbl_index].txpwrindex;

		wlc_phy_rfctrl_override_nphy(pi, (0x1 << 12),
					     ((hpvga << 12) |
					      (lpf_biq1 << 10) |
					      (lpf_biq0 << 8) |
					      (mix_tia_gain << 4) |
					      (lna2 << 2) | lna1), 0x3,
					     0);

		pi->nphy_rxcal_pwr_idx[tx_core] = txpwrindex;

		if (txpwrindex == -1) {
			nphy_rxcal_txgain[0] = 0x8ff0 | pi->nphy_gmval;
			nphy_rxcal_txgain[1] = 0x8ff0 | pi->nphy_gmval;
			wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ,
						 2, 0x110, 16,
						 nphy_rxcal_txgain);
		} else {
			wlc_phy_txpwr_index_nphy(pi, tx_core + 1, txpwrindex,
						 false);
		}

		wlc_phy_tx_tone_nphy(pi, (CHSPEC_IS40(pi->radio_chanspec)) ?
				     NPHY_RXCAL_TONEFREQ_40MHz :
				     NPHY_RXCAL_TONEFREQ_20MHz,
				     NPHY_RXCAL_TONEAMP, 0, cal_type, false);

		wlc_phy_rx_iq_est_nphy(pi, est, num_samps, 32, 0);
		i_pwr = DIV_ROUND_CLOSEST(est[rx_core].i_pwr, num_samps);
		q_pwr = DIV_ROUND_CLOSEST(est[rx_core].q_pwr, num_samps);
		curr_pwr = i_pwr + q_pwr;

		switch (gainctrl_dirn) {
		case NPHY_RXCAL_GAIN_INIT:
			if (curr_pwr > thresh_pwr) {
				gainctrl_dirn = NPHY_RXCAL_GAIN_DOWN;
				prev_gaintbl_index = curr_gaintbl_index;
				curr_gaintbl_index--;
			} else {
				gainctrl_dirn = NPHY_RXCAL_GAIN_UP;
				prev_gaintbl_index = curr_gaintbl_index;
				curr_gaintbl_index++;
			}
			break;

		case NPHY_RXCAL_GAIN_UP:
			if (curr_pwr > thresh_pwr) {
				gainctrl_done = true;
				optim_pwr = prev_pwr;
				optim_gaintbl_index = prev_gaintbl_index;
			} else {
				prev_gaintbl_index = curr_gaintbl_index;
				curr_gaintbl_index++;
			}
			break;

		case NPHY_RXCAL_GAIN_DOWN:
			if (curr_pwr > thresh_pwr) {
				prev_gaintbl_index = curr_gaintbl_index;
				curr_gaintbl_index--;
			} else {
				gainctrl_done = true;
				optim_pwr = curr_pwr;
				optim_gaintbl_index = curr_gaintbl_index;
			}
			break;

		default:
			break;
		}

		if ((curr_gaintbl_index < 0) ||
		    (curr_gaintbl_index > NPHY_IPA_RXCAL_MAXGAININDEX)) {
			gainctrl_done = true;
			optim_pwr = curr_pwr;
			optim_gaintbl_index = prev_gaintbl_index;
		} else {
			prev_pwr = curr_pwr;
		}

		wlc_phy_stopplayback_nphy(pi);
	} while (!gainctrl_done);

	hpvga = nphy_rxcal_gaintbl[optim_gaintbl_index].hpvga;
	lpf_biq1 = nphy_rxcal_gaintbl[optim_gaintbl_index].lpf_biq1;
	lpf_biq0 = nphy_rxcal_gaintbl[optim_gaintbl_index].lpf_biq0;
	lna2 = nphy_rxcal_gaintbl[optim_gaintbl_index].lna2;
	lna1 = nphy_rxcal_gaintbl[optim_gaintbl_index].lna1;
	txpwrindex = nphy_rxcal_gaintbl[optim_gaintbl_index].txpwrindex;

	actual_log2_pwr = wlc_phy_nbits(optim_pwr);
	delta_pwr = desired_log2_pwr - actual_log2_pwr;

	hpvga = (u16) max(min(((int)hpvga) + delta_pwr, 10), 0);
	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 12),
				     ((hpvga << 12) |
				      (lpf_biq1 << 10) |
				      (lpf_biq0 << 8) |
				      (mix_tia_gain << 4) |
				      (lna2 << 2) |
				      lna1), 0x3, 0);

	if (rxgain != NULL) {
		*rxgain++ = lna1;
		*rxgain++ = lna2;
		*rxgain++ = mix_tia_gain;
		*rxgain++ = lpf_biq0;
		*rxgain++ = lpf_biq1;
		*rxgain = hpvga;
	}

	wlc_phy_rx_iq_coeffs_nphy(pi, 1, &save_comp);
}

static void
wlc_phy_rxcal_gainctrl_nphy(struct brcms_phy *pi, u8 rx_core, u16 *rxgain,
			    u8 cal_type)
{
	wlc_phy_rxcal_gainctrl_nphy_rev5(pi, rx_core, rxgain, cal_type);
}

static u8
wlc_phy_rc_sweep_nphy(struct brcms_phy *pi, u8 core_idx, u8 loopback_type)
{
	u32 target_bws[2] = { 9500, 21000 };
	u32 ref_tones[2] = { 3000, 6000 };
	u32 target_bw, ref_tone;

	u32 target_pwr_ratios[2] = { 28606, 18468 };
	u32 target_pwr_ratio, pwr_ratio, last_pwr_ratio = 0;

	u16 start_rccal_ovr_val = 128;
	u16 txlpf_rccal_lpc_ovr_val = 128;
	u16 rxlpf_rccal_hpc_ovr_val = 159;

	u16 orig_txlpf_rccal_lpc_ovr_val;
	u16 orig_rxlpf_rccal_hpc_ovr_val;
	u16 radio_addr_offset_rx;
	u16 radio_addr_offset_tx;
	u16 orig_dcBypass;
	u16 orig_RxStrnFilt40Num[6];
	u16 orig_RxStrnFilt40Den[4];
	u16 orig_rfctrloverride[2];
	u16 orig_rfctrlauxreg[2];
	u16 orig_rfctrlrssiothers;
	u16 tx_lpf_bw = 4;

	u16 rx_lpf_bw, rx_lpf_bws[2] = { 2, 4 };
	u16 lpf_hpc = 7, hpvga_hpc = 7;

	s8 rccal_stepsize;
	u16 rccal_val, last_rccal_val = 0, best_rccal_val = 0;
	u32 ref_iq_vals = 0, target_iq_vals = 0;
	u16 num_samps, log_num_samps = 10;
	struct phy_iq_est est[PHY_CORE_MAX];

	num_samps = (1 << log_num_samps);

	if (CHSPEC_IS40(pi->radio_chanspec)) {
		target_bw = target_bws[1];
		target_pwr_ratio = target_pwr_ratios[1];
		ref_tone = ref_tones[1];
		rx_lpf_bw = rx_lpf_bws[1];
	} else {
		target_bw = target_bws[0];
		target_pwr_ratio = target_pwr_ratios[0];
		ref_tone = ref_tones[0];
		rx_lpf_bw = rx_lpf_bws[0];
	}

	if (core_idx == 0) {
		radio_addr_offset_rx = RADIO_2056_RX0;
		radio_addr_offset_tx =
			(loopback_type == 0) ? RADIO_2056_TX0 : RADIO_2056_TX1;
	} else {
		radio_addr_offset_rx = RADIO_2056_RX1;
		radio_addr_offset_tx =
			(loopback_type == 0) ? RADIO_2056_TX1 : RADIO_2056_TX0;
	}

	orig_txlpf_rccal_lpc_ovr_val =
		read_radio_reg(pi,
			       (RADIO_2056_TX_TXLPF_RCCAL |
				radio_addr_offset_tx));
	orig_rxlpf_rccal_hpc_ovr_val =
		read_radio_reg(pi,
			       (RADIO_2056_RX_RXLPF_RCCAL_HPC |
				radio_addr_offset_rx));

	orig_dcBypass = ((read_phy_reg(pi, 0x48) >> 8) & 1);

	orig_RxStrnFilt40Num[0] = read_phy_reg(pi, 0x267);
	orig_RxStrnFilt40Num[1] = read_phy_reg(pi, 0x268);
	orig_RxStrnFilt40Num[2] = read_phy_reg(pi, 0x269);
	orig_RxStrnFilt40Den[0] = read_phy_reg(pi, 0x26a);
	orig_RxStrnFilt40Den[1] = read_phy_reg(pi, 0x26b);
	orig_RxStrnFilt40Num[3] = read_phy_reg(pi, 0x26c);
	orig_RxStrnFilt40Num[4] = read_phy_reg(pi, 0x26d);
	orig_RxStrnFilt40Num[5] = read_phy_reg(pi, 0x26e);
	orig_RxStrnFilt40Den[2] = read_phy_reg(pi, 0x26f);
	orig_RxStrnFilt40Den[3] = read_phy_reg(pi, 0x270);

	orig_rfctrloverride[0] = read_phy_reg(pi, 0xe7);
	orig_rfctrloverride[1] = read_phy_reg(pi, 0xec);
	orig_rfctrlauxreg[0] = read_phy_reg(pi, 0xf8);
	orig_rfctrlauxreg[1] = read_phy_reg(pi, 0xfa);
	orig_rfctrlrssiothers = read_phy_reg(pi, (core_idx == 0) ? 0x7a : 0x7d);

	write_radio_reg(pi, (RADIO_2056_TX_TXLPF_RCCAL | radio_addr_offset_tx),
			txlpf_rccal_lpc_ovr_val);

	write_radio_reg(pi,
			(RADIO_2056_RX_RXLPF_RCCAL_HPC | radio_addr_offset_rx),
			rxlpf_rccal_hpc_ovr_val);

	mod_phy_reg(pi, 0x48, (0x1 << 8), (0x1 << 8));

	write_phy_reg(pi, 0x267, 0x02d4);
	write_phy_reg(pi, 0x268, 0x0000);
	write_phy_reg(pi, 0x269, 0x0000);
	write_phy_reg(pi, 0x26a, 0x0000);
	write_phy_reg(pi, 0x26b, 0x0000);
	write_phy_reg(pi, 0x26c, 0x02d4);
	write_phy_reg(pi, 0x26d, 0x0000);
	write_phy_reg(pi, 0x26e, 0x0000);
	write_phy_reg(pi, 0x26f, 0x0000);
	write_phy_reg(pi, 0x270, 0x0000);

	or_phy_reg(pi, (core_idx == 0) ? 0xe7 : 0xec, (0x1 << 8));
	or_phy_reg(pi, (core_idx == 0) ? 0xec : 0xe7, (0x1 << 15));
	or_phy_reg(pi, (core_idx == 0) ? 0xe7 : 0xec, (0x1 << 9));
	or_phy_reg(pi, (core_idx == 0) ? 0xe7 : 0xec, (0x1 << 10));

	mod_phy_reg(pi, (core_idx == 0) ? 0xfa : 0xf8,
		    (0x7 << 10), (tx_lpf_bw << 10));
	mod_phy_reg(pi, (core_idx == 0) ? 0xf8 : 0xfa,
		    (0x7 << 0), (hpvga_hpc << 0));
	mod_phy_reg(pi, (core_idx == 0) ? 0xf8 : 0xfa,
		    (0x7 << 4), (lpf_hpc << 4));
	mod_phy_reg(pi, (core_idx == 0) ? 0x7a : 0x7d,
		    (0x7 << 8), (rx_lpf_bw << 8));

	rccal_stepsize = 16;
	rccal_val = start_rccal_ovr_val + rccal_stepsize;

	while (rccal_stepsize >= 0) {
		write_radio_reg(pi,
				(RADIO_2056_RX_RXLPF_RCCAL_LPC |
				 radio_addr_offset_rx), rccal_val);

		if (rccal_stepsize == 16) {
			wlc_phy_tx_tone_nphy(pi, ref_tone, NPHY_RXCAL_TONEAMP,
					     0, 1, false);
			udelay(2);

			wlc_phy_rx_iq_est_nphy(pi, est, num_samps, 32, 0);

			if (core_idx == 0)
				ref_iq_vals =
					max_t(u32, (est[0].i_pwr +
						    est[0].q_pwr) >>
					      (log_num_samps + 1),
					      1);
			else
				ref_iq_vals =
					max_t(u32, (est[1].i_pwr +
						    est[1].q_pwr) >>
					      (log_num_samps + 1),
					      1);

			wlc_phy_tx_tone_nphy(pi, target_bw, NPHY_RXCAL_TONEAMP,
					     0, 1, false);
			udelay(2);
		}

		wlc_phy_rx_iq_est_nphy(pi, est, num_samps, 32, 0);

		if (core_idx == 0)
			target_iq_vals = (est[0].i_pwr + est[0].q_pwr) >>
					 (log_num_samps + 1);
		else
			target_iq_vals =
				(est[1].i_pwr +
				 est[1].q_pwr) >> (log_num_samps + 1);

		pwr_ratio = (uint) ((target_iq_vals << 16) / ref_iq_vals);

		if (rccal_stepsize == 0)
			rccal_stepsize--;
		else if (rccal_stepsize == 1) {
			last_rccal_val = rccal_val;
			rccal_val += (pwr_ratio > target_pwr_ratio) ? 1 : -1;
			last_pwr_ratio = pwr_ratio;
			rccal_stepsize--;
		} else {
			rccal_stepsize = (rccal_stepsize >> 1);
			rccal_val += ((pwr_ratio > target_pwr_ratio) ?
				      rccal_stepsize : (-rccal_stepsize));
		}

		if (rccal_stepsize == -1) {
			best_rccal_val =
				(abs((int)last_pwr_ratio -
				     (int)target_pwr_ratio) <
				 abs((int)pwr_ratio -
				     (int)target_pwr_ratio)) ? last_rccal_val :
				rccal_val;

			if (CHSPEC_IS40(pi->radio_chanspec)) {
				if ((best_rccal_val > 140)
				    || (best_rccal_val < 135))
					best_rccal_val = 138;
			} else {
				if ((best_rccal_val > 142)
				    || (best_rccal_val < 137))
					best_rccal_val = 140;
			}

			write_radio_reg(pi,
					(RADIO_2056_RX_RXLPF_RCCAL_LPC |
					 radio_addr_offset_rx), best_rccal_val);
		}
	}

	wlc_phy_stopplayback_nphy(pi);

	write_radio_reg(pi, (RADIO_2056_TX_TXLPF_RCCAL | radio_addr_offset_tx),
			orig_txlpf_rccal_lpc_ovr_val);
	write_radio_reg(pi,
			(RADIO_2056_RX_RXLPF_RCCAL_HPC | radio_addr_offset_rx),
			orig_rxlpf_rccal_hpc_ovr_val);

	mod_phy_reg(pi, 0x48, (0x1 << 8), (orig_dcBypass << 8));

	write_phy_reg(pi, 0x267, orig_RxStrnFilt40Num[0]);
	write_phy_reg(pi, 0x268, orig_RxStrnFilt40Num[1]);
	write_phy_reg(pi, 0x269, orig_RxStrnFilt40Num[2]);
	write_phy_reg(pi, 0x26a, orig_RxStrnFilt40Den[0]);
	write_phy_reg(pi, 0x26b, orig_RxStrnFilt40Den[1]);
	write_phy_reg(pi, 0x26c, orig_RxStrnFilt40Num[3]);
	write_phy_reg(pi, 0x26d, orig_RxStrnFilt40Num[4]);
	write_phy_reg(pi, 0x26e, orig_RxStrnFilt40Num[5]);
	write_phy_reg(pi, 0x26f, orig_RxStrnFilt40Den[2]);
	write_phy_reg(pi, 0x270, orig_RxStrnFilt40Den[3]);

	write_phy_reg(pi, 0xe7, orig_rfctrloverride[0]);
	write_phy_reg(pi, 0xec, orig_rfctrloverride[1]);
	write_phy_reg(pi, 0xf8, orig_rfctrlauxreg[0]);
	write_phy_reg(pi, 0xfa, orig_rfctrlauxreg[1]);
	write_phy_reg(pi, (core_idx == 0) ? 0x7a : 0x7d, orig_rfctrlrssiothers);

	pi->nphy_anarxlpf_adjusted = false;

	return best_rccal_val - 0x80;
}

#define WAIT_FOR_SCOPE  4000
static int wlc_phy_cal_rxiq_nphy_rev3(struct brcms_phy *pi,
				      struct nphy_txgains target_gain,
				      u8 cal_type, bool debug)
{
	u16 orig_BBConfig;
	u8 core_no, rx_core;
	u8 best_rccal[2];
	u16 gain_save[2];
	u16 cal_gain[2];
	struct nphy_iqcal_params cal_params[2];
	u8 rxcore_state;
	s8 rxlpf_rccal_hpc, txlpf_rccal_lpc;
	s8 txlpf_idac;
	bool phyhang_avoid_state = false;
	bool skip_rxiqcal = false;

	orig_BBConfig = read_phy_reg(pi, 0x01);
	mod_phy_reg(pi, 0x01, (0x1 << 15), 0);

	wlc_phy_stay_in_carriersearch_nphy(pi, true);

	phyhang_avoid_state = pi->phyhang_avoid;
	pi->phyhang_avoid = false;

	wlc_phy_table_read_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16, gain_save);

	for (core_no = 0; core_no <= 1; core_no++) {
		wlc_phy_iqcal_gainparams_nphy(pi, core_no, target_gain,
					      &cal_params[core_no]);
		cal_gain[core_no] = cal_params[core_no].cal_gain;
	}

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16, cal_gain);

	rxcore_state = wlc_phy_rxcore_getstate_nphy(
		(struct brcms_phy_pub *) pi);

	for (rx_core = 0; rx_core < pi->pubpi.phy_corenum; rx_core++) {
		skip_rxiqcal =
			((rxcore_state & (1 << rx_core)) == 0) ? true : false;

		wlc_phy_rxcal_physetup_nphy(pi, rx_core);

		wlc_phy_rxcal_radio_setup_nphy(pi, rx_core);

		if ((!skip_rxiqcal) && ((cal_type == 0) || (cal_type == 2))) {
			wlc_phy_rxcal_gainctrl_nphy(pi, rx_core, NULL, 0);

			wlc_phy_tx_tone_nphy(pi,
					     (CHSPEC_IS40(
						      pi->radio_chanspec)) ?
					     NPHY_RXCAL_TONEFREQ_40MHz :
					     NPHY_RXCAL_TONEFREQ_20MHz,
					     NPHY_RXCAL_TONEAMP, 0, cal_type,
					     false);

			if (debug)
				mdelay(WAIT_FOR_SCOPE);

			wlc_phy_calc_rx_iq_comp_nphy(pi, rx_core + 1);
			wlc_phy_stopplayback_nphy(pi);
		}

		if (((cal_type == 1) || (cal_type == 2))
		    && NREV_LT(pi->pubpi.phy_rev, 7)) {
			if (rx_core == PHY_CORE_1) {
				if (rxcore_state == 1)
					wlc_phy_rxcore_setstate_nphy(
						(struct brcms_phy_pub *) pi, 3);

				wlc_phy_rxcal_gainctrl_nphy(pi, rx_core, NULL,
							    1);

				best_rccal[rx_core] =
					wlc_phy_rc_sweep_nphy(pi, rx_core, 1);
				pi->nphy_rccal_value = best_rccal[rx_core];

				if (rxcore_state == 1)
					wlc_phy_rxcore_setstate_nphy(
						(struct brcms_phy_pub *) pi,
						rxcore_state);
			}
		}

		wlc_phy_rxcal_radio_cleanup_nphy(pi, rx_core);

		wlc_phy_rxcal_phycleanup_nphy(pi, rx_core);
		wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RESET2RX);
	}

	if ((cal_type == 1) || (cal_type == 2)) {
		best_rccal[0] = best_rccal[1];
		write_radio_reg(pi,
				(RADIO_2056_RX_RXLPF_RCCAL_LPC |
				 RADIO_2056_RX0), (best_rccal[0] | 0x80));

		for (rx_core = 0; rx_core < pi->pubpi.phy_corenum; rx_core++) {
			rxlpf_rccal_hpc =
				(((int)best_rccal[rx_core] - 12) >> 1) + 10;
			txlpf_rccal_lpc = ((int)best_rccal[rx_core] - 12) + 10;

			if (PHY_IPA(pi)) {
				txlpf_rccal_lpc +=
					(pi->bw == WL_CHANSPEC_BW_40) ? 24 : 12;
				txlpf_idac = (pi->bw == WL_CHANSPEC_BW_40) ?
					     0x0e : 0x13;
				WRITE_RADIO_REG2(pi, RADIO_2056, TX, rx_core,
						 TXLPF_IDAC_4, txlpf_idac);
			}

			rxlpf_rccal_hpc = max(min_t(u8, rxlpf_rccal_hpc, 31),
					      0);
			txlpf_rccal_lpc = max(min_t(u8, txlpf_rccal_lpc, 31),
					      0);

			write_radio_reg(pi, (RADIO_2056_RX_RXLPF_RCCAL_HPC |
					     ((rx_core ==
					       PHY_CORE_0) ? RADIO_2056_RX0 :
					      RADIO_2056_RX1)),
					(rxlpf_rccal_hpc | 0x80));

			write_radio_reg(pi, (RADIO_2056_TX_TXLPF_RCCAL |
					     ((rx_core ==
					       PHY_CORE_0) ? RADIO_2056_TX0 :
					      RADIO_2056_TX1)),
					(txlpf_rccal_lpc | 0x80));
		}
	}

	write_phy_reg(pi, 0x01, orig_BBConfig);

	wlc_phy_resetcca_nphy(pi);

	wlc_phy_rfctrl_override_nphy(pi, (0x1 << 12), 0, 0x3, 1);

	wlc_phy_force_rfseq_nphy(pi, NPHY_RFSEQ_RESET2RX);

	wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_RFSEQ, 2, 0x110, 16,
				 gain_save);

	pi->phyhang_avoid = phyhang_avoid_state;

	wlc_phy_stay_in_carriersearch_nphy(pi, false);

	return 0;
}

int
wlc_phy_cal_rxiq_nphy(struct brcms_phy *pi, struct nphy_txgains target_gain,
		      u8 cal_type, bool debug)
{
	return wlc_phy_cal_rxiq_nphy_rev3(pi, target_gain, cal_type,
					  debug);
}

void wlc_phy_txpwr_fixpower_nphy(struct brcms_phy *pi)
{
	uint core;
	u32 txgain;
	u16 rad_gain, dac_gain, bbmult, m1m2;
	u8 txpi[2], chan_freq_range;
	s32 rfpwr_offset;

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	if (pi->sh->sromrev < 4) {
		txpi[0] = txpi[1] = 72;
	} else {
		chan_freq_range = wlc_phy_get_chan_freq_range_nphy(pi, 0);
		switch (chan_freq_range) {
		case WL_CHAN_FREQ_RANGE_2G:
		case WL_CHAN_FREQ_RANGE_5GL:
		case WL_CHAN_FREQ_RANGE_5GM:
		case WL_CHAN_FREQ_RANGE_5GH:
			txpi[0] = 0;
			txpi[1] = 0;
			break;
		default:
			txpi[0] = txpi[1] = 91;
			break;
		}
	}

	txpi[0] = txpi[1] = 40;

	if ((txpi[0] < 40) || (txpi[0] > 100) ||
	    (txpi[1] < 40) || (txpi[1] > 100))
		txpi[0] = txpi[1] = 91;

	pi->nphy_txpwrindex[PHY_CORE_0].index_internal = txpi[0];
	pi->nphy_txpwrindex[PHY_CORE_1].index_internal = txpi[1];
	pi->nphy_txpwrindex[PHY_CORE_0].index_internal_save = txpi[0];
	pi->nphy_txpwrindex[PHY_CORE_1].index_internal_save = txpi[1];

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		uint phyrev = pi->pubpi.phy_rev;

		if (PHY_IPA(pi)) {
			u32 *tx_gaintbl =
				wlc_phy_get_ipa_gaintbl_nphy(pi);
			txgain = tx_gaintbl[txpi[core]];
		} else {
			if (CHSPEC_IS5G(pi->radio_chanspec)) {
				txgain =
				      nphy_tpc_5GHz_txgain_rev5
						   [txpi[core]];
			} else {
				if (NREV_GE(phyrev, 5) &&
				    (pi->srom_fem2g.extpagain == 3)) {
					txgain =
						nphy_tpc_txgain_HiPwrEPA
						[txpi[core]];
				} else {
					txgain = nphy_tpc_txgain_rev3
						 [txpi[core]];
				}
			}
		}

		rad_gain = (txgain >> 16) & ((1 << (32 - 16 + 1)) - 1);

		dac_gain = (txgain >> 8) & ((1 << (13 - 8 + 1)) - 1);

		bbmult = (txgain >> 0) & ((1 << (7 - 0 + 1)) - 1);

		mod_phy_reg(pi, ((core == PHY_CORE_0) ? 0x8f :
				 0xa5), (0x1 << 8), (0x1 << 8));

		write_phy_reg(pi, (core == PHY_CORE_0) ? 0xaa : 0xab, dac_gain);

		wlc_phy_table_write_nphy(pi, 7, 1, (0x110 + core), 16,
					 &rad_gain);

		wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &m1m2);
		m1m2 &= ((core == PHY_CORE_0) ? 0x00ff : 0xff00);
		m1m2 |= ((core == PHY_CORE_0) ? (bbmult << 8) : (bbmult << 0));
		wlc_phy_table_write_nphy(pi, 15, 1, 87, 16, &m1m2);

		if (PHY_IPA(pi)) {
			wlc_phy_table_read_nphy(pi,
						(core ==
						 PHY_CORE_0 ?
						 NPHY_TBL_ID_CORE1TXPWRCTL :
						 NPHY_TBL_ID_CORE2TXPWRCTL), 1,
						576 + txpi[core], 32,
						&rfpwr_offset);

			mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
				    0x29b, (0x1ff << 4),
				    ((s16) rfpwr_offset) << 4);

			mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
				    0x29b, (0x1 << 2), (1) << 2);
		}
	}

	and_phy_reg(pi, 0xbf, (u16) (~(0x1f << 0)));

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

static void
wlc_phy_txpwr_nphy_srom_convert(u8 *srom_max, u16 *pwr_offset,
				u8 tmp_max_pwr, u8 rate_start,
				u8 rate_end)
{
	u8 rate;
	u8 word_num, nibble_num;
	u8 tmp_nibble;

	for (rate = rate_start; rate <= rate_end; rate++) {
		word_num = (rate - rate_start) >> 2;
		nibble_num = (rate - rate_start) & 0x3;
		tmp_nibble = (pwr_offset[word_num] >> 4 * nibble_num) & 0xf;

		srom_max[rate] = tmp_max_pwr - 2 * tmp_nibble;
	}
}

static void
wlc_phy_txpwr_nphy_po_apply(u8 *srom_max, u8 pwr_offset,
			    u8 rate_start, u8 rate_end)
{
	u8 rate;

	for (rate = rate_start; rate <= rate_end; rate++)
		srom_max[rate] -= 2 * pwr_offset;
}

void
wlc_phy_ofdm_to_mcs_powers_nphy(u8 *power, u8 rate_mcs_start,
				u8 rate_mcs_end, u8 rate_ofdm_start)
{
	u8 rate1, rate2;

	rate2 = rate_ofdm_start;
	for (rate1 = rate_mcs_start; rate1 <= rate_mcs_end - 1; rate1++) {
		power[rate1] = power[rate2];
		rate2 += (rate1 == rate_mcs_start) ? 2 : 1;
	}
	power[rate_mcs_end] = power[rate_mcs_end - 1];
}

void
wlc_phy_mcs_to_ofdm_powers_nphy(u8 *power, u8 rate_ofdm_start,
				u8 rate_ofdm_end, u8 rate_mcs_start)
{
	u8 rate1, rate2;

	for (rate1 = rate_ofdm_start, rate2 = rate_mcs_start;
	     rate1 <= rate_ofdm_end; rate1++, rate2++) {
		power[rate1] = power[rate2];
		if (rate1 == rate_ofdm_start)
			power[++rate1] = power[rate2];
	}
}

void wlc_phy_txpwr_apply_nphy(struct brcms_phy *pi)
{
	uint rate1, rate2, band_num;
	u8 tmp_bw40po = 0, tmp_cddpo = 0, tmp_stbcpo = 0;
	u8 tmp_max_pwr = 0;
	u16 pwr_offsets1[2], *pwr_offsets2 = NULL;
	u8 *tx_srom_max_rate = NULL;

	for (band_num = 0; band_num < (CH_2G_GROUP + CH_5G_GROUP);
	     band_num++) {
		switch (band_num) {
		case 0:

			tmp_max_pwr = min(pi->nphy_pwrctrl_info[0].max_pwr_2g,
					  pi->nphy_pwrctrl_info[1].max_pwr_2g);

			pwr_offsets1[0] = pi->cck2gpo;
			wlc_phy_txpwr_nphy_srom_convert(pi->tx_srom_max_rate_2g,
							pwr_offsets1,
							tmp_max_pwr,
							TXP_FIRST_CCK,
							TXP_LAST_CCK);

			pwr_offsets1[0] = (u16) (pi->ofdm2gpo & 0xffff);
			pwr_offsets1[1] =
				(u16) (pi->ofdm2gpo >> 16) & 0xffff;

			pwr_offsets2 = pi->mcs2gpo;

			tmp_cddpo = pi->cdd2gpo;
			tmp_stbcpo = pi->stbc2gpo;
			tmp_bw40po = pi->bw402gpo;

			tx_srom_max_rate = pi->tx_srom_max_rate_2g;
			break;
		case 1:

			tmp_max_pwr = min(pi->nphy_pwrctrl_info[0].max_pwr_5gm,
					  pi->nphy_pwrctrl_info[1].max_pwr_5gm);

			pwr_offsets1[0] = (u16) (pi->ofdm5gpo & 0xffff);
			pwr_offsets1[1] =
				(u16) (pi->ofdm5gpo >> 16) & 0xffff;

			pwr_offsets2 = pi->mcs5gpo;

			tmp_cddpo = pi->cdd5gpo;
			tmp_stbcpo = pi->stbc5gpo;
			tmp_bw40po = pi->bw405gpo;

			tx_srom_max_rate = pi->tx_srom_max_rate_5g_mid;
			break;
		case 2:

			tmp_max_pwr = min(pi->nphy_pwrctrl_info[0].max_pwr_5gl,
					  pi->nphy_pwrctrl_info[1].max_pwr_5gl);

			pwr_offsets1[0] = (u16) (pi->ofdm5glpo & 0xffff);
			pwr_offsets1[1] =
				(u16) (pi->ofdm5glpo >> 16) & 0xffff;

			pwr_offsets2 = pi->mcs5glpo;

			tmp_cddpo = pi->cdd5glpo;
			tmp_stbcpo = pi->stbc5glpo;
			tmp_bw40po = pi->bw405glpo;

			tx_srom_max_rate = pi->tx_srom_max_rate_5g_low;
			break;
		case 3:

			tmp_max_pwr = min(pi->nphy_pwrctrl_info[0].max_pwr_5gh,
					  pi->nphy_pwrctrl_info[1].max_pwr_5gh);

			pwr_offsets1[0] = (u16) (pi->ofdm5ghpo & 0xffff);
			pwr_offsets1[1] =
				(u16) (pi->ofdm5ghpo >> 16) & 0xffff;

			pwr_offsets2 = pi->mcs5ghpo;

			tmp_cddpo = pi->cdd5ghpo;
			tmp_stbcpo = pi->stbc5ghpo;
			tmp_bw40po = pi->bw405ghpo;

			tx_srom_max_rate = pi->tx_srom_max_rate_5g_hi;
			break;
		}

		wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate, pwr_offsets1,
						tmp_max_pwr, TXP_FIRST_OFDM,
						TXP_LAST_OFDM);

		wlc_phy_ofdm_to_mcs_powers_nphy(tx_srom_max_rate,
						TXP_FIRST_MCS_20_SISO,
						TXP_LAST_MCS_20_SISO,
						TXP_FIRST_OFDM);

		wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate, pwr_offsets2,
						tmp_max_pwr,
						TXP_FIRST_MCS_20_CDD,
						TXP_LAST_MCS_20_CDD);

		wlc_phy_txpwr_nphy_po_apply(tx_srom_max_rate, tmp_cddpo,
					    TXP_FIRST_MCS_20_CDD,
					    TXP_LAST_MCS_20_CDD);

		wlc_phy_mcs_to_ofdm_powers_nphy(tx_srom_max_rate,
						TXP_FIRST_OFDM_20_CDD,
						TXP_LAST_OFDM_20_CDD,
						TXP_FIRST_MCS_20_CDD);

		wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate, pwr_offsets2,
						tmp_max_pwr,
						TXP_FIRST_MCS_20_STBC,
						TXP_LAST_MCS_20_STBC);

		wlc_phy_txpwr_nphy_po_apply(tx_srom_max_rate,
					    tmp_stbcpo,
					    TXP_FIRST_MCS_20_STBC,
					    TXP_LAST_MCS_20_STBC);

		wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate,
						&pwr_offsets2[2], tmp_max_pwr,
						TXP_FIRST_MCS_20_SDM,
						TXP_LAST_MCS_20_SDM);

		if (NPHY_IS_SROM_REINTERPRET) {
			wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate,
							&pwr_offsets2[4],
							tmp_max_pwr,
							TXP_FIRST_MCS_40_SISO,
							TXP_LAST_MCS_40_SISO);

			wlc_phy_mcs_to_ofdm_powers_nphy(tx_srom_max_rate,
							TXP_FIRST_OFDM_40_SISO,
							TXP_LAST_OFDM_40_SISO,
							TXP_FIRST_MCS_40_SISO);

			wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate,
							&pwr_offsets2[4],
							tmp_max_pwr,
							TXP_FIRST_MCS_40_CDD,
							TXP_LAST_MCS_40_CDD);

			wlc_phy_txpwr_nphy_po_apply(tx_srom_max_rate, tmp_cddpo,
						    TXP_FIRST_MCS_40_CDD,
						    TXP_LAST_MCS_40_CDD);

			wlc_phy_mcs_to_ofdm_powers_nphy(tx_srom_max_rate,
							TXP_FIRST_OFDM_40_CDD,
							TXP_LAST_OFDM_40_CDD,
							TXP_FIRST_MCS_40_CDD);

			wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate,
							&pwr_offsets2[4],
							tmp_max_pwr,
							TXP_FIRST_MCS_40_STBC,
							TXP_LAST_MCS_40_STBC);

			wlc_phy_txpwr_nphy_po_apply(tx_srom_max_rate,
						    tmp_stbcpo,
						    TXP_FIRST_MCS_40_STBC,
						    TXP_LAST_MCS_40_STBC);

			wlc_phy_txpwr_nphy_srom_convert(tx_srom_max_rate,
							&pwr_offsets2[6],
							tmp_max_pwr,
							TXP_FIRST_MCS_40_SDM,
							TXP_LAST_MCS_40_SDM);
		} else {
			for (rate1 = TXP_FIRST_OFDM_40_SISO, rate2 =
				     TXP_FIRST_OFDM;
			     rate1 <= TXP_LAST_MCS_40_SDM;
			     rate1++, rate2++)
				tx_srom_max_rate[rate1] =
					tx_srom_max_rate[rate2];
		}

		wlc_phy_txpwr_nphy_po_apply(tx_srom_max_rate,
					    tmp_bw40po,
					    TXP_FIRST_OFDM_40_SISO,
					    TXP_LAST_MCS_40_SDM);

		tx_srom_max_rate[TXP_MCS_32] =
			tx_srom_max_rate[TXP_FIRST_MCS_40_CDD];
	}

	return;
}

void wlc_phy_txpower_recalc_target_nphy(struct brcms_phy *pi)
{
	u8 tx_pwr_ctrl_state;
	wlc_phy_txpwr_limit_to_tbl_nphy(pi);
	wlc_phy_txpwrctrl_pwr_setup_nphy(pi);

	tx_pwr_ctrl_state = pi->nphy_txpwrctrl;

	if (D11REV_IS(pi->sh->corerev, 11) || D11REV_IS(pi->sh->corerev, 12)) {
		wlapi_bmac_mctrl(pi->sh->physhim, MCTL_PHYLOCK, MCTL_PHYLOCK);
		(void)bcma_read32(pi->d11core, D11REGOFFS(maccontrol));
		udelay(1);
	}

	wlc_phy_txpwrctrl_enable_nphy(pi, tx_pwr_ctrl_state);

	if (D11REV_IS(pi->sh->corerev, 11) || D11REV_IS(pi->sh->corerev, 12))
		wlapi_bmac_mctrl(pi->sh->physhim, MCTL_PHYLOCK, 0);
}

static bool wlc_phy_txpwr_ison_nphy(struct brcms_phy *pi)
{
	return read_phy_reg((pi), 0x1e7) & ((0x1 << 15) |
					    (0x1 << 14) | (0x1 << 13));
}

u16 wlc_phy_txpwr_idx_get_nphy(struct brcms_phy *pi)
{
	u16 tmp;
	u16 pwr_idx[2];

	if (wlc_phy_txpwr_ison_nphy(pi)) {
		pwr_idx[0] = wlc_phy_txpwr_idx_cur_get_nphy(pi, PHY_CORE_0);
		pwr_idx[1] = wlc_phy_txpwr_idx_cur_get_nphy(pi, PHY_CORE_1);

		tmp = (pwr_idx[0] << 8) | pwr_idx[1];
	} else {
		tmp = ((pi->nphy_txpwrindex[PHY_CORE_0].index_internal & 0xff)
			<< 8) |
			(pi->nphy_txpwrindex[PHY_CORE_1].index_internal & 0xff);
	}

	return tmp;
}

void wlc_phy_txpwr_papd_cal_nphy(struct brcms_phy *pi)
{
	if (PHY_IPA(pi)
	    && (pi->nphy_force_papd_cal
		|| (wlc_phy_txpwr_ison_nphy(pi)
		    &&
		    (((u32)
		      abs(wlc_phy_txpwr_idx_cur_get_nphy(pi, 0) -
			  pi->nphy_papd_tx_gain_at_last_cal[0]) >= 4)
		     || ((u32)
			 abs(wlc_phy_txpwr_idx_cur_get_nphy(pi, 1) -
			     pi->nphy_papd_tx_gain_at_last_cal[1]) >= 4)))))
		wlc_phy_a4(pi, true);
}

void wlc_phy_txpwrctrl_enable_nphy(struct brcms_phy *pi, u8 ctrl_type)
{
	u16 mask = 0, val = 0, ishw = 0;
	u8 ctr;
	uint core;
	u32 tbl_offset;
	u32 tbl_len;
	u16 regval[84];

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	switch (ctrl_type) {
	case PHY_TPC_HW_OFF:
	case PHY_TPC_HW_ON:
		pi->nphy_txpwrctrl = ctrl_type;
		break;
	default:
		break;
	}

	if (ctrl_type == PHY_TPC_HW_OFF) {
		if (wlc_phy_txpwr_ison_nphy(pi)) {
			for (core = 0; core < pi->pubpi.phy_corenum;
			     core++)
				pi->nphy_txpwr_idx[core] =
					wlc_phy_txpwr_idx_cur_get_nphy(
						pi,
						(u8) core);
		}

		tbl_len = 84;
		tbl_offset = 64;
		for (ctr = 0; ctr < tbl_len; ctr++)
			regval[ctr] = 0;
		wlc_phy_table_write_nphy(pi, 26, tbl_len, tbl_offset, 16,
					 regval);
		wlc_phy_table_write_nphy(pi, 27, tbl_len, tbl_offset, 16,
					 regval);

		and_phy_reg(pi, 0x1e7,
			    0xffff & ~((0x1 << 15) |
				       (0x1 << 14) |
				       (0x1 << 13)));

		or_phy_reg(pi, 0x8f, (0x1 << 8));
		or_phy_reg(pi, 0xa5, (0x1 << 8));
	} else {
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CORE1TXPWRCTL, 84, 64,
					 8, pi->adj_pwr_tbl_nphy);
		wlc_phy_table_write_nphy(pi, NPHY_TBL_ID_CORE2TXPWRCTL, 84, 64,
					 8, pi->adj_pwr_tbl_nphy);

		ishw = (ctrl_type == PHY_TPC_HW_ON) ? 0x1 : 0x0;
		mask = (0x1 << 14) | (0x1 << 13);
		val = (ishw << 14) | (ishw << 13);

		mask |= (0x1 << 15);
		val |= (ishw << 15);

		mod_phy_reg(pi, 0x1e7, mask, val);

		if (CHSPEC_IS5G(pi->radio_chanspec)) {
			mod_phy_reg(pi, 0x1e7, (0x7f << 0), 0x64);
			mod_phy_reg(pi, 0x222,
				    (0xff << 0), 0x64);
		}

		if ((pi->nphy_txpwr_idx[0] != 128)
		    && (pi->nphy_txpwr_idx[1] != 128))
			wlc_phy_txpwr_idx_cur_set_nphy(pi,
						       pi->
						       nphy_txpwr_idx
						       [0],
						       pi->
						       nphy_txpwr_idx
						       [1]);

		and_phy_reg(pi, 0x8f, ~(0x1 << 8));
		and_phy_reg(pi, 0xa5, ~(0x1 << 8));

		if (PHY_IPA(pi)) {
			mod_phy_reg(pi, (0 == PHY_CORE_0) ? 0x297 :
				    0x29b, (0x1 << 2), (0) << 2);

			mod_phy_reg(pi, (1 == PHY_CORE_0) ? 0x297 :
				    0x29b, (0x1 << 2), (0) << 2);
		}
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

void
wlc_phy_txpwr_index_nphy(struct brcms_phy *pi, u8 core_mask, s8 txpwrindex,
			 bool restore_cals)
{
	u8 core, txpwrctl_tbl;
	u16 tx_ind0, iq_ind0, lo_ind0;
	u16 m1m2;
	u32 txgain;
	u16 rad_gain, dac_gain;
	u8 bbmult;
	u32 iqcomp;
	u16 iqcomp_a, iqcomp_b;
	u32 locomp;
	u16 tmpval;
	u8 tx_pwr_ctrl_state;
	s32 rfpwr_offset;
	u16 regval[2];

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, true);

	tx_ind0 = 192;
	iq_ind0 = 320;
	lo_ind0 = 448;

	for (core = 0; core < pi->pubpi.phy_corenum; core++) {
		if ((core_mask & (1 << core)) == 0)
			continue;

		txpwrctl_tbl = (core == PHY_CORE_0) ? 26 : 27;

		if (txpwrindex < 0) {
			if (pi->nphy_txpwrindex[core].index < 0)
				continue;

			mod_phy_reg(pi, 0x8f,
				    (0x1 << 8),
				    pi->nphy_txpwrindex[core].
				    AfectrlOverride);
			mod_phy_reg(pi, 0xa5, (0x1 << 8),
				    pi->nphy_txpwrindex[core].
				    AfectrlOverride);

			write_phy_reg(pi, (core == PHY_CORE_0) ?
				      0xaa : 0xab,
				      pi->nphy_txpwrindex[core].AfeCtrlDacGain);

			wlc_phy_table_write_nphy(pi, 7, 1, (0x110 + core), 16,
						 &pi->nphy_txpwrindex[core].
						 rad_gain);

			wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &m1m2);
			m1m2 &= ((core == PHY_CORE_0) ? 0x00ff : 0xff00);
			m1m2 |= ((core == PHY_CORE_0) ?
				 (pi->nphy_txpwrindex[core].bbmult << 8) :
				 (pi->nphy_txpwrindex[core].bbmult << 0));
			wlc_phy_table_write_nphy(pi, 15, 1, 87, 16, &m1m2);

			if (restore_cals) {
				wlc_phy_table_write_nphy(
					pi, 15, 2, (80 + 2 * core), 16,
					&pi->nphy_txpwrindex[core].iqcomp_a);
				wlc_phy_table_write_nphy(
					pi, 15, 1, (85 + core), 16,
					&pi->nphy_txpwrindex[core].locomp);
				wlc_phy_table_write_nphy(
					pi, 15, 1, (93 + core), 16,
					&pi->nphy_txpwrindex[core].locomp);
			}

			wlc_phy_txpwrctrl_enable_nphy(pi, pi->nphy_txpwrctrl);

			pi->nphy_txpwrindex[core].index_internal =
				pi->nphy_txpwrindex[core].index_internal_save;
		} else {
			if (pi->nphy_txpwrindex[core].index < 0) {
				mod_phy_reg(pi, 0x8f,
					    (0x1 << 8),
					    pi->nphy_txpwrindex[core].
					    AfectrlOverride);
				mod_phy_reg(pi, 0xa5, (0x1 << 8),
					    pi->nphy_txpwrindex[core].
					    AfectrlOverride);

				pi->nphy_txpwrindex[core].AfeCtrlDacGain =
					read_phy_reg(pi, (core == PHY_CORE_0) ?
							 0xaa : 0xab);

				wlc_phy_table_read_nphy(pi, 7, 1,
							(0x110 + core), 16,
							&pi->
							nphy_txpwrindex[core].
							rad_gain);

				wlc_phy_table_read_nphy(pi, 15, 1, 87, 16,
							&tmpval);
				tmpval >>= ((core == PHY_CORE_0) ? 8 : 0);
				tmpval &= 0xff;
				pi->nphy_txpwrindex[core].bbmult = (u8) tmpval;

				wlc_phy_table_read_nphy(pi, 15, 2,
							(80 + 2 * core), 16,
							&pi->
							nphy_txpwrindex[core].
							iqcomp_a);

				wlc_phy_table_read_nphy(pi, 15, 1, (85 + core),
							16,
							&pi->
							nphy_txpwrindex[core].
							locomp);

				pi->nphy_txpwrindex[core].index_internal_save =
					pi->nphy_txpwrindex[core].
					index_internal;
			}

			tx_pwr_ctrl_state = pi->nphy_txpwrctrl;
			wlc_phy_txpwrctrl_enable_nphy(pi, PHY_TPC_HW_OFF);

			wlc_phy_table_read_nphy(pi, txpwrctl_tbl, 1,
						(tx_ind0 + txpwrindex), 32,
						&txgain);

			rad_gain = (txgain >> 16) &
				   ((1 << (32 - 16 + 1)) - 1);

			dac_gain = (txgain >> 8) & ((1 << (13 - 8 + 1)) - 1);
			bbmult = (txgain >> 0) & ((1 << (7 - 0 + 1)) - 1);

			mod_phy_reg(pi, ((core == PHY_CORE_0) ? 0x8f :
					 0xa5), (0x1 << 8), (0x1 << 8));

			write_phy_reg(pi, (core == PHY_CORE_0) ?
				      0xaa : 0xab, dac_gain);

			wlc_phy_table_write_nphy(pi, 7, 1, (0x110 + core), 16,
						 &rad_gain);

			wlc_phy_table_read_nphy(pi, 15, 1, 87, 16, &m1m2);
			m1m2 &= ((core == PHY_CORE_0) ? 0x00ff : 0xff00);
			m1m2 |= ((core == PHY_CORE_0) ?
				(bbmult << 8) : (bbmult << 0));

			wlc_phy_table_write_nphy(pi, 15, 1, 87, 16, &m1m2);

			wlc_phy_table_read_nphy(pi, txpwrctl_tbl, 1,
						(iq_ind0 + txpwrindex), 32,
						&iqcomp);
			iqcomp_a = (iqcomp >> 10) & ((1 << (19 - 10 + 1)) - 1);
			iqcomp_b = (iqcomp >> 0) & ((1 << (9 - 0 + 1)) - 1);

			if (restore_cals) {
				regval[0] = (u16) iqcomp_a;
				regval[1] = (u16) iqcomp_b;
				wlc_phy_table_write_nphy(pi, 15, 2,
							 (80 + 2 * core), 16,
							 regval);
			}

			wlc_phy_table_read_nphy(pi, txpwrctl_tbl, 1,
						(lo_ind0 + txpwrindex), 32,
						&locomp);
			if (restore_cals)
				wlc_phy_table_write_nphy(pi, 15, 1, (85 + core),
							 16, &locomp);

			if (PHY_IPA(pi)) {
				wlc_phy_table_read_nphy(pi,
						(core == PHY_CORE_0 ?
						 NPHY_TBL_ID_CORE1TXPWRCTL :
						 NPHY_TBL_ID_CORE2TXPWRCTL),
						1, 576 + txpwrindex, 32,
						&rfpwr_offset);

				mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
					    0x29b, (0x1ff << 4),
					    ((s16) rfpwr_offset) << 4);

				mod_phy_reg(pi, (core == PHY_CORE_0) ? 0x297 :
					    0x29b, (0x1 << 2), (1) << 2);
			}

			wlc_phy_txpwrctrl_enable_nphy(pi, tx_pwr_ctrl_state);
		}

		pi->nphy_txpwrindex[core].index = txpwrindex;
	}

	if (pi->phyhang_avoid)
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
}

void
wlc_phy_txpower_sromlimit_get_nphy(struct brcms_phy *pi, uint chan, u8 *max_pwr,
				   u8 txp_rate_idx)
{
	u8 chan_freq_range;

	chan_freq_range = wlc_phy_get_chan_freq_range_nphy(pi, chan);
	switch (chan_freq_range) {
	case WL_CHAN_FREQ_RANGE_2G:
		*max_pwr = pi->tx_srom_max_rate_2g[txp_rate_idx];
		break;
	case WL_CHAN_FREQ_RANGE_5GM:
		*max_pwr = pi->tx_srom_max_rate_5g_mid[txp_rate_idx];
		break;
	case WL_CHAN_FREQ_RANGE_5GL:
		*max_pwr = pi->tx_srom_max_rate_5g_low[txp_rate_idx];
		break;
	case WL_CHAN_FREQ_RANGE_5GH:
		*max_pwr = pi->tx_srom_max_rate_5g_hi[txp_rate_idx];
		break;
	default:
		*max_pwr = pi->tx_srom_max_rate_2g[txp_rate_idx];
		break;
	}

	return;
}

void wlc_phy_stay_in_carriersearch_nphy(struct brcms_phy *pi, bool enable)
{
	u16 clip_off[] = { 0xffff, 0xffff };

	if (enable) {
		if (pi->nphy_deaf_count == 0) {
			pi->classifier_state =
				wlc_phy_classifier_nphy(pi, 0, 0);
			wlc_phy_classifier_nphy(pi, (0x7 << 0), 4);
			wlc_phy_clip_det_nphy(pi, 0, pi->clip_state);
			wlc_phy_clip_det_nphy(pi, 1, clip_off);
		}

		pi->nphy_deaf_count++;

		wlc_phy_resetcca_nphy(pi);
	} else {
		pi->nphy_deaf_count--;

		if (pi->nphy_deaf_count == 0) {
			wlc_phy_classifier_nphy(pi, (0x7 << 0),
						pi->classifier_state);
			wlc_phy_clip_det_nphy(pi, 1, pi->clip_state);
		}
	}
}

void wlc_nphy_deaf_mode(struct brcms_phy *pi, bool mode)
{
	wlapi_suspend_mac_and_wait(pi->sh->physhim);

	if (mode) {
		if (pi->nphy_deaf_count == 0)
			wlc_phy_stay_in_carriersearch_nphy(pi, true);
	} else if (pi->nphy_deaf_count > 0) {
		wlc_phy_stay_in_carriersearch_nphy(pi, false);
	}

	wlapi_enable_mac(pi->sh->physhim);
}

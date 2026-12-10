// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2010 Broadcom Corporation
 */

#ifndef	_BRCM_PHY_RADIO_H_
#define	_BRCM_PHY_RADIO_H_

#define	RADIO_IDCODE			0x01

#define RADIO_DEFAULT_CORE		0




#define	RADIO_2055_READ_OFF		0x100
#define	RADIO_2057_READ_OFF		0x200

#define	RADIO_2064_READ_OFF		0x200

#define RADIO_MIMO_CORESEL_OFF		0x0
#define RADIO_MIMO_CORESEL_CORE1	0x1
#define RADIO_MIMO_CORESEL_CORE2	0x2
#define RADIO_MIMO_CORESEL_ALLRX	0x5
#define RADIO_MIMO_CORESEL_ALLRXTX	0x7
#define RADIO_2056_SYN                           (0x0 << 12)
#define RADIO_2056_TX0                           (0x2 << 12)
#define RADIO_2056_TX1                           (0x3 << 12)
#define RADIO_2056_RX0                           (0x6 << 12)
#define RADIO_2056_RX1                           (0x7 << 12)
#define RADIO_2056_ALLTX                         (0xe << 12)
#define RADIO_2056_ALLRX                         (0xf << 12)
#define RADIO_2056_SYN_COM_CTRL                  0x8
#define RADIO_2056_SYN_COM_PU                    0x9
#define RADIO_2056_SYN_COM_RESET                 0xb
#define RADIO_2056_SYN_RESERVED_ADDR27           0x1b
#define RADIO_2056_SYN_RESERVED_ADDR28           0x1c
#define RADIO_2056_SYN_RESERVED_ADDR29           0x1d
#define RADIO_2056_SYN_RESERVED_ADDR30           0x1e
#define RADIO_2056_SYN_RESERVED_ADDR31           0x1f
#define RADIO_2056_SYN_GPIO_MASTER1              0x20
#define RADIO_2056_SYN_TEMPPROCSENSE             0x25
#define RADIO_2056_SYN_LPO                       0x28
#define RADIO_2056_SYN_RCCAL_CTRL0               0x2e
#define RADIO_2056_SYN_PLL_MAST2                 0x3d
#define RADIO_2056_SYN_PLL_MAST3                 0x3e
#define RADIO_2056_SYN_PLL_REFDIV                0x46
#define RADIO_2056_SYN_PLL_CP2                   0x49
#define RADIO_2056_SYN_PLL_LOOPFILTER1           0x4b
#define RADIO_2056_SYN_PLL_LOOPFILTER2           0x4c
#define RADIO_2056_SYN_PLL_LOOPFILTER3           0x4d
#define RADIO_2056_SYN_PLL_LOOPFILTER4           0x4e
#define RADIO_2056_SYN_PLL_LOOPFILTER5           0x4f
#define RADIO_2056_SYN_PLL_MMD1                  0x50
#define RADIO_2056_SYN_PLL_MMD2                  0x51
#define RADIO_2056_SYN_PLL_VCOCAL1               0x56
#define RADIO_2056_SYN_PLL_VCOCAL2               0x57
#define RADIO_2056_SYN_PLL_VCOCAL12              0x60
#define RADIO_2056_SYN_LOGEN_VCOBUF1             0x70
#define RADIO_2056_SYN_LOGEN_MIXER2              0x72
#define RADIO_2056_SYN_LOGEN_BUF3                0x75
#define RADIO_2056_SYN_LOGEN_BUF4                0x76
#define RADIO_2056_TX_RESERVED_ADDR30            0x1e
#define RADIO_2056_TX_RESERVED_ADDR31            0x1f
#define RADIO_2056_TX_LOFT_FINE_I                0x21
#define RADIO_2056_TX_LOFT_FINE_Q                0x22
#define RADIO_2056_TX_LOFT_COARSE_I              0x23
#define RADIO_2056_TX_LOFT_COARSE_Q              0x24
#define RADIO_2056_TX_RXIQCAL_TXMUX              0x27
#define RADIO_2056_TX_TX_SSI_MASTER              0x28
#define RADIO_2056_TX_IQCAL_VCM_HG               0x29
#define RADIO_2056_TX_IQCAL_IDAC                 0x2a
#define RADIO_2056_TX_TSSI_VCM                   0x2b
#define RADIO_2056_TX_TX_AMP_DET                 0x2c
#define RADIO_2056_TX_TX_SSI_MUX                 0x2d
#define RADIO_2056_TX_TSSIA                      0x2e
#define RADIO_2056_TX_TSSIG                      0x2f
#define RADIO_2056_TX_TSSI_MISC1                 0x30
#define RADIO_2056_TX_TSSI_MISC2                 0x31
#define RADIO_2056_TX_TSSI_MISC3                 0x32
#define RADIO_2056_TX_PA_SPARE1                  0x33
#define RADIO_2056_TX_PA_SPARE2                  0x34
#define RADIO_2056_TX_INTPAA_MASTER              0x35
#define RADIO_2056_TX_INTPAA_BOOST_TUNE          0x37
#define RADIO_2056_TX_INTPAA_IAUX_STAT           0x38
#define RADIO_2056_TX_INTPAA_IMAIN_STAT          0x3a
#define RADIO_2056_TX_INTPAA_CASCBIAS            0x3c
#define RADIO_2056_TX_INTPAG_MASTER              0x3f
#define RADIO_2056_TX_INTPAG_BOOST_TUNE          0x41
#define RADIO_2056_TX_INTPAG_IAUX_STAT           0x42
#define RADIO_2056_TX_INTPAG_IMAIN_STAT          0x44
#define RADIO_2056_TX_INTPAG_CASCBIAS            0x46
#define RADIO_2056_TX_PADA_CASCBIAS              0x4b
#define RADIO_2056_TX_PADA_BOOST_TUNE            0x4d
#define RADIO_2056_TX_PADG_IDAC                  0x50
#define RADIO_2056_TX_PADG_BOOST_TUNE            0x53
#define RADIO_2056_TX_PGAA_BOOST_TUNE            0x58
#define RADIO_2056_TX_PGAG_BOOST_TUNE            0x5e
#define RADIO_2056_TX_MIXA_BOOST_TUNE            0x62
#define RADIO_2056_TX_MIXG_BOOST_TUNE            0x64
#define RADIO_2056_TX_TXLPF_RCCAL                0x69
#define RADIO_2056_TX_TXLPF_IDAC_4               0x78
#define RADIO_2056_TX_TXSPARE1                   0x7d
#define RADIO_2056_TX_TXSPARE2                   0x7e
#define RADIO_2056_RX_RESERVED_ADDR30            0x1e
#define RADIO_2056_RX_RESERVED_ADDR31            0x1f
#define RADIO_2056_RX_RXIQCAL_RXMUX              0x20
#define RADIO_2056_RX_RSSI_GAIN                  0x23
#define RADIO_2056_RX_RSSI_POLE                  0x29
#define RADIO_2056_RX_RSSI_MISC                  0x2b
#define RADIO_2056_RX_LNAA_MASTER                0x2c
#define RADIO_2056_RX_LNAA_TUNE                  0x2d
#define RADIO_2056_RX_BIASPOLE_LNAA1_IDAC        0x30
#define RADIO_2056_RX_LNAA2_IDAC                 0x31
#define RADIO_2056_RX_LNAG_MASTER                0x33
#define RADIO_2056_RX_LNAG_TUNE                  0x34
#define RADIO_2056_RX_BIASPOLE_LNAG1_IDAC        0x37
#define RADIO_2056_RX_LNAG2_IDAC                 0x38
#define RADIO_2056_RX_MIXA_LOB_BIAS              0x3d
#define RADIO_2056_RX_MIXA_CMFB_IDAC             0x3f
#define RADIO_2056_RX_MIXA_BIAS_AUX              0x40
#define RADIO_2056_RX_MIXA_BIAS_MAIN             0x41
#define RADIO_2056_RX_MIXA_MAST_BIAS             0x43
#define RADIO_2056_RX_MIXG_CMFB_IDAC             0x49
#define RADIO_2056_RX_RXLPF_RCCAL_HPC            0x62
#define RADIO_2056_RX_RXLPF_RCCAL_LPC            0x6b
#define RADIO_2056_RX_UNUSED                     0x71
#define RADIO_2056_RX_VGA_MASTER                 0x72
#define RADIO_2056_RX_TXFBMIX_A                  0x79
#define RADIO_2056_RX_TXFBMIX_G                  0x7a
#define RADIO_2056_RX_RXSPARE2                   0x7c
#define RADIO_2056_VCM_MASK			0x1c
#define RADIO_2056_RSSI_VCM_SHIFT	0x02

#endif				/* _BRCM_PHY_RADIO_H_ */

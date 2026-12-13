/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_REGS_H_
#define ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_REGS_H_

#include <zephyr/sys/util.h>

/* Register map and fields, sections 3.4.1 and 3.4.2. */
#define DW_CTRL        0x00
#define DW_CTRL_IDMAC  BIT(25)
#define DW_CTRL_DMA    BIT(5)
#define DW_CTRL_IRQ    BIT(4)
#define DW_DMA_RESET   BIT(2)
#define DW_FIFO_RESET  BIT(1)
#define DW_RESET       GENMASK(2, 0)
#define DW_PWREN       0x04
#define DW_CLKDIV      0x08
#define DW_CLKENA      0x10
#define DW_TMOUT       0x14
#define DW_CTYPE       0x18
#define DW_BLKSIZ      0x1c
#define DW_BYTCNT      0x20
#define DW_INTMASK     0x24
#define DW_CMDARG      0x28
#define DW_CMD         0x2c
#define DW_START       BIT(31)
#define DW_SWITCH      BIT(28)
#define DW_HOLD        BIT(29)
#define DW_UPDATE      BIT(21)
#define DW_INIT        BIT(15)
#define DW_STOP        BIT(14)
#define DW_WAIT        BIT(13)
#define DW_AUTO_STOP   BIT(12)
#define DW_WRITE       BIT(10)
#define DW_DATA        BIT(9)
#define DW_CRC         BIT(8)
#define DW_LONG        BIT(7)
#define DW_RESP        BIT(6)
#define DW_RESP_REG(i) (0x30 + 4U * (i))
#define DW_MINTSTS     0x40
#define DW_RINTSTS     0x44
#define DW_STATUS      0x48
#define DW_DMA_REQ     BIT(31)
#define DW_COUNT       GENMASK(29, 17)
#define DW_DATA_ACTIVE BIT(10)
#define DW_BUSY        BIT(9)
#define DW_FIFOTH      0x4c
#define DW_CDETECT     0x50
#define DW_UHS         0x74
#define DW_BMOD        0x80
#define DW_BMOD_DE     BIT(7)
#define DW_BMOD_FB     BIT(1)
#define DW_BMOD_SWR    BIT(0)
#define DW_DBADDR      0x88
#define DW_IDSTS       0x8c
#define DW_ID_FSM      GENMASK(16, 13)
#define DW_ID_AIS      BIT(9)
#define DW_ID_NIS      BIT(8)
#define DW_ID_CES      BIT(5)
#define DW_ID_DU       BIT(4)
#define DW_ID_FBE      BIT(2)
#define DW_ID_RI       BIT(1)
#define DW_ID_TI       BIT(0)
#define DW_ID_ERRORS   (DW_ID_CES | DW_ID_DU | DW_ID_FBE)
#define DW_ID_EVENTS   (DW_ID_ERRORS | DW_ID_RI | DW_ID_TI | DW_ID_AIS | DW_ID_NIS)
#define DW_IDINTEN     0x90
#define DW_CARDTHRCTL  0x100
#define DW_FIFO        0x200
#define DW_FIFO_WORDS  256U

/* Table 3-1. The error bits are independent of command/data completion. */
#define DW_EBE        BIT(15)
#define DW_ACD        BIT(14)
#define DW_SBE        BIT(13)
#define DW_HLE        BIT(12)
#define DW_FRUN       BIT(11)
#define DW_VOLT_EVENT BIT(10) /* HTO during ordinary commands */
#define DW_HTO        BIT(10)
#define DW_DRTO       BIT(9)
#define DW_RTO        BIT(8)
#define DW_DCRC       BIT(7)
#define DW_RCRC       BIT(6)
#define DW_RXDR       BIT(5)
#define DW_TXDR       BIT(4)
#define DW_DTO        BIT(3)
#define DW_DONE       BIT(2)
#define DW_RE         BIT(1)
#define DW_CD         BIT(0)
#define DW_TIMEOUTS   (DW_HTO | DW_DRTO | DW_RTO)
#define DW_ERRORS     (DW_TIMEOUTS | DW_EBE | DW_SBE | DW_FRUN | DW_HLE | DW_DCRC | DW_RE)

#endif /* ZEPHYR_DRIVERS_SDHC_SDHC_DW_MMC_REGS_H_ */

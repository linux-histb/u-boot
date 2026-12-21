/* SPDX-License-Identifier: GPL-2.0+ */
#ifndef HISTB_MMC_H
#define HISTB_MMC_H

struct mmc;

int histb_mmc_calibrate_hs400(struct mmc *mmc);

#endif

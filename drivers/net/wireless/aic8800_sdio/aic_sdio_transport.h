/* SPDX-License-Identifier: GPL-2.0 */
#ifndef AIC_SDIO_TRANSPORT_H
#define AIC_SDIO_TRANSPORT_H

#include <linux/types.h>

struct sdio_func;

bool aicbsp_get_load_fw_in_fdrv(void);
void get_fw_path(char *fw_path);
int get_testmode(void);
struct sdio_func *get_sdio_func(void);
void set_irq_handler(void *fn);
void *aicwf_prealloc_txq_alloc(size_t size);

#endif

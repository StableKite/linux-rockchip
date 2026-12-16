/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _DHD_STATIC_BUF_H_
#define _DHD_STATIC_BUF_H_

#if defined(BCMDHD_MDRIVER) && !defined(DHD_STATIC_IN_DRIVER)
void *dhd_wlan_mem_prealloc(unsigned int bus_type, int index, int section, unsigned long size);
#else
void *dhd_wlan_mem_prealloc(int section, unsigned long size);
#endif
#ifdef DHD_STATIC_IN_DRIVER
int dhd_static_buf_init(void);
void dhd_static_buf_exit(void);
#endif

#endif /* _DHD_STATIC_BUF_H_ */

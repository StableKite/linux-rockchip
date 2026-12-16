/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __CEDRUS_A733_ENC_DMA_H
#define __CEDRUS_A733_ENC_DMA_H

#include <linux/io.h>
#include <linux/types.h>

struct cedrus_a733_enc_frame {
	dma_addr_t input_dma;
	dma_addr_t output_dma;
	/* Macroblock-aligned coded dimensions, including any padding. */
	u32 width;
	u32 height;
	u32 stride;
	u32 input_size;
	u32 output_size;
};

/* The caller owns an idle encoder and both contiguous DMA mappings. */
int cedrus_a733_enc_program_dma(void __iomem *base,
				const struct cedrus_a733_enc_frame *frame);

/* Read the bit count after the codec has finished writing the output. */
u32 cedrus_a733_enc_read_bits(void __iomem *base);
int cedrus_a733_enc_payload_bytes(u32 reported_bits, u32 capacity, u32 *payload);

#endif

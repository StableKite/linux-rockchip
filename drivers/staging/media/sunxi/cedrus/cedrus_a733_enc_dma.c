// SPDX-License-Identifier: GPL-2.0-only
/*
 * A733 encoder input and bitstream DMA registers.
 *
 * The register and address formats follow the A733 encoder in linux-cubie.
 */

#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/sizes.h>

#include "cedrus_a733_enc_dma.h"

#define A733_ENCPP_PIC_INFO		0xa00
#define A733_ENCPP_PIC_STRIDE		0xa04
#define A733_ENCPP_INPUT_STRIDE		0xa14
#define A733_ENCPP_SCALER_SIZE		0xa2c
#define A733_ENCPP_INPUT_LUMA		0xa78
#define A733_ENCPP_INPUT_CHROMA		0xa7c
#define A733_ENCPP_PIC_WIDTH		GENMASK(31, 16)
#define A733_ENCPP_PIC_HEIGHT		GENMASK(15, 0)
#define A733_ENCPP_STRIDE		GENMASK(26, 16)
#define A733_ENCPP_SCALER_WIDTH		GENMASK(10, 0)
#define A733_ENCPP_SCALER_HEIGHT	GENMASK(26, 16)

#define A733_ENC_STM_START		0xb80
#define A733_ENC_STM_END		0xb84
#define A733_ENC_STM_BIT_OFFSET		0xb88
#define A733_ENC_STM_BIT_MAX		0xb8c
#define A733_ENC_STM_BIT_LEN		0xb90
#define A733_ENC_STM_ADDR_SHIFT		8

int cedrus_a733_enc_program_dma(void __iomem *base,
				const struct cedrus_a733_enc_frame *frame)
{
	u32 width = frame->width, height = frame->height, stride = frame->stride;
	u64 input = frame->input_dma, output = frame->output_dma;
	u32 output_size = frame->output_size;
	u64 luma_size, frame_size, input_last, output_last;
	u32 width_units, height_units, stride_units;

	if (!width || !height || !IS_ALIGNED(width | height, 16) || stride < width ||
	    !IS_ALIGNED(stride, 16) || !IS_ALIGNED(input, 16) ||
	    !output_size || !IS_ALIGNED(output, SZ_256) ||
	    !IS_ALIGNED(output_size, SZ_256))
		return -EINVAL;

	if (width > FIELD_MAX(A733_ENCPP_SCALER_WIDTH) * 8 ||
	    height > FIELD_MAX(A733_ENCPP_SCALER_HEIGHT) * 8 ||
	    stride > FIELD_MAX(A733_ENCPP_STRIDE) * 16 ||
	    output_size > U32_MAX / 8)
		return -ERANGE;

	luma_size = (u64)stride * height;
	frame_size = luma_size + luma_size / 2;
	if (frame_size > frame->input_size)
		return -EINVAL;

	/*
	 * Keep both directions in the 32-bit device DMA aperture. The
	 * bitstream registers use 256-byte units, unlike the ENCPP input.
	 */
	if (input > U32_MAX || frame_size - 1 > U32_MAX - input ||
	    output > U32_MAX || output_size - 1 > U32_MAX - output)
		return -ERANGE;

	input_last = input + frame_size - 1;
	output_last = output + output_size - 1;
	if (input <= output_last && output <= input_last)
		return -EINVAL;

	width_units = DIV_ROUND_UP(width, 8);
	height_units = DIV_ROUND_UP(height, 8);
	stride_units = stride / 16;

	writel(FIELD_PREP(A733_ENCPP_PIC_WIDTH, width_units) |
	       FIELD_PREP(A733_ENCPP_PIC_HEIGHT, height_units),
	       base + A733_ENCPP_PIC_INFO);
	writel(FIELD_PREP(A733_ENCPP_STRIDE, stride_units), base + A733_ENCPP_PIC_STRIDE);
	writel(stride_units, base + A733_ENCPP_INPUT_STRIDE);
	writel(FIELD_PREP(A733_ENCPP_SCALER_WIDTH, width_units) |
	       FIELD_PREP(A733_ENCPP_SCALER_HEIGHT, height_units),
	       base + A733_ENCPP_SCALER_SIZE);
	writel(input, base + A733_ENCPP_INPUT_LUMA);
	writel(input + luma_size, base + A733_ENCPP_INPUT_CHROMA);

	writel(output >> A733_ENC_STM_ADDR_SHIFT, base + A733_ENC_STM_START);
	writel(output_last >> A733_ENC_STM_ADDR_SHIFT, base + A733_ENC_STM_END);
	writel(0, base + A733_ENC_STM_BIT_OFFSET);
	writel(output_size * 8, base + A733_ENC_STM_BIT_MAX);
	writel(0, base + A733_ENC_STM_BIT_LEN);

	return 0;
}

u32 cedrus_a733_enc_read_bits(void __iomem *base)
{
	return readl(base + A733_ENC_STM_BIT_LEN);
}

int cedrus_a733_enc_payload_bytes(u32 reported_bits, u32 capacity, u32 *payload)
{
	u32 bytes = reported_bits / 8 + !!(reported_bits % 8);

	if (bytes > capacity)
		return -EOVERFLOW;

	*payload = bytes;
	return 0;
}

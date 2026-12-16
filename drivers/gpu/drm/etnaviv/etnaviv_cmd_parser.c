// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2015-2018 Etnaviv Project
 */

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/sort.h>

#include "etnaviv_drv.h"
#include "etnaviv_gem.h"
#include "etnaviv_gpu.h"
#include "etnaviv_mmu.h"

#include "cmdstream.xml.h"
#include "state.xml.h"

#define EXTRACT(val, field) (((val) & field##__MASK) >> field##__SHIFT)

struct etna_validation_state {
	struct etnaviv_gpu *gpu;
	const struct drm_etnaviv_gem_submit_reloc *relocs;
	unsigned int num_relocs;
	u32 *start;
};

static const struct {
	u16 offset;
	u16 size;
} etnaviv_sensitive_states[] __initconst = {
#define ST(start, num) { (start) >> 2, (num) }
	/* 2D */
	ST(0x1200, 1),
	ST(0x1228, 1),
	ST(0x1238, 1),
	ST(0x1284, 1),
	ST(0x128c, 1),
	ST(0x1304, 1),
	ST(0x1310, 1),
	ST(0x1318, 1),
	ST(0x12800, 4),
	ST(0x128a0, 4),
	ST(0x128c0, 4),
	ST(0x12970, 4),
	ST(0x12a00, 8),
	ST(0x12b40, 8),
	ST(0x12b80, 8),
	ST(0x12ce0, 8),
	/* 3D */
	ST(0x0644, 1),
	ST(0x064c, 1),
	ST(0x0680, 8),
	ST(0x086c, 1),
	ST(0x1028, 1),
	ST(0x1410, 1),
	ST(0x1430, 1),
	ST(0x1458, 1),
	ST(0x1460, 8),
	ST(0x1480, 8),
	ST(0x1500, 8),
	ST(0x1520, 8),
	ST(0x1608, 1),
	ST(0x1610, 1),
	ST(0x1658, 1),
	ST(0x165c, 1),
	ST(0x1664, 1),
	ST(0x1668, 1),
	ST(0x16a4, 1),
	ST(0x16c0, 8),
	ST(0x16e0, 8),
	ST(0x1740, 8),
	ST(0x17c0, 8),
	ST(0x17e0, 8),
	ST(0x2400, 14 * 16),
	ST(0x3824, 1),
	ST(0x10800, 32 * 16),
	ST(0x14600, 16),
	ST(0x14800, 8 * 8),
#undef ST
};

#define ETNAVIV_STATES_SIZE (VIV_FE_LOAD_STATE_HEADER_OFFSET__MASK + 1u)
static DECLARE_BITMAP(etnaviv_states, ETNAVIV_STATES_SIZE);

void __init etnaviv_validate_init(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(etnaviv_sensitive_states); i++)
		bitmap_set(etnaviv_states, etnaviv_sensitive_states[i].offset,
			   etnaviv_sensitive_states[i].size);
}

static void etnaviv_warn_if_non_sensitive(struct etna_validation_state *state,
	unsigned int buf_offset, unsigned int state_addr)
{
	if (state->num_relocs && state->relocs->submit_offset < buf_offset) {
		dev_warn_once(state->gpu->dev,
			      "%s: relocation for non-sensitive state 0x%x at offset %u\n",
			      __func__, state_addr,
			      state->relocs->submit_offset);
		while (state->num_relocs &&
		       state->relocs->submit_offset < buf_offset) {
			state->relocs++;
			state->num_relocs--;
		}
	}
}

static bool etnaviv_validate_load_state(struct etna_validation_state *state,
	u32 *ptr, unsigned int state_offset, unsigned int num)
{
	unsigned int size = min(ETNAVIV_STATES_SIZE, state_offset + num);
	unsigned int st_offset = state_offset, buf_offset;

	for_each_set_bit_from(st_offset, etnaviv_states, size) {
		buf_offset = (ptr - state->start +
			      st_offset - state_offset) * 4;

		etnaviv_warn_if_non_sensitive(state, buf_offset, st_offset * 4);
		if (state->num_relocs &&
		    state->relocs->submit_offset == buf_offset) {
			state->relocs++;
			state->num_relocs--;
			continue;
		}

		dev_warn_ratelimited(state->gpu->dev,
				     "%s: load state touches restricted state 0x%x at offset %u\n",
				     __func__, st_offset * 4, buf_offset);
		return false;
	}

	if (state->num_relocs) {
		buf_offset = (ptr - state->start + num) * 4;
		etnaviv_warn_if_non_sensitive(state, buf_offset, st_offset * 4 +
					      state->relocs->submit_offset -
					      buf_offset);
	}

	return true;
}

static uint8_t cmd_length[32] = {
	[FE_OPCODE_DRAW_PRIMITIVES] = 4,
	[FE_OPCODE_DRAW_INDEXED_PRIMITIVES] = 6,
	[FE_OPCODE_DRAW_INSTANCED] = 4,
	[FE_OPCODE_NOP] = 2,
	[FE_OPCODE_STALL] = 2,
};

bool etnaviv_cmd_validate_one(struct etnaviv_gpu *gpu, u32 *stream,
			      unsigned int size,
			      struct drm_etnaviv_gem_submit_reloc *relocs,
			      unsigned int reloc_size)
{
	struct etna_validation_state state;
	u32 *buf = stream;
	u32 *end = buf + size;

	state.gpu = gpu;
	state.relocs = relocs;
	state.num_relocs = reloc_size;
	state.start = stream;

	while (buf < end) {
		u32 cmd = *buf;
		unsigned int len, n, off;
		unsigned int op = cmd >> 27;

		switch (op) {
		case FE_OPCODE_LOAD_STATE:
			n = EXTRACT(cmd, VIV_FE_LOAD_STATE_HEADER_COUNT);
			len = ALIGN(1 + n, 2);
			if (buf + len > end)
				break;

			off = EXTRACT(cmd, VIV_FE_LOAD_STATE_HEADER_OFFSET);
			if (!etnaviv_validate_load_state(&state, buf + 1,
							 off, n))
				return false;
			break;

		case FE_OPCODE_DRAW_2D:
			n = EXTRACT(cmd, VIV_FE_DRAW_2D_HEADER_COUNT);
			if (n == 0)
				n = 256;
			len = 2 + n * 2;
			break;

		default:
			len = cmd_length[op];
			if (len == 0) {
				dev_err(gpu->dev, "%s: op %u not permitted at offset %tu\n",
					__func__, op, buf - state.start);
				return false;
			}
			break;
		}

		buf += len;
	}

	if (buf > end) {
		dev_err(gpu->dev, "%s: commands overflow end of buffer: %tu > %u\n",
			__func__, buf - state.start, size);
		return false;
	}

	return true;
}

/* A733 HW_V83 NN state used by the Mesa Cubie emitter. */
#define VIVS_PA_SYSTEM_MODE			0x00a28
#define VIVS_PA_SYSTEM_MODE_ML			0x00000011
#define VIVS_PS_NN_INST_ADDR			0x010a0
#define VIVS_PS_UNK10A4				0x010a4
#define VIVS_GL_NN_CONFIG			0x03930
#define VIVS_GL_OCB_REMAP_START			0x0393c
#define VIVS_GL_OCB_REMAP_END			0x03940
#define VIVS_GL_UNK03968			0x03968
#define VIVS_GL_SP_PROGRAM_INDEX		0x0396c
#define VIVS_GL_SP_PROGRAM_DATA0		0x03970
#define VIVS_GL_SP_PROGRAM_DATA1		0x03974

#define ETNA_VIP_NN_DESC_SIZE			192
#define ETNA_VIP_NN_DESC_ALIGN			64
#define ETNA_VIP_NN_INST_TAG			BIT(0)
#define ETNA_VIP_NN_CONFIG			0x0493e040
#define ETNA_VIP_NN_CONTROL			0x00451440

/* The 512 KiB pool must also accommodate the FE ring. */
#define ETNA_VIP_CMDBUF_LIMIT			SZ_256K

#define ETNA_VIP_WEIGHTS_HEADER_BYTES		64
#define ETNA_VIP_WEIGHTS_STREAM_ALIGN		64
#define ETNA_VIP_WEIGHTS_CORES			8
#define ETNA_VIP_WEIGHTS_STREAM_WORD		7
#define ETNA_VIP_WEIGHTS_LUT_BYTES		4160
/* Bound the resident coefficient copy for the single active NN job. */
#define ETNA_VIP_WEIGHTS_MAX_BYTES		SZ_64M

struct etnaviv_vip_range {
	u64 start;
	u64 end;
	const struct etnaviv_gem_submit_bo *bo;
};

struct etnaviv_vip_desc_ref {
	const struct etnaviv_vip_range *range;
	unsigned int word;
};

struct etnaviv_vip_job_desc {
	__le32 words[ETNA_VIP_NN_DESC_SIZE / sizeof(__le32)];
	__le32 weights_header[ETNA_VIP_WEIGHTS_HEADER_BYTES / sizeof(__le32)];
	const void *weights_src;
	u32 weights_addr;
	u32 weights_bytes;
	u32 weights_offset;
	unsigned int word;
};

struct etnaviv_vip_commands {
	u32 *stream;
	unsigned int size;
	struct etnaviv_vip_range *ranges;
	struct etnaviv_vip_desc_ref *descs;
	unsigned int nr_ranges;
	unsigned int nr_descs;
	unsigned int sp_word;
};

static int etnaviv_vip_compare_ranges(const void *left, const void *right)
{
	const struct etnaviv_vip_range *a = left, *b = right;

	if (a->start != b->start)
		return a->start < b->start ? -1 : 1;
	return (a->end > b->end) - (a->end < b->end);
}

static const struct etnaviv_vip_range *
etnaviv_vip_lookup_range(const struct etnaviv_vip_commands *state, u32 addr,
			 u64 bytes, u32 permission)
{
	unsigned int lo = 0, hi = state->nr_ranges;
	const struct etnaviv_vip_range *range;

	/* Distinct BO mappings in the same context do not overlap. */
	while (lo < hi) {
		unsigned int mid = lo + (hi - lo) / 2;

		if (addr < state->ranges[mid].start)
			hi = mid;
		else
			lo = mid + 1;
	}

	if (!lo || !bytes)
		return NULL;

	range = &state->ranges[lo - 1];
	if ((u64)addr + bytes > range->end || !(range->bo->flags & permission))
		return NULL;

	return range;
}

/* Word layout: Mesa Cubie etna_nn_params, HW_V83 with NN_CMD_SUPPORT_SLICE. */
static bool etnaviv_vip_validate_nn_images(const struct etnaviv_vip_commands *state,
					   const __le32 *desc)
{
	u32 op = le32_to_cpu(desc[0]);
	u32 in_shape = le32_to_cpu(desc[1]);
	u32 out_shape = le32_to_cpu(desc[3]);
	u32 out_depth = FIELD_GET(GENMASK(13, 0), le32_to_cpu(desc[4]));
	u32 weights = le32_to_cpu(desc[5]);
	u32 in_addr = le32_to_cpu(desc[6]);
	u32 out_addr = le32_to_cpu(desc[7]);
	u32 cache_stride = le32_to_cpu(desc[8]);
	u32 in_stride = le32_to_cpu(desc[16]);
	u32 out_stride = le32_to_cpu(desc[17]);
	u32 stride_high = le32_to_cpu(desc[26]);
	u32 pooling = FIELD_GET(GENMASK(28, 27), op);
	u32 in_depth = FIELD_GET(GENMASK(19, 6), op);
	u32 in_width = FIELD_GET(GENMASK(18, 6), in_shape);
	u32 in_height = FIELD_GET(GENMASK(31, 19), in_shape);
	u32 out_width = FIELD_GET(GENMASK(18, 6), out_shape);
	u32 out_height = FIELD_GET(GENMASK(31, 19), out_shape);
	u32 in_plane, out_plane;

	/* Packed int8 convolution without wrapping, SRAM DMA or image caches. */
	if ((op & BIT(0)) || (in_shape & GENMASK(5, 0)) ||
	    (le32_to_cpu(desc[2]) & BIT(7)) ||
	    (weights & GENMASK(31, 26)) || (cache_stride & GENMASK(5, 0)) ||
	    (le32_to_cpu(desc[15]) & (GENMASK(21, 19) | GENMASK(1, 0))) ||
	    (le32_to_cpu(desc[18]) & GENMASK(25, 0)) ||
	    (le32_to_cpu(desc[20]) & GENMASK(25, 0)) ||
	    (le32_to_cpu(desc[22]) & BIT(16)))
		return false;

	/* FIRST_PIXEL doubles the logical dimensions and keeps packed strides. */
	if (pooling == 3) {
		if ((op & BIT(29)) || ((out_width | out_height) & 1))
			return false;
		out_width /= 2;
		out_height /= 2;
	} else if (pooling || !(op & BIT(29))) {
		return false;
	}

	in_plane = in_width * in_height;
	out_plane = out_width * out_height;
	if ((in_stride & 0xffff) != in_width ||
	    (out_stride & 0xffff) != out_width ||
	    ((in_stride >> 16) | ((stride_high & 0xffff) << 16)) != in_plane ||
	    ((cache_stride >> 16) | (stride_high & 0xffff0000)) != out_plane)
		return false;

	return etnaviv_vip_lookup_range(state, in_addr, (u64)in_plane * in_depth,
					ETNA_SUBMIT_BO_READ) &&
	       etnaviv_vip_lookup_range(state, out_addr, (u64)out_plane * out_depth,
					ETNA_SUBMIT_BO_WRITE);
}

static const void *etnaviv_vip_read_bo(const struct etnaviv_vip_range *range, u32 addr)
{
	struct etnaviv_gem_object *obj = range->bo->obj;
	void *map;

	/* Mesa writes NN metadata to native GEM buffers with WC mappings. */
	if (obj->base.import_attach || obj->userptr.mm ||
	    (obj->flags & ETNA_BO_CACHE_MASK) != ETNA_BO_WC)
		return ERR_PTR(-EOPNOTSUPP);

	map = etnaviv_gem_vmap(&obj->base);
	if (IS_ERR(map))
		return map;
	if (!map)
		return ERR_PTR(-ENOMEM);

	return map + (addr - range->start);
}

static int etnaviv_vip_prepare_weights(const struct etnaviv_vip_commands *state,
				       struct etnaviv_vip_job_desc *job)
{
	u32 addr = le32_to_cpu(job->words[5]) << 6;
	u32 depth = FIELD_GET(GENMASK(13, 0), le32_to_cpu(job->words[4]));
	u32 cores = min_t(u32, depth, ETNA_VIP_WEIGHTS_CORES);
	u64 bytes = sizeof(job->weights_header);
	const struct etnaviv_vip_range *range;
	const __le32 *header = job->weights_header;
	const void *src;
	u32 map, symbols = 0;
	unsigned int i;

	range = etnaviv_vip_lookup_range(state, addr, bytes, ETNA_SUBMIT_BO_READ);
	if (!range)
		return -EINVAL;
	src = etnaviv_vip_read_bo(range, addr);
	if (IS_ERR(src))
		return PTR_ERR(src);

	/* V8 Mesa header with no precode, run-length table or mean bias. */
	memcpy(job->weights_header, src, sizeof(job->weights_header));
	if (header[0] != cpu_to_le32(0x10) ||
	    header[1] || header[2] || header[3] || header[4] || header[6] || header[15])
		return -EINVAL;

	map = le32_to_cpu(header[5]);
	for (i = 0; i < 8; i++, map >>= 4) {
		u32 symbol = map & 0xf;

		if (symbol >= 8 || (symbols & BIT(symbol)))
			return -EINVAL;
		symbols |= BIT(symbol);
	}

	/* Each encoded core stream ends at the next 64-byte boundary. */
	for (i = 0; i < ETNA_VIP_WEIGHTS_CORES; i++) {
		u32 bits = le32_to_cpu(header[ETNA_VIP_WEIGHTS_STREAM_WORD + i]);

		if (!!bits != (i < cores))
			return -EINVAL;
		bytes += ALIGN(DIV_ROUND_UP((u64)bits, 8), ETNA_VIP_WEIGHTS_STREAM_ALIGN);
	}

	bytes += depth * sizeof(u32);
	if (le32_to_cpu(job->words[18]) & BIT(26))
		bytes += depth * sizeof(u32);
	if (le32_to_cpu(job->words[0]) & BIT(30))
		bytes += ETNA_VIP_WEIGHTS_LUT_BYTES;

	if (bytes > U32_MAX - ETNA_VIP_WEIGHTS_STREAM_ALIGN || addr + bytes > range->end)
		return -EINVAL;

	job->weights_addr = addr;
	job->weights_src = src;
	job->weights_bytes = bytes;

	return 0;
}

static int etnaviv_vip_compare_weights(const void *left, const void *right)
{
	const struct etnaviv_vip_job_desc *a = left, *b = right;

	return (a->weights_addr > b->weights_addr) - (a->weights_addr < b->weights_addr);
}

static int etnaviv_vip_seal_weights(struct etnaviv_gem_submit *submit,
				    struct etnaviv_vip_job_desc *jobs, unsigned int count)
{
	struct etnaviv_vram_mapping *mapping;
	struct drm_gem_object *obj;
	u64 total = 0;
	unsigned int i;
	void *map;
	int ret = 0;

	sort(jobs, count, sizeof(*jobs), etnaviv_vip_compare_weights, NULL);
	for (i = 0; i < count; i++) {
		struct etnaviv_vip_job_desc *job = &jobs[i];

		if (i && job->weights_addr == jobs[i - 1].weights_addr) {
			const struct etnaviv_vip_job_desc *prev = &jobs[i - 1];

			if (job->weights_bytes != prev->weights_bytes ||
			    memcmp(job->weights_header, prev->weights_header,
				   sizeof(job->weights_header)))
				return -EINVAL;
			job->weights_offset = prev->weights_offset;
			continue;
		}

		job->weights_offset = total;
		total += ALIGN(job->weights_bytes, ETNA_VIP_WEIGHTS_STREAM_ALIGN);
		if (total > ETNA_VIP_WEIGHTS_MAX_BYTES)
			return -E2BIG;
	}

	obj = etnaviv_gem_new_kernel_ro(submit->gpu->drm, total);
	if (IS_ERR(obj))
		return PTR_ERR(obj);

	map = etnaviv_gem_vmap(obj);
	if (IS_ERR_OR_NULL(map)) {
		ret = map ? PTR_ERR(map) : -ENOMEM;
		goto put_obj;
	}

	for (i = 0; i < count; i++) {
		const struct etnaviv_vip_job_desc *job = &jobs[i];
		const size_t header_size = sizeof(job->weights_header);
		void *dest = map + job->weights_offset;

		if (i && job->weights_offset == jobs[i - 1].weights_offset)
			continue;

		/* Preserve the header used to size the copy, even if the source changed. */
		memcpy(dest, job->weights_header, header_size);
		memcpy(dest + header_size, job->weights_src + header_size,
		       job->weights_bytes - header_size);
		memset(dest + job->weights_bytes, 0,
		       ALIGN(job->weights_bytes, ETNA_VIP_WEIGHTS_STREAM_ALIGN) -
		       job->weights_bytes);
	}

	mapping = etnaviv_gem_mapping_get(obj, submit->mmu_context, 0);
	if (IS_ERR(mapping))
		ret = PTR_ERR(mapping);
	else
		submit->vip_weights = mapping;

put_obj:
	drm_gem_object_put(obj);
	return ret;
}

static int etnaviv_vip_seal_descriptors(struct etnaviv_gem_submit *submit,
				       struct etnaviv_vip_commands *state)
{
	struct etnaviv_cmdbuf *cmdbuf = &submit->cmdbuf;
	u32 offset = ALIGN(cmdbuf->size, ETNA_VIP_NN_DESC_ALIGN);
	struct etnaviv_vip_job_desc *jobs;
	u32 *stream = state->stream;
	u32 i, va;
	int ret;

	if (!state->nr_descs)
		return 0;

	jobs = kvmalloc_array(state->nr_descs, sizeof(*jobs), GFP_KERNEL);
	if (!jobs)
		return -ENOMEM;

	for (i = 0; i < state->nr_descs; i++) {
		const struct etnaviv_vip_desc_ref *ref = &state->descs[i];
		struct etnaviv_vip_job_desc *job = &jobs[i];
		u32 addr = stream[ref->word] & ~ETNA_VIP_NN_INST_TAG;
		const void *src = etnaviv_vip_read_bo(ref->range, addr);

		if (IS_ERR(src)) {
			ret = PTR_ERR(src);
			goto free_jobs;
		}

		job->word = ref->word;
		memcpy(job->words, src, sizeof(job->words));
		if (!etnaviv_vip_validate_nn_images(state, job->words)) {
			ret = -EINVAL;
			goto free_jobs;
		}

		ret = etnaviv_vip_prepare_weights(state, job);
		if (ret)
			goto free_jobs;
	}

	/* Bound and seal the V8 envelope; decoding the payload is a separate gate. */
	ret = etnaviv_vip_seal_weights(submit, jobs, state->nr_descs);
	if (ret)
		goto free_jobs;

	va = etnaviv_cmdbuf_get_va(cmdbuf, &submit->mmu_context->cmdbuf_mapping);
	for (i = 0; i < state->nr_descs; i++, offset += ETNA_VIP_NN_DESC_SIZE) {
		struct etnaviv_vip_job_desc *job = &jobs[i];
		u32 weights = submit->vip_weights->iova + job->weights_offset;

		/* The FE's LINK size ends before this GPU read-only trailer. */
		job->words[5] = cpu_to_le32(weights >> 6);
		memcpy(cmdbuf->vaddr + offset, job->words, sizeof(job->words));
		stream[job->word] = (va + offset) |
				    (stream[job->word] & ETNA_VIP_NN_INST_TAG);
	}

free_jobs:
	kvfree(jobs);
	return ret;
}

static bool etnaviv_vip_validate_state(struct etnaviv_vip_commands *state,
				       u32 reg, u32 value)
{
	/* Fixed HW_V83 LUT program from Mesa etna_ml_emit_sp_lut_program(). */
	static const u32 sp_program[] = {
		0x00020002, 0x00000000, 0x00000f07, 0x00000000,
		0x00000400, 0x00000000, 0x08000000, 0x0000493b,
		0x00000000, 0x00004a4b, 0x220325a2, 0x00010005,
		0x15951242, 0x00001010,
	};
	u32 flush_mask = VIVS_GL_FLUSH_CACHE_DEPTH | VIVS_GL_FLUSH_CACHE_COLOR |
			 VIVS_GL_FLUSH_CACHE_SHADER_L1 | VIVS_GL_FLUSH_CACHE_UNK10 |
			 VIVS_GL_FLUSH_CACHE_UNK11;

	if (state->sp_word) {
		unsigned int index = state->sp_word - 1;
		u32 port = index & 1 ? VIVS_GL_SP_PROGRAM_DATA1 : VIVS_GL_SP_PROGRAM_DATA0;

		if (reg != port || value != sp_program[index])
			return false;
		state->sp_word = index + 1 == ARRAY_SIZE(sp_program) ? 0 : index + 2;
		return true;
	}

	switch (reg) {
	case VIVS_PA_SYSTEM_MODE:
		return value == VIVS_PA_SYSTEM_MODE_ML;
	case VIVS_GL_API_MODE:
		return value == VIVS_GL_API_MODE_OPENCL;
	case VIVS_GL_FLUSH_CACHE:
		return !(value & ~flush_mask);
	case VIVS_GL_OCB_REMAP_START:
	case VIVS_GL_OCB_REMAP_END:
	case VIVS_PS_UNK10A4:
		return !value;
	case VIVS_GL_NN_CONFIG:
		return value == ETNA_VIP_NN_CONFIG;
	case VIVS_GL_UNK03968:
		return value == ETNA_VIP_NN_CONTROL;
	case VIVS_GL_SP_PROGRAM_INDEX:
		if (value)
			return false;
		state->sp_word = 1;
		return true;
	default:
		return false;
	}
}

int etnaviv_vip_cmd_prepare(struct etnaviv_gem_submit *submit,
			    struct etnaviv_cmdbuf_suballoc *suballoc,
			    u32 *stream, unsigned int size)
{
	struct etnaviv_vip_commands *state;
	unsigned int max_descs, pos, len, n, reg, i;
	u32 cmd_bytes, offset, trailer;
	int ret = -EINVAL;

	/* FE packets occupy pairs of words, including LOAD_STATE padding. */
	if ((size & 1) || size > SZ_128K / sizeof(*stream))
		return -EINVAL;
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return -ENOMEM;

	max_descs = min_t(unsigned int, size / 2, ETNA_VIP_CMDBUF_LIMIT / ETNA_VIP_NN_DESC_SIZE);
	state->descs = kvmalloc_array(max_descs, sizeof(*state->descs), GFP_KERNEL);
	state->ranges = kvmalloc_array(submit->nr_bos, sizeof(*state->ranges), GFP_KERNEL);
	if (!state->ranges || !state->descs) {
		ret = -ENOMEM;
		goto out;
	}

	for (i = 0; i < submit->nr_bos; i++) {
		const struct etnaviv_gem_submit_bo *bo = &submit->bos[i];
		struct etnaviv_vip_range *range = &state->ranges[i];

		range->start = bo->mapping->iova;
		range->end = range->start + bo->obj->base.size;
		range->bo = bo;
	}
	state->nr_ranges = submit->nr_bos;
	if (state->nr_ranges > 1)
		sort(state->ranges, state->nr_ranges, sizeof(*state->ranges),
		     etnaviv_vip_compare_ranges, NULL);

	for (pos = 0; pos < size; pos += len) {
		u32 header = stream[pos];

		/* Mesa compares its zero padding with the original BSP stream. */
		if (header == VIV_FE_NOP_HEADER_OP_NOP || (!header && !stream[pos + 1])) {
			if (state->sp_word || stream[pos + 1])
				goto out;
			stream[pos] = VIV_FE_NOP_HEADER_OP_NOP;
			len = 2;
			continue;
		}

		if ((header & VIV_FE_LOAD_STATE_HEADER_OP__MASK) !=
		    VIV_FE_LOAD_STATE_HEADER_OP_LOAD_STATE ||
		    header & VIV_FE_LOAD_STATE_HEADER_FIXP)
			goto out;
		n = EXTRACT(header, VIV_FE_LOAD_STATE_HEADER_COUNT);
		len = ALIGN(1 + n, 2);
		if (!n || len > size - pos)
			goto out;
		reg = EXTRACT(header, VIV_FE_LOAD_STATE_HEADER_OFFSET) * sizeof(u32);
		for (i = 0; i < n; i++, reg += sizeof(u32)) {
			unsigned int word = pos + 1 + i;
			const struct etnaviv_vip_range *range;
			u32 addr;

			if (reg != VIVS_PS_NN_INST_ADDR || state->sp_word) {
				if (!etnaviv_vip_validate_state(state, reg, stream[word]))
					goto out;
				continue;
			}

			addr = stream[word] & ~ETNA_VIP_NN_INST_TAG;
			if (!IS_ALIGNED(addr, ETNA_VIP_NN_DESC_ALIGN))
				goto out;
			range = etnaviv_vip_lookup_range(state, addr, ETNA_VIP_NN_DESC_SIZE,
							 ETNA_SUBMIT_BO_READ);
			if (!range)
				goto out;
			if (state->nr_descs == max_descs) {
				ret = -E2BIG;
				goto out;
			}
			state->descs[state->nr_descs++] = (struct etnaviv_vip_desc_ref) {
				.range = range,
				.word = word,
			};
		}
	}
	if (state->sp_word)
		goto out;

	/* Reserve here so the scheduler never waits for space owned by other jobs. */
	cmd_bytes = size * sizeof(*stream) + sizeof(u64);
	offset = ALIGN(cmd_bytes, ETNA_VIP_NN_DESC_ALIGN);
	trailer = state->nr_descs ? offset - cmd_bytes +
		  state->nr_descs * ETNA_VIP_NN_DESC_SIZE : 0;
	if (cmd_bytes + trailer > ETNA_VIP_CMDBUF_LIMIT) {
		ret = -E2BIG;
		goto out;
	}

	ret = etnaviv_cmdbuf_init(suballoc, &submit->cmdbuf, cmd_bytes, trailer);
	if (ret)
		goto out;

	state->stream = stream;
	state->size = size;
	submit->vip_cmds = state;
	return 0;

out:
	kvfree(state->descs);
	kvfree(state->ranges);
	kfree(state);
	return ret;
}

void etnaviv_vip_cmd_cleanup(struct etnaviv_gem_submit *submit)
{
	struct etnaviv_vip_commands *state = submit->vip_cmds;

	if (!state)
		return;

	submit->vip_cmds = NULL;
	kvfree(state->stream);
	kvfree(state->descs);
	kvfree(state->ranges);
	kfree(state);
}

int etnaviv_vip_cmd_seal(struct etnaviv_gem_submit *submit)
{
	struct etnaviv_vip_commands *state = submit->vip_cmds;
	int ret;

	/* A resubmitted job keeps the original descriptor and coefficient copies. */
	if (!state)
		return 0;

	ret = etnaviv_vip_seal_descriptors(submit, state);
	if (ret)
		return ret;

	if (state->size)
		memcpy(submit->cmdbuf.vaddr, state->stream, state->size * sizeof(*state->stream));
	etnaviv_vip_cmd_cleanup(submit);
	return 0;
}

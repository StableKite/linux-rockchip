# SPDX-License-Identifier: GPL-2.0
obj-$(CONFIG_VIDEO_SUNXI_CEDRUS) += sunxi-cedrus.o

sunxi-cedrus-y = cedrus.o cedrus_video.o cedrus_hw.o cedrus_dec.o \
		 cedrus_mpeg2.o cedrus_h264.o cedrus_h265.o \
		 cedrus_vp8.o cedrus_enc_h264.o

obj-$(CONFIG_VIDEO_SUNXI_CEDRUS_A733_ENC) += cedrus-a733-encoder.o
cedrus-a733-encoder-y := cedrus_a733_enc_platform.o cedrus_a733_enc_power.o \
			 cedrus_a733_enc_job.o cedrus_a733_enc_video.o \
			 cedrus_a733_enc_avc.o cedrus_a733_enc_dma.o

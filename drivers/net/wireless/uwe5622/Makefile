ifneq ($(CONFIG_AW_WIFI_DEVICE_UWE5622)$(CONFIG_RK_WIFI_DEVICE_UWE5622),)
obj-y += unisocwcn/
endif
obj-$(CONFIG_WLAN_UWE5622)    += unisocwifi/
obj-$(CONFIG_TTY_OVERY_SDIO)  += tty-sdio/

uwe5622_src := $(if $(filter /%,$(src)),$(src),$(srctree)/$(src))
UNISOC_BSP_INCLUDE := $(abspath $(uwe5622_src)/unisocwcn/include)
export UNISOC_BSP_INCLUDE

UNISOC_FW_PATH_CONFIG := "/lib/firmware/uwe5622/"
export UNISOC_FW_PATH_CONFIG

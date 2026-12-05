#pragma once
#include "audio_format.h"

#define CFG_TUSB_OS                 OPT_OS_FREERTOS
#define CFG_TUD_ENABLED             1
#define CFG_TUD_MAX_SPEED           OPT_MODE_HIGH_SPEED
#define CFG_TUSB_MEM_SECTION
/* DWC2 BUFFER DMA + periodic-transfer interrupt. In slave mode (the default)
 * the USB interrupt moved every word of every packet through the hardware
 * FIFO by hand, ~16 000 packets/s, and re-armed the feedback endpoint every
 * microframe; core 1's audio task was held off up to 0.9 ms and two-packet
 * losses showed up as 23-frame slips. DMA buffers must own whole 64-byte cache
 * lines: the driver syncs the cache around every transfer. */
#define CFG_TUD_DWC2_DMA_ENABLE     1
#define CFG_TUD_DWC2_PTI_ENABLE     1
#define CFG_TUSB_MEM_ALIGN          TU_ATTR_ALIGNED(64)
#define CFG_TUD_ENDPOINT0_SIZE      64

#define CFG_TUD_CDC                 0
#define CFG_TUD_MSC                 0
#define CFG_TUD_HID                 0
#define CFG_TUD_MIDI                0
#define CFG_TUD_VENDOR              0
#define CFG_TUD_AUDIO               1
/* USB network adapter (CDC-NCM, usbnic.c): only in the configuration that
 * has it (usb_descriptors.c); the driver is always built. NTB sizes and
 * counts are TinyUSB's defaults (one 3200-byte block each way). */
#define CFG_TUD_NCM                 1

#define CFG_TUD_AUDIO_ENABLE_EP_IN          1
#define CFG_TUD_AUDIO_ENABLE_EP_OUT         1
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP    1
#define CFG_TUD_AUDIO_ENABLE_INTERRUPT_EP   0
#define CFG_TUD_AUDIO_EP_IN_FLOW_CONTROL    0   /* packet sizes come from the direct path */
#define CFG_TUD_AUDIO_CTRL_BUF_SZ           64

#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX      AUDIO_EP_SZ_MAX
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ   AUDIO_SW_BUF_SZ
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX       AUDIO_EP_SZ_MAX
#define CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ    AUDIO_SW_BUF_SZ

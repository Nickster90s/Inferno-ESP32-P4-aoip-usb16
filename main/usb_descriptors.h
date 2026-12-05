#pragma once
#define UAC2_ENT_IT_USB      0x01   /* host playback -> device */
#define UAC2_ENT_OT_NET      0x02
#define UAC2_ENT_IT_NET      0x03   /* device -> host capture */
#define UAC2_ENT_OT_USB      0x04
#define UAC2_ENT_CLOCK       0x05

#define UAC2_ITF_AC          0
#define UAC2_ITF_AS_OUT      1
#define UAC2_ITF_AS_IN       2

#define UAC2_EP_OUT          0x01
#define UAC2_EP_FB           0x81
#define UAC2_EP_IN           0x82
#define UAC2_FB_INTERVAL     4      /* 2^(4-1) microframes = 1 ms */

/* USB network adapter (CDC-NCM), when switched on (usbnic.c) */
#define NCM_ITF              3      /* + 4: data */
#define NCM_EP_NOTIF         0x83
#define NCM_EP_OUT           0x03
#define NCM_EP_IN            0x84

#include <stdint.h>
#include <stdbool.h>
void usb_desc_set_serial(const uint8_t mac[6]);
/* With the network adapter: another product id (hosts cache descriptors per
 * id), five interfaces, and the computer's MAC address as a string. */
void usb_desc_set_nic(bool on, const uint8_t host_mac[6]);

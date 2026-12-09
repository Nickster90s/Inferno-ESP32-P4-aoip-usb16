/* UAC2 16-in / 16-out asynchronous device, 32 bit. ONE sample rate per boot:
 * the network's (rate.h), chosen in the controller. The host sees a
 * fixed-rate device; a rate change reboots and re-enumerates. */
#include <stdio.h>
#include <string.h>
#include "tusb.h"
#include "usb_descriptors.h"

#define USB_VID 0xCAFE      /* TinyUSB development IDs - replace before release */
#define USB_PID 0x4016
#define USB_PID_NIC 0x4017   /* with the network adapter */

static tusb_desc_device_t desc_device = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC, .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VID, .idProduct = USB_PID, .bcdDevice = 0x0002,     /* 2: 32-bit samples; hosts cache descriptors per version */
    .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3,
    .bNumConfigurations = 1,
};
uint8_t const *tud_descriptor_device_cb(void) { return (uint8_t const *)&desc_device; }

#define AC_CONTENT_LEN (TUD_AUDIO20_DESC_CLK_SRC_LEN + \
                        2 * TUD_AUDIO20_DESC_INPUT_TERM_LEN + \
                        2 * TUD_AUDIO20_DESC_OUTPUT_TERM_LEN)
#define AS_OUT_LEN (2 * TUD_AUDIO20_DESC_STD_AS_LEN + TUD_AUDIO20_DESC_CS_AS_INT_LEN + \
                    TUD_AUDIO20_DESC_TYPE_I_FORMAT_LEN + TUD_AUDIO20_DESC_STD_AS_ISO_EP_LEN + \
                    TUD_AUDIO20_DESC_CS_AS_ISO_EP_LEN + TUD_AUDIO20_DESC_STD_AS_ISO_FB_EP_LEN)
#define AS_IN_LEN  (2 * TUD_AUDIO20_DESC_STD_AS_LEN + TUD_AUDIO20_DESC_CS_AS_INT_LEN + \
                    TUD_AUDIO20_DESC_TYPE_I_FORMAT_LEN + TUD_AUDIO20_DESC_STD_AS_ISO_EP_LEN + \
                    TUD_AUDIO20_DESC_CS_AS_ISO_EP_LEN)
#define AUDIO_FUNC_LEN (TUD_AUDIO20_DESC_IAD_LEN + TUD_AUDIO20_DESC_STD_AC_LEN + \
                        TUD_AUDIO20_DESC_CS_AC_LEN + AC_CONTENT_LEN + AS_OUT_LEN + AS_IN_LEN)
#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + AUDIO_FUNC_LEN)
#define CONFIG_NIC_LEN   (CONFIG_TOTAL_LEN + TUD_CDC_NCM_DESC_LEN)

#define CH_CFG AUDIO20_CHANNEL_CONFIG_NON_PREDEFINED
#define ISO_ASYNC_DATA ((uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS | TUSB_ISO_EP_ATT_DATA))

/* The audio function, the same in both configurations. */
#define AUDIO_FUNCTION \
    TUD_AUDIO20_DESC_IAD(UAC2_ITF_AC, 3, 0), \
    TUD_AUDIO20_DESC_STD_AC(UAC2_ITF_AC, 0, 0), \
    TUD_AUDIO20_DESC_CS_AC(0x0200, AUDIO20_FUNC_IO_BOX, AC_CONTENT_LEN, 0), \
    TUD_AUDIO20_DESC_CLK_SRC(UAC2_ENT_CLOCK, AUDIO20_CLOCK_SOURCE_ATT_INT_PRO_CLK, \
    (uint8_t)((AUDIO20_CTRL_RW << 0) | (AUDIO20_CTRL_R << 2)), 0, 0), \
    TUD_AUDIO20_DESC_INPUT_TERM(UAC2_ENT_IT_USB, 0x0101, 0, UAC2_ENT_CLOCK, \
    AUDIO_N_CH, CH_CFG, 0, 0, 0), \
    TUD_AUDIO20_DESC_OUTPUT_TERM(UAC2_ENT_OT_NET, 0x0603, 0, UAC2_ENT_IT_USB, \
    UAC2_ENT_CLOCK, 0, 0), \
    TUD_AUDIO20_DESC_INPUT_TERM(UAC2_ENT_IT_NET, 0x0603, 0, UAC2_ENT_CLOCK, \
    AUDIO_N_CH, CH_CFG, 0, 0, 0), \
    TUD_AUDIO20_DESC_OUTPUT_TERM(UAC2_ENT_OT_USB, 0x0101, 0, UAC2_ENT_IT_NET, \
    UAC2_ENT_CLOCK, 0, 0), \
    /* host -> device (to the network) */ \
    TUD_AUDIO20_DESC_STD_AS_INT(UAC2_ITF_AS_OUT, 0, 0, 0), \
    TUD_AUDIO20_DESC_STD_AS_INT(UAC2_ITF_AS_OUT, 1, 2, 0), \
    TUD_AUDIO20_DESC_CS_AS_INT(UAC2_ENT_IT_USB, 0, AUDIO20_FORMAT_TYPE_I, \
    AUDIO20_DATA_FORMAT_TYPE_I_PCM, AUDIO_N_CH, CH_CFG, 0), \
    TUD_AUDIO20_DESC_TYPE_I_FORMAT(AUDIO_BYTES_PER_SAMPLE, AUDIO_BIT_RESOLUTION), \
    TUD_AUDIO20_DESC_STD_AS_ISO_EP(UAC2_EP_OUT, ISO_ASYNC_DATA, AUDIO_EP_SZ_MAX, 1), \
    TUD_AUDIO20_DESC_CS_AS_ISO_EP(AUDIO20_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK, 0, \
    AUDIO20_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, 8), \
    TUD_AUDIO20_DESC_STD_AS_ISO_FB_EP(UAC2_EP_FB, 4, UAC2_FB_INTERVAL), \
    /* device -> host (from the network) */ \
    TUD_AUDIO20_DESC_STD_AS_INT(UAC2_ITF_AS_IN, 0, 0, 0), \
    TUD_AUDIO20_DESC_STD_AS_INT(UAC2_ITF_AS_IN, 1, 1, 0), \
    TUD_AUDIO20_DESC_CS_AS_INT(UAC2_ENT_OT_USB, 0, AUDIO20_FORMAT_TYPE_I, \
    AUDIO20_DATA_FORMAT_TYPE_I_PCM, AUDIO_N_CH, CH_CFG, 0), \
    TUD_AUDIO20_DESC_TYPE_I_FORMAT(AUDIO_BYTES_PER_SAMPLE, AUDIO_BIT_RESOLUTION), \
    TUD_AUDIO20_DESC_STD_AS_ISO_EP(UAC2_EP_IN, ISO_ASYNC_DATA, AUDIO_EP_SZ_MAX, 1), \
    TUD_AUDIO20_DESC_CS_AS_ISO_EP(AUDIO20_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK, 0, \
    AUDIO20_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_UNDEFINED, 0)

static const uint8_t desc_configuration[] = {
    TUD_CONFIG_DESCRIPTOR(1, 3, 0, CONFIG_TOTAL_LEN, 0, 500),
    AUDIO_FUNCTION
};
TU_VERIFY_STATIC(sizeof(desc_configuration) == CONFIG_TOTAL_LEN, "config length");

static const uint8_t desc_configuration_nic[] = {
    TUD_CONFIG_DESCRIPTOR(1, 5, 0, CONFIG_NIC_LEN, 0, 500),
    AUDIO_FUNCTION,
    TUD_CDC_NCM_DESCRIPTOR(NCM_ITF, 4, 5, NCM_EP_NOTIF, 64, NCM_EP_OUT, NCM_EP_IN, 512, CFG_TUD_NET_MTU),
};
TU_VERIFY_STATIC(sizeof(desc_configuration_nic) == CONFIG_NIC_LEN, "config length (nic)");

static bool s_nic;

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) { (void)index; return s_nic ? desc_configuration_nic : desc_configuration; }

static char s_serial[13] = "000000000000";
static char s_host_mac[13] = "000000000000";
static char const *strings[] = { "", "N-Series", "N-Series USB16", s_serial, "N-Series USB16 Network", s_host_mac };
static uint16_t _desc_str[40];

void usb_desc_set_serial(const uint8_t mac[6])
{
    snprintf(s_serial, sizeof(s_serial), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void usb_desc_set_nic(bool on, const uint8_t m[6])
{
    s_nic = on;
    desc_device.idProduct = on ? USB_PID_NIC : USB_PID;
    snprintf(s_host_mac, sizeof(s_host_mac), "%02X%02X%02X%02X%02X%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    (void)langid;
    size_t n;
    if (index == 0) { _desc_str[1] = 0x0409; n = 1; }
    else {
        if (index >= sizeof(strings) / sizeof(strings[0])) return NULL;
        const char *s = strings[index];
        n = strlen(s);
        if (n > 39) n = 39;
        for (size_t i = 0; i < n; i++) _desc_str[1 + i] = s[i];
    }
    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return _desc_str;
}

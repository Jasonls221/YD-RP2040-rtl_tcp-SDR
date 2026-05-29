/**
 * usb_descriptors.c – USB descriptor tables for the YD-RP2040 SDR stream device.
 *
 * Device class : Vendor Specific (0xFF)
 * Endpoints    : Bulk IN  0x81  (device → host, sample stream)
 *                Bulk OUT 0x02  (host → device, declared but unused)
 *
 * VID/PID:
 *   0x1209 is the pid.codes community open-source VID – safe for personal /
 *   open-source use.  0xB016 is self-assigned for this firmware.  If you
 *   intend to distribute the hardware, register a PID at https://pid.codes/.
 */

#include <string.h>
#include "tusb.h"
#include "pico/unique_id.h"

// ── Identifiers ─────────────────────────────────────────────────────────────
#define USB_VID  0x1209u
#define USB_PID  0xB016u

// Endpoint numbers
#define EPNUM_BULK_IN   0x81u   // IN  EP 1 (device → host)
#define EPNUM_BULK_OUT  0x02u   // OUT EP 2 (host → device, unused)

// String descriptor indices
enum { STRID_LANGID = 0, STRID_MFR, STRID_PRODUCT, STRID_SERIAL };

// ── Device descriptor ────────────────────────────────────────────────────────
static tusb_desc_device_t const desc_device = {
    .bLength            = sizeof(tusb_desc_device_t),
    .bDescriptorType    = TUSB_DESC_DEVICE,
    .bcdUSB             = 0x0200,          // USB 2.0
    .bDeviceClass       = 0x00,            // class defined at interface level
    .bDeviceSubClass    = 0x00,
    .bDeviceProtocol    = 0x00,
    .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor           = USB_VID,
    .idProduct          = USB_PID,
    .bcdDevice          = 0x0100,          // firmware revision 1.0
    .iManufacturer      = STRID_MFR,
    .iProduct           = STRID_PRODUCT,
    .iSerialNumber      = STRID_SERIAL,
    .bNumConfigurations = 1,
};

uint8_t const *tud_descriptor_device_cb(void) {
    return (uint8_t const *)&desc_device;
}

// ── Configuration descriptor ─────────────────────────────────────────────────
// Layout: [Config header 9B] [Interface 9B] [EP Bulk IN 7B] [EP Bulk OUT 7B]
// TUD_VENDOR_DESC_LEN = 9 + 7 + 7 = 23
#define CFG_TOTAL_LEN   (TUD_CONFIG_DESC_LEN + TUD_VENDOR_DESC_LEN)

static uint8_t const desc_fs_configuration[] = {
    // Configuration descriptor
    TUD_CONFIG_DESCRIPTOR(
        1,              // bConfigurationValue
        1,              // bNumInterfaces
        0,              // iConfiguration (no string)
        CFG_TOTAL_LEN,
        0x80,           // bmAttributes: bus-powered, no remote wakeup
        250             // bMaxPower: 500 mA (RP2040 can draw up to 500 mA from USB)
    ),

    // Vendor interface + both bulk endpoints (TinyUSB vendor class expects both)
    // TUD_VENDOR_DESCRIPTOR(itfnum, stridx, ep_out, ep_in, ep_size)
    TUD_VENDOR_DESCRIPTOR(0, 0, EPNUM_BULK_OUT, EPNUM_BULK_IN, 64),
};

uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return desc_fs_configuration;
}

// ── String descriptors ───────────────────────────────────────────────────────
static uint16_t _desc_str[32];

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    (void)langid;

    uint8_t chr_count;

    if (index == STRID_LANGID) {
        // Language ID: English (US)
        _desc_str[1] = 0x0409;
        chr_count    = 1;
    } else {
        const char *str;

        // Serial number is generated once from the RP2040's unique flash ID.
        static char serial_buf[17] = {0};

        switch (index) {
            case STRID_MFR:
                str = "VCC-GND.com";
                break;
            case STRID_PRODUCT:
                str = "YD-RP2040 SDR Stream";
                break;
            case STRID_SERIAL:
                if (serial_buf[0] == '\0') {
                    // Build a 16-char hex string from the 8-byte flash UID.
                    pico_unique_board_id_t uid;
                    pico_get_unique_board_id(&uid);
                    static const char hex[] = "0123456789ABCDEF";
                    for (int i = 0; i < 8; i++) {
                        serial_buf[i * 2]     = hex[uid.id[i] >> 4];
                        serial_buf[i * 2 + 1] = hex[uid.id[i] & 0x0F];
                    }
                    serial_buf[16] = '\0';
                }
                str = serial_buf;
                break;
            default:
                return NULL;
        }

        chr_count = (uint8_t)strlen(str);
        if (chr_count > 31) chr_count = 31;

        // Convert ASCII → UTF-16LE (code points 0x00-0x7F are identical)
        for (uint8_t i = 0; i < chr_count; i++) {
            _desc_str[1 + i] = (uint8_t)str[i];
        }
    }

    // Header: [bLength | bDescriptorType]
    _desc_str[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
    return _desc_str;
}

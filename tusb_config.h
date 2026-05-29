#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

// ── Controller ──────────────────────────────────────────────────────────────
#define CFG_TUSB_MCU            OPT_MCU_RP2040
#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUSB_OS             OPT_OS_NONE
#define CFG_TUSB_DEBUG          0

// ── Endpoint 0 ──────────────────────────────────────────────────────────────
#define CFG_TUD_ENDPOINT0_SIZE  64

// ── Class instances ─────────────────────────────────────────────────────────
#define CFG_TUD_CDC             0
#define CFG_TUD_MSC             0
#define CFG_TUD_HID             0
#define CFG_TUD_MIDI            0
#define CFG_TUD_AUDIO           0
#define CFG_TUD_VIDEO           0
#define CFG_TUD_DFU_RUNTIME     0
#define CFG_TUD_DFU             0
#define CFG_TUD_ECM_RNDIS       0
#define CFG_TUD_NCM             0
#define CFG_TUD_VENDOR          1   // One vendor-class interface (bulk streaming)

// ── Vendor class FIFO sizes ─────────────────────────────────────────────────
// TX must hold at least one full DMA buffer (SAMPLE_BUFFER_SIZE = 2048 B)
// so tud_vendor_write() never stalls waiting for a partial drain.
#define CFG_TUD_VENDOR_TX_BUFSIZE   (4 * 1024)
// RX is unused (host → device); keep at the minimum.
#define CFG_TUD_VENDOR_RX_BUFSIZE   64

#endif  // _TUSB_CONFIG_H_

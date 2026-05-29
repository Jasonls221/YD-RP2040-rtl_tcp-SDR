#!/usr/bin/env python3
"""
sdr_host.py – rtl_tcp-compatible server for the YD-RP2040 SDR firmware.

This script makes the YD-RP2040 appear as a standard RTL-SDR dongle to any
SDR application that supports the rtl_tcp protocol.  No application-side
configuration is required beyond pointing it at 127.0.0.1:1234.

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  Compatible applications
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  GQRX         Device string: rtl_tcp=127.0.0.1:1234
  SDR++        Source: RTL-TCP → host 127.0.0.1 port 1234
  SDRangel     Tools → Preferences → Devices → Add RTL-TCP source
  CubicSDR     Add device → RTL-TCP → 127.0.0.1:1234
  SDR#         Source: RTL-SDR (TCP) → localhost:1234
  GNU Radio    gr-osmosdr source: rtl_tcp=127.0.0.1:1234

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  Wire format (matches RTL-SDR / rtl_tcp exactly)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  • 12-byte dongle header sent once on connect
  • Infinite stream of interleaved uint8 I/Q pairs
  • 128 = 0 V (DC centre), 0 = −full-scale, 255 = +full-scale
  • The RP2040 ADC with byte_shift=true produces exactly this mapping when
    the input is biased to VREF/2 (1.65 V) as required for an AC-coupled
    RF input.
  • Commands from the client (5 bytes each) are parsed and logged.
    Hardware-applicable ones (e.g. sample-rate changes) are forwarded to
    the device when possible; tuning commands are acknowledged gracefully
    (the RP2040 has no RF tuner, so centre frequency is virtual).

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  Quick start (Arch Linux)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  1. Install dependencies:
         sudo pacman -S python-pyusb libusb

  2. Install the udev rule (one-time):
         sudo tee /etc/udev/rules.d/99-yd-rp2040-sdr.rules <<'EOF'
         SUBSYSTEM=="usb", ATTR{idVendor}=="1209", ATTR{idProduct}=="b016", \\
             MODE="0664", GROUP="plugdev"
         EOF
         sudo udevadm control --reload-rules && sudo udevadm trigger
         sudo usermod -aG plugdev $USER
         # Log out and back in.

  3. Flash the firmware, plug in the YD-RP2040, then:
         python sdr_host.py

  4. Open GQRX / SDR++ / etc. and set the device to rtl_tcp=127.0.0.1:1234
"""

import argparse
import select
import signal
import socket
import struct
import sys
import threading
import time

try:
    import usb.core
    import usb.util
except ImportError:
    sys.exit(
        "pyusb not found.\n"
        "Install with:  sudo pacman -S python-pyusb\n"
        "           or: pip install pyusb"
    )

# ── USB device identity ──────────────────────────────────────────────────────
USB_VID = 0x1209
USB_PID = 0xB016

# ── rtl_tcp protocol constants ───────────────────────────────────────────────
#
# Dongle header (12 bytes, sent once on TCP connect):
#   magic[4]         = b'RTL0'
#   tuner_type       = uint32 big-endian  (5 = R820T, most widely supported)
#   tuner_gain_count = uint32 big-endian  (number of discrete gain steps)
#
# The R820T (type 5) is recognised by every rtl_tcp-compatible application.
# We expose 29 gain steps matching the real R820T table so GUIs render the
# gain slider correctly.
#
DONGLE_MAGIC        = b'RTL0'
TUNER_TYPE_R820T    = 5
R820T_GAIN_COUNT    = 29          # real R820T has 29 discrete gain values

# All valid gain steps in tenths of dB (mirrors actual R820T table).
# Stored here so we can validate/clamp gain commands from the client.
R820T_GAINS = [
     0,  9, 14, 27, 37, 77, 87, 125, 144, 157,
    166, 197, 207, 229, 254, 280, 297, 328, 338, 364,
    372, 386, 402, 421, 434, 439, 445, 480, 496,
]

# 5-byte command structure: [cmd: uint8][param: uint32 big-endian]
CMD_SET_FREQUENCY     = 0x01   # param: Hz (uint32)
CMD_SET_SAMPLE_RATE   = 0x02   # param: sps (uint32)
CMD_SET_GAIN_MODE     = 0x03   # param: 0=auto, 1=manual
CMD_SET_TUNER_GAIN    = 0x04   # param: gain in 10ths of dB
CMD_SET_FREQ_CORR     = 0x05   # param: PPM correction (int32, signed)
CMD_SET_IF_STAGE_GAIN = 0x06   # param: stage<<16 | gain
CMD_SET_TEST_MODE     = 0x07   # param: 0=off, 1=on
CMD_SET_AGC_MODE      = 0x08   # param: 0=off, 1=on
CMD_SET_DIRECT_SAMP   = 0x09   # param: 0=off, 1=I-ADC, 2=Q-ADC
CMD_SET_OFFSET_TUNING = 0x0a   # param: 0=off, 1=on
CMD_SET_RTL_XTAL      = 0x0b   # param: crystal freq Hz
CMD_SET_TUNER_XTAL    = 0x0c   # param: crystal freq Hz
CMD_SET_GAIN_BY_IDX   = 0x0d   # param: index into gain table
CMD_SET_BIAS_TEE      = 0x0e   # param: 0=off, 1=on

CMD_NAMES = {
    CMD_SET_FREQUENCY:     "set_frequency",
    CMD_SET_SAMPLE_RATE:   "set_sample_rate",
    CMD_SET_GAIN_MODE:     "set_gain_mode",
    CMD_SET_TUNER_GAIN:    "set_tuner_gain",
    CMD_SET_FREQ_CORR:     "set_freq_correction",
    CMD_SET_IF_STAGE_GAIN: "set_if_stage_gain",
    CMD_SET_TEST_MODE:     "set_test_mode",
    CMD_SET_AGC_MODE:      "set_agc_mode",
    CMD_SET_DIRECT_SAMP:   "set_direct_sampling",
    CMD_SET_OFFSET_TUNING: "set_offset_tuning",
    CMD_SET_RTL_XTAL:      "set_rtl_xtal",
    CMD_SET_TUNER_XTAL:    "set_tuner_xtal",
    CMD_SET_GAIN_BY_IDX:   "set_gain_by_index",
    CMD_SET_BIAS_TEE:      "set_bias_tee",
}

# Hardware sample rate (fixed by RP2040 ADC clock ÷ 2 channels)
HW_SAMPLE_RATE = 250_000   # I/Q pairs per second

# USB tuning ──────────────────────────────────────────────────────────────────
READ_SIZE   = 32 * 1024   # bytes per USB bulk read
USB_TIMEOUT = 2_000       # ms


# ── Device state (virtual – updated by commands from the client) ─────────────

class DeviceState:
    def __init__(self):
        self.lock         = threading.Lock()
        self.center_freq  = 100_000_000   # Hz – default 100 MHz
        self.sample_rate  = HW_SAMPLE_RATE
        self.gain_mode    = 0             # 0=auto, 1=manual
        self.tuner_gain   = 0             # tenths of dB
        self.agc_mode     = 0
        self.freq_corr    = 0             # PPM
        self.direct_samp  = 0

    def apply_command(self, cmd: int, param: int) -> str:
        """Update virtual state from an rtl_tcp command. Returns a log string."""
        name = CMD_NAMES.get(cmd, f"unknown_0x{cmd:02x}")

        with self.lock:
            if cmd == CMD_SET_FREQUENCY:
                self.center_freq = param
                return f"{name}: {param / 1e6:.6f} MHz"

            elif cmd == CMD_SET_SAMPLE_RATE:
                # The RP2040 ADC rate is fixed at 250 ksps I/Q.
                # Log the requested rate; clients will receive HW_SAMPLE_RATE.
                return (
                    f"{name}: requested {param} sps "
                    f"(hardware fixed at {HW_SAMPLE_RATE} sps)"
                )

            elif cmd == CMD_SET_GAIN_MODE:
                self.gain_mode = param
                return f"{name}: {'manual' if param else 'auto'}"

            elif cmd == CMD_SET_TUNER_GAIN:
                self.tuner_gain = param
                return f"{name}: {param / 10:.1f} dB"

            elif cmd == CMD_SET_AGC_MODE:
                self.agc_mode = param
                return f"{name}: {'on' if param else 'off'}"

            elif cmd == CMD_SET_FREQ_CORR:
                # param is big-endian uint32 but represents a signed value
                signed = struct.unpack('>i', struct.pack('>I', param))[0]
                self.freq_corr = signed
                return f"{name}: {signed} PPM"

            elif cmd == CMD_SET_GAIN_BY_IDX:
                idx = param % len(R820T_GAINS)
                self.tuner_gain = R820T_GAINS[idx]
                return f"{name}: index {param} → {self.tuner_gain / 10:.1f} dB"

            elif cmd == CMD_SET_DIRECT_SAMP:
                self.direct_samp = param
                modes = {0: "off", 1: "I-ADC", 2: "Q-ADC"}
                return f"{name}: {modes.get(param, str(param))}"

            elif cmd == CMD_SET_BIAS_TEE:
                return f"{name}: {'on' if param else 'off'} (no-op – no bias-T)"

            else:
                return f"{name}: param=0x{param:08x} (acknowledged, no-op)"


# ── USB helpers ──────────────────────────────────────────────────────────────

def find_device() -> "usb.core.Device":
    dev = usb.core.find(idVendor=USB_VID, idProduct=USB_PID)
    if dev is None:
        sys.exit(
            f"\nDevice {USB_VID:04x}:{USB_PID:04x} not found.\n"
            "  • Is the YD-RP2040 plugged in?\n"
            "  • Is the SDR firmware running (green LED on after USB enumeration)?\n"
            "  • Is the udev rule installed?  (see script header)\n"
        )
    return dev


def claim_device(dev: "usb.core.Device") -> None:
    for iface_num in range(1):
        try:
            if dev.is_kernel_driver_active(iface_num):
                dev.detach_kernel_driver(iface_num)
        except usb.core.USBError:
            pass
    try:
        dev.set_configuration()
    except usb.core.USBError as exc:
        sys.exit(f"Could not set USB configuration: {exc}")


def find_bulk_in_ep(dev: "usb.core.Device") -> "usb.core.Endpoint":
    cfg  = dev.get_active_configuration()
    intf = cfg[(0, 0)]
    ep   = usb.util.find_descriptor(
        intf,
        custom_match=lambda e: (
            usb.util.endpoint_direction(e.bEndpointAddress) == usb.util.ENDPOINT_IN
            and usb.util.endpoint_type(e.bmAttributes)       == usb.util.ENDPOINT_TYPE_BULK
        ),
    )
    if ep is None:
        sys.exit("No Bulk IN endpoint found – wrong firmware?")
    return ep


# ── rtl_tcp server ───────────────────────────────────────────────────────────

def build_dongle_header() -> bytes:
    """
    12-byte rtl_tcp dongle header.

    struct dongle_info {
        char     magic[4];         // 'R','T','L','0'
        uint32_t tuner_type;       // big-endian
        uint32_t tuner_gain_count; // big-endian
    };
    """
    return (
        DONGLE_MAGIC
        + struct.pack('>I', TUNER_TYPE_R820T)
        + struct.pack('>I', R820T_GAIN_COUNT)
    )


def command_reader(conn: socket.socket, state: DeviceState,
                   stop_event: threading.Event) -> None:
    """
    Thread: reads 5-byte rtl_tcp commands from the TCP client and
    applies them to the virtual device state.
    """
    conn.settimeout(0.5)
    buf = b''
    while not stop_event.is_set():
        try:
            chunk = conn.recv(64)
        except socket.timeout:
            continue
        except (ConnectionResetError, OSError):
            break

        if not chunk:
            break

        buf += chunk
        while len(buf) >= 5:
            cmd_byte = buf[0]
            param    = struct.unpack('>I', buf[1:5])[0]
            buf      = buf[5:]
            log_msg  = state.apply_command(cmd_byte, param)
            print(f"  [CMD] {log_msg}")


def run_server(ep: "usb.core.Endpoint",
               host: str, port: int,
               state: DeviceState) -> None:
    """
    Accept TCP clients in a loop.  For each client:
      1. Send the 12-byte rtl_tcp dongle header.
      2. Spawn a thread to read incoming commands.
      3. Stream USB bulk data to the TCP socket.
    """
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(1)
    server.settimeout(1.0)

    print(f"\nrtl_tcp server listening on {host}:{port}")
    print(f"  Hardware: YD-RP2040  ({USB_VID:04x}:{USB_PID:04x})")
    print(f"  Tuner:    R820T (emulated)")
    print(f"  Rate:     {HW_SAMPLE_RATE:,} I/Q sps  ({HW_SAMPLE_RATE / 1e3:.0f} ksps)")
    print(f"  Format:   uint8 interleaved I/Q  (128=zero)")
    print()
    print("  SDR app device strings:")
    print(f"    GQRX / GNU Radio: rtl_tcp={host}:{port}")
    print(f"    SDR++:            RTL-TCP source → {host}:{port}")
    print(f"    SDRangel:         RTL-TCP → {host}:{port}")
    print(f"    CubicSDR:         RTL-TCP → {host}:{port}")
    print(f"    SDR#:             RTL-SDR (TCP) → {host}:{port}")
    print()
    print("  Press Ctrl-C to stop.\n")

    try:
        while True:
            # Wait for a client, checking for Ctrl-C every second.
            try:
                conn, addr = server.accept()
            except socket.timeout:
                continue

            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            # Increase TCP send buffer to smooth USB bursts.
            conn.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 * 1024)

            print(f"Client connected: {addr[0]}:{addr[1]}")

            stop_event = threading.Event()

            try:
                # ── Step 1: Send dongle header ────────────────────────────
                conn.sendall(build_dongle_header())

                # ── Step 2: Spawn command reader thread ───────────────────
                cmd_thread = threading.Thread(
                    target=command_reader,
                    args=(conn, state, stop_event),
                    daemon=True,
                    name="cmd-reader",
                )
                cmd_thread.start()

                # ── Step 3: Stream samples ────────────────────────────────
                total_bytes = 0
                t0 = time.monotonic()

                while True:
                    # Read from USB device.
                    try:
                        raw = ep.read(READ_SIZE, timeout=USB_TIMEOUT)
                    except usb.core.USBTimeoutError:
                        print("[!] USB timeout – device disconnected?",
                              file=sys.stderr)
                        break
                    except usb.core.USBError as exc:
                        print(f"[!] USB error: {exc}", file=sys.stderr)
                        break

                    # Forward to TCP client.
                    # The buffer from the firmware is already interleaved I/Q
                    # (ADC round-robin mode alternates ch0→ch1→ch0→…), so
                    # bytes are [I0, Q0, I1, Q1, …] exactly as rtl_tcp requires.
                    try:
                        conn.sendall(bytes(raw))
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        print("Client disconnected.")
                        break

                    # Progress display.
                    total_bytes += len(raw)
                    elapsed = time.monotonic() - t0
                    if elapsed > 0:
                        rate_kbs = total_bytes / elapsed / 1024
                        iq_sps   = total_bytes / elapsed / 2  # 2 bytes per IQ pair
                        print(
                            f"\r  {total_bytes / 1e6:8.2f} MB | "
                            f"{rate_kbs:6.1f} KB/s | "
                            f"{iq_sps / 1e3:6.1f} k IQ/s | "
                            f"fc={state.center_freq / 1e6:.3f} MHz | "
                            f"{elapsed:6.0f}s",
                            end="", flush=True,
                        )

            except KeyboardInterrupt:
                raise
            finally:
                stop_event.set()
                conn.close()
                elapsed = time.monotonic() - t0
                print(
                    f"\nSession ended: {total_bytes / 1e6:.2f} MB "
                    f"in {elapsed:.1f} s "
                    f"({total_bytes / max(elapsed,0.001) / 1024:.1f} KB/s avg)"
                )

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        server.close()


# ── Entry point ──────────────────────────────────────────────────────────────

def main() -> None:
    parser = argparse.ArgumentParser(
        description="rtl_tcp-compatible server for the YD-RP2040 SDR firmware.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--host", default="127.0.0.1",
                        help="TCP bind address (use 0.0.0.0 for LAN access)")
    parser.add_argument("--port", type=int, default=1234,
                        help="TCP bind port")
    args = parser.parse_args()

    print(f"Searching for YD-RP2040 SDR ({USB_VID:04x}:{USB_PID:04x}) …")
    dev = find_device()
    claim_device(dev)
    ep  = find_bulk_in_ep(dev)
    print(
        f"Found: EP 0x{ep.bEndpointAddress:02x}  "
        f"max_packet={ep.wMaxPacketSize} B  "
        f"(USB Full Speed)"
    )

    state = DeviceState()

    try:
        run_server(ep, args.host, args.port, state)
    finally:
        usb.util.dispose_resources(dev)


if __name__ == "__main__":
    main()

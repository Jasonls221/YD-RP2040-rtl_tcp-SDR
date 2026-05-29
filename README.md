# YD-RP2040 rtl_tcp SDR

Direct-sampling SDR firmware for the YD-RP2040. Wire an antenna to GPIO 26,
run `sdr_host.py`, point any rtl_tcp-compatible app at `127.0.0.1:1234`.

```
Antenna → GPIO 26 ──┐
                     ├── ADC round-robin 500 ksps ── DMA ── USB ── sdr_host.py ── TCP 1234
          GPIO 27 ──┘  (Q, bias to 1.65 V)
```

No external hardware beyond a few resistors and a cap.

---

## Supported apps

| App | Device string |
|-----|--------------|
| SDR++ | Source → RTL-TCP → `127.0.0.1:1234` |
| GQRX | `rtl_tcp=127.0.0.1:1234` |
| SDRangel | Add RTL-TCP source → `127.0.0.1:1234` |
| CubicSDR | Add Device → RTL-TCP → `127.0.0.1:1234` |
| SDR# | Source → RTL-SDR (TCP) → `localhost:1234` |
| GNU Radio | gr-osmosdr: `rtl_tcp=127.0.0.1:1234` |
| OpenWebRX | rtl_tcp connector |

The host script identifies as an R820T (tuner type 5) with 29 gain steps,
which is what most apps expect from an RTL-SDR. Tuning commands are accepted
and tracked in software; there's no RF front-end so centre frequency is always
effectively 0 Hz.

---

## Antenna

### YD-RP2040: bridge the VREF pads first

The side headers don't expose VREF. If it's left open the ADC outputs a flat
line of 255s and nothing else works. bridge the two `VREF` SMD pads near the 
RUN/26 pins with a blob of solder before doing anything else.

### Bias circuit

Both ADC inputs need to sit at 1.65 V (VREF/2) at rest so the signal swings
symmetrically around byte value 128, which is the zero point in the rtl_tcp
stream. Use **10 kΩ** for the divider resistors — this is important.

The RP2040 ADC has a ~1 pF sampling capacitor that has to charge and discharge
on every conversion. With 1 MΩ source impedance the RC settling time is ~1 µs,
which is the same order as the conversion window at 500 ksps. In round-robin
mode that means charge from the previous channel bleeds into the next one.
10 kΩ drops the time constant to ~10 ns. Anything lower than ~1 kΩ loads a
passive wire antenna too hard and kills sensitivity.

```
                    100 nF
Antenna ────────────┤├──────┬──── GPIO 26 (I)
                            │
                           10 kΩ
                            │
3.3V ──── 10 kΩ ───────────┤
                            │
                           GND


                           ┬──── GPIO 27 (Q)
                           │
                          10 kΩ
                           │
3.3V ──── 10 kΩ ───────────┤
                           │
                          GND
```

Don't leave GPIO 27 floating. The ADC switches its sampling cap between both
channels on every cycle, so a floating Q pin acts as a stray antenna and
injects noise into the I channel. The bias-only network above (no antenna on
Q) is all you need if you're doing single-ended receive.

The 100 nF series cap on the antenna side is just a DC block — any ceramic
cap in that ballpark will do.

### What to receive

No RF tuner means the centre is always 0 Hz. The usable window is 0–125 kHz
directly, but signals above that alias into the baseband, so you get more
than you'd expect:

| Band | Notes |
|------|-------|
| VLF time signals (DCF77 77.5 kHz, WWVB/MSF 60 kHz) | Strong, easy to find |
| LW broadcast (148–283 kHz) | Good in Europe |
| NDB beacons (200–415 kHz) | CW idents, lots of them |
| AM broadcast (530 kHz–1.7 MHz) | Aliases in, sounds fine, good first test |
| 160 m amateur (1.8–2.0 MHz) | Aliases in, active evenings |

In SDR++: centre frequency = 0, bandwidth = 250 kHz. AM stations are bright
vertical lines in the waterfall and easy to tune by clicking.

A 1–2 m wire indoors is usually enough to see local AM stations. 5–10 m
strung outside gets you LW and most of the alias bands comfortably.

---

## Build

```bash
sudo pacman -S cmake arm-none-eabi-gcc arm-none-eabi-newlib git

git clone --recurse-submodules https://github.com/raspberrypi/pico-sdk.git ~/pico-sdk
export PICO_SDK_PATH=~/pico-sdk

cp vcc_gnd_yd_rp2040.h $PICO_SDK_PATH/src/boards/include/boards/

mkdir build && cd build
cmake -DPICO_BOARD=vcc_gnd_yd_rp2040 ..
make -j$(nproc)
```

Flash: hold BOOTSEL, plug USB, release, then `cp sdr_stream.uf2 /run/media/$USER/RPI-RP2/`.

The green LED (GPIO 25) comes on once the host enumerates the USB device.

---

## Run

```bash
sudo pacman -S python-pyusb libusb

# udev rule so you don't need root (one-time)
sudo tee /etc/udev/rules.d/99-yd-rp2040-sdr.rules <<'RULE'
SUBSYSTEM=="usb", ATTR{idVendor}=="1209", ATTR{idProduct}=="b016", \
    MODE="0664", GROUP="plugdev"
RULE
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG plugdev $USER
# log out and back in

python host/sdr_host.py
# or for LAN access: python host/sdr_host.py --host 0.0.0.0
```

---

## How it works

The ADC runs in round-robin mode across GPIO 26 and GPIO 27 at 500 ksps
total (250k samples per channel). DMA writes the interleaved output directly
into a 4-slot ring buffer; the main loop drains completed slots over USB as
fast as the host can accept them. The result on the wire is already
`[I, Q, I, Q, ...]` uint8 pairs with 128 as zero — exactly what rtl_tcp
clients expect, no post-processing.

48 MHz ADC clock / 96 cycles per conversion = 500k total conversions/s → 250k
I/Q pairs/s → ~500 KB/s on USB. USB full-speed bulk can do ~1.2 MB/s so
there's plenty of headroom.

GPIO 23 (the WS2812 data line) is driven LOW before anything else starts up.
Left floating it can couple HF edges through the board's supply rail into the
ADC.

---

## Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| Flat 255s, no signal at all | VREF pads not bridged | Solder the VREF pads |
| Device not found by script | udev rule missing | Check plugdev membership, replug |
| LED never comes on | Firmware not running | Reflash; check `dmesg \| tail` |
| All 128s, no noise | GPIO 26 floating | Add bias network |
| Heavy noise / ghosting | GPIO 27 floating | Add second bias network on Q |
| Crosstalk between I and Q | Bias resistors too high | Use 10 kΩ, not 330 kΩ or 1 MΩ |
| GUI won't connect | Wrong device string | See table at top |
| Overruns in terminal | Host too slow | Close other USB-heavy apps |

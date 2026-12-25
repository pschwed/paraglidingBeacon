# Development notes

Technical documentation for the Breezedude Beacon firmware. For installation and
day to day use see [README.md](README.md).

---

## Feature status

| | Status |
|---|---|
| FANET tracking (type 1 in the air, type 7 on the ground) | received by a ground station |
| FANET name (type 2) | implemented |
| FLARM legacy V6 and V7 | frame format accepted by a ground station; transmit times measured against UTC on a T1000-E, inside the slot; reception by a receiver that hops not yet confirmed |
| ADS-L (ED 2022/024/R) | golden vector and the spec's worked examples verified on host; transmit times measured, inside the slots; not yet confirmed by a receiver |
| ADS-L on the O-band low data rate channel (LDR) | packet and checksum verified on host against the spec's routine; the radio accepts the settings and transmits; **not yet received by anything** |
| Four GNSS fixes a second (ADS-L position age) | runs on a T1000-E. In one of eight starts the receiver stayed at one a second; since then every setting waits for the receiver's answer |
| Transmit timing | measured on a T1000-E against NTP-corrected time, see [Where the second starts](#where-the-second-starts) |
| Receive path | implemented, FLARM and ADS-L together or FANET, off by default. Receiving the two together measured on a T1000-E, also outdoors over 650 m, not on an X1 |
| NMEA over Bluetooth, configuration page | in use with a Chromium browser on Windows |
| Build for SoftDevice S140 7.3.0, the one the device is delivered with | runs on hardware, installed with `firmware-full.uf2`; a factory-fresh device with `firmware.uf2` alone not yet tried |
| Listen before talk, airtime account | host tested; runs on a T1000-E, where listening takes 10 ms a frame; the threshold is unchecked |
| Current while switched off | reasoned from the circuit, not measured |
| MeshTracker X1 (LR2021, barometer) | runs on a device here: FANET, FLARM and ADS-L decoded by a ground station, FANET and FLARM received from a T1000-E, NMEA and barometer over Bluetooth. Not flown yet |
| Pulse per second on the X1 | on P0.04, confirmed on a device; sets the second (`pps` 2) |
| Board detection | confirmed by both radio replies |
| Blue LED, vibration, charger lines on the X1 | on a device; the vibration was felt, the charging state `1` not yet seen |
| Vario: fusion and baro-only filter | ported from UltraBeep with its host tests; flown there, not here |
| Vario tones on the buzzer | **not yet heard on a device**; the pitches are a first guess for this piezo |
| `$LK8EX1` to XCTrack | format as UltraBeep sends it; needs the X1 |
| `$PCPROBE` attitude | experimental, needs the IMU of a later X1; how XCTrack uses it is unknown |
| LSM6DSO, BMM350 drivers | written to the data sheets, no board to run them on yet |

The FLARM check was made on the frame format alone. The frames have not changed
since, but they are now sent in their time slots. That they leave the device
inside those slots is measured; reception by a station that hops with them is
still to be confirmed. Until it is, treat FLARM and ADS-L as experimental.

All protocols share the single transceiver, so the modem is
switched between LoRa and 2-FSK several times a second. The same constraint
applies to reception: FLARM and ADS-L can be listened for together, FANET
only by itself, and
listening keeps the receiver powered continuously, so it is off unless asked
for. FLARM alternates between V6 and V7 by default; either format can be
selected exclusively. FLARM and ADS-L are transmitted in their time slots, see
[Timing and channels](#timing-and-channels).

---

## Building

[PlatformIO](https://platformio.org/) fetches the toolchain, the Adafruit nRF52
core and the libraries on the first run.

```bash
pio run -e t1000e          # firmware, also produces the two .uf2 files
pio test -e native         # host tests, needs a C++17 compiler on the host
```

The results are in `.pio/build/t1000e/`: `firmware.uf2`, the application alone,
and `firmware-full.uf2`, the application together with the SoftDevice it runs
on, see [Bootloader and SoftDevice](#bootloader-and-softdevice). Install either as
described in the [README](README.md#installing-the-firmware): put the device
into its bootloader and copy the file onto the drive that appears.

Target: nRF52840 with SoftDevice S140 7.3.0, application start `0x27000`, UF2
family `0xADA52840`. The build uses C++17.

While developing, a device that runs this firmware takes a new build over its
USB cable, without the button:

```bash
pio run -e t1000e -t upload --upload-port COM15
pio run -e t1000e-bench -t upload --upload-port COM15    # with the test keys
```

The port is opened at 1200 baud, which sends the device into its bootloader,
and the application is written from there. The settings survive. See
[Diagnostic output](#diagnostic-output) for what the same port says afterwards.

For a release, raise `FW_VERSION` in `src/config.h`, commit, and push an
annotated tag `V<version>` whose message is the release note:

```bash
git tag -a V0.5.2 -F notes.md
git push github V0.5.2
```

GitHub then runs the host tests, builds `t1000e` and publishes the release
with both `.uf2` files (`.github/workflows/release.yml`). Nothing is published
if the tag and `FW_VERSION` differ, a test fails or the build does. The configuration page is published separately, see
[Configuration page](#configuration-page).

### Project layout

```
src/
  proto/            frame encoders, standard library only
    bits.h          bit packing, CRC, Manchester, endian-safe word access
    xxtea.h         XXTEA block cipher
    report.h        decoded reports, shared by all three protocols
    fanet.*         FANET tracking, ground tracking, name and weather frames
    flarm.*         FLARM legacy V6 and V7 frames
    fsk_sync.*      the sync word FLARM and ADS-L are received with, telling them apart
    ads_l.*         ADS-L (ED 2022/024/R) frames
    nmea.*          $PFLAU, $PFLAA and the weather sentence
  board.*           which board this is, its pins, external flash size
  board_ids.cpp     radio and flash replies decoded, host tested
  radio_chip.*      LR1110 and LR2021 behind one interface
  radio.*           modem switching, transmission, reception
  slot_clock.*      UTC second estimate and transmit slot timing
  identity.h        which addresses the device may be given
  airtime.*         time on air, the airtime account, the pause per frequency
  gnss_filter.*     plausibility check and smoothing of the own position
  flight_state.*    walking or flying
  rx_cache.*        stations heard in the last few minutes
  battery.*         state of charge from the cell voltage
  main.cpp          scheduling, LED and buzzer, power management, auto-off
  config.*          configuration, JSON, persistence
  ble_link.*        BLE services, configuration protocol, who may configure
  byte_ring.h       queue behind the BLE link
  sha256.*          SHA-256 and HMAC for the client key check
  accel.*           QMA6100P, motion detection (T1000-E)
  i2c_bus.*         register access on the sensor bus
  baro_spa06.*      SPA06-003 barometer (X1)
  imu_lsm6dso.*     LSM6DSO accelerometer and gyroscope (later X1)
  mag_bmm350.*      BMM350 magnetometer (later X1), through lib/bmm350
  sensor_math.*     barometer calibration, pressure altitude, heading
  vario_fusion.*    climb and attitude from the sensors, from UltraBeep (MPL-2.0)
  vario_tones.*     climb rate to tone, from UltraBeep (MPL-2.0)
  vario_sensors.*   finds the sensors, runs the fusion, falls back
  vario_sound.*     plays the tones without holding up the loop
  buzzer.*          PWM tone and blocking beeps
  proto/sensor_nmea.*  $LK8EX1 and $PCPROBE
lib/bmm350/         Bosch BMM350 SensorAPI (BSD-3-Clause)
boards/t1000e.json  board definition: SoftDevice version, linker script, variant
linker/             memory layout under SoftDevice 7.3.0
variants/T1000-E/   board variant with an identity pin map
test/               host tests, one directory per module above
tools/index.html    Web Bluetooth configuration interface
uf2_postbuild.py    produces the .uf2 files after each build
licenses/           licence of the SoftDevice that firmware-full.uf2 contains
```

The encoders under `src/proto/` depend only on the standard library. They take a
position and return the bytes that go on the air, and know nothing about any
radio, which keeps the wire formats testable without hardware. The same holds
for the position filter, the flight state, the slot timing, the battery curve,
the station cache, the byte queue and the hash: whatever can be decided without
the board is kept free of it and has a test directory of its own.

Those tests cover the properties that are easy to get wrong and impossible to
observe from the transmitting side: bit ordering, Manchester polarity, the
checksum seed and the field scaling. Expectations are taken from decoded
recordings of real traffic, so a regression in the frame layout fails on the host
rather than silently going out over the air.

Bit fields are assembled explicitly rather than through packed structs, so the
layout does not depend on how a particular compiler orders them, and 32 bit words
are loaded and stored byte by byte so the cipher stages are independent of host
endianness.

### The board variant is required

The Adafruit nRF52 core translates every Arduino pin number through
`g_ADigitalPinMap[]` and silently discards anything at or above `PINS_COUNT` in
`digitalWrite()` and `analogRead()`. With a stock variant the raw port numbers
used here land on the wrong pins or nowhere at all, with no diagnostic. The
variant in `variants/T1000-E/` uses an identity map, which makes the numbers
in `board.h` correct by construction. The variant serves both boards: the
map is the identity either way, and nothing else in it is board specific.

---

## Hardware

Pin assignments were established on the device and agree with the board
manufacturer's own firmware, which is the reference for how the board is meant
to be driven:
<https://github.com/Seeed-Studio/Seeed-Tracker-T1000-E-for-LoRaWAN-dev-board>.
No schematic is published. The Arduino pin number is `32 × port + bit`.

| Function | Port | Pin | Note |
|---|---|---|---|
| LR1110 NSS / SCK / MISO / MOSI | P0.12 / P0.11 / P1.08 / P1.09 | 12 / 11 / 40 / 41 | |
| LR1110 RESET / BUSY / IRQ | P1.10 / P0.07 / P1.01 | 42 / 7 / 33 | TCXO on DIO3, antenna switch on DIO5 to DIO8 |
| GNSS receive | P0.14 | 14 | 115200 baud |
| GNSS transmit | P0.13 | 13 | |
| GNSS EN / VRTC / RST / SINT / RINT | P1.11 / P0.08 / P1.15 / P1.12 / P0.15 | 43 / 8 / 47 / 44 / 15 | **RST stays low**; a high pulse on RINT leaves backup mode |
| GNSS RESETB | P1.14 | 46 | driven by the receiver |
| Button | P0.06 | 6 | **active high**, needs a pull-down |
| LED green / red | P0.24 / P0.03 | 24 / 3 | |
| Buzzer / buzzer enable | P0.25 / P1.05 | 25 / 37 | |
| I²C SDA / SCL | P0.26 / P0.27 | 26 / 27 | QMA6100P at `0x12` |
| Accelerometer supply | P1.07 | 39 | |
| Sensor supply | P1.06 | 38 | thermistor, light sensor and battery divider; on only while sampling |
| Battery ADC | P0.02 | 2 | 1:2 divider, fed from the sensor supply |
| Flash supply | P1.13 | 45 | QSPI flash, unused, held off |

Identified parts: LR1110 `HW 0x22, dev 0x01, fw 0x0307`, QMA6100P
`WHO_AM_I 0x90`. A further I²C device answers at `0x7E` and is not identified.

### Telling the boards apart

The MeshTracker X1 is the same nRF52840 with the same SoftDevice, the same
button, buzzer, battery divider and GNSS serial port, and the radio on the same
SPI pins. Most other lines differ, and some swap meaning: the T1000-E's GNSS
backup supply (P0.08) is the X1's GNSS reset, its GNSS reset lines (P1.15,
P1.14) are the X1's I²C bus, and its buzzer enable (P1.05) drives the X1's
haptic driver. Nothing may touch those pins before the board is known.

The radio answers first. `boardDetect()` pulses its reset, waits for BUSY and
sends GetVersion (`01 01`) on the shared SPI pins, before `boardInit()`
configures anything else. The LR1110 replies `stat 22 01 03 07` (hardware,
use case, firmware), the LR2021 `stat stat 01 18`: its status is two bytes
where the LR1110 has one. Anything that is not an LR2021 is taken for a
T1000-E, the board that existed first.

Up to 0.5.2 the LR2021's version was looked for behind one status byte, a byte
too early, so an X1 was taken for a T1000-E and run with its pins: the GNSS
held in reset, the sensor bus on the wrong lines, the driver for the wrong
radio. The first report from a real X1 was a device that did not start and
was reset by the watchdog once a minute. The framing is taken from RadioLib's
LR2021 driver; an X1 answers `07 21 01 18 00` (`radio reply` in the start-up
text on the USB port). The external flash is
asked for its JEDEC id in the same pass, which gives its size; the result is
in the serial log and in `hello`.

Sources for the X1: Seeed's block diagram on the product wiki and the board
definition in Meshtastic (`variants/nrf52840/seeed_mesh_tracker_X1`), which is
the only published pin list. Its pins as used here:

| Function | X1 | T1000-E, same pin |
|---|---|---|
| LR2021 | same SPI pins; IRQ on DIO8, no antenna switch, LDO, TCXO 1.6 V | |
| GNSS EN / RESET / VRTC | P1.11 / P0.08 / P1.13 | P1.11 is EN too; P0.08 is VRTC, P1.13 the flash supply |
| GNSS SINT / RINT / PPS | P0.30 / P0.29 / P0.04 | The sources disagree about P0.04: Seeed and SoftRF call it the pulse line, Meshtastic an ADC input. It is the pulse, seen on a device; read without a pull resistor, see [Where the second starts](#where-the-second-starts) |
| I²C SDA / SCL | P1.15 / P1.14 | GNSS RST / RESETB |
| Sensor supply | P1.07 | same |
| Haptic driver enable (DRV2605) | P1.05 | buzzer enable |
| LEDs red / green / blue | P0.03 / P0.24 / P0.28 | red and green the same; blue for Bluetooth |
| Charger CHG / DONE, open drain, low active | P1.03 / P1.04 | |
| USB present | P0.05 | |
| Flash supply | P0.15 | GNSS RINT |
| RTC supply | P0.09 | |
| SPA06-003 barometer | I²C `0x77` | |
| LSM6DSO, BMM350 (planned) | I²C `0x6A`, `0x14` | |
| External flash | GD25Q64, 8 MB | also 8 MB, read from the device |

The battery curve is the X1's own, for its higher-voltage cell. The RTC is
held off; the buzzer has no enable line on the X1.

What the X1 has beyond the T1000-E, and how it is used:

- **Blue LED:** while a client waits for the button it flickers along with
  the green and red; while one is connected it blinks once a second, half a
  second after the green, with green and red dark meanwhile.
- **DRV2605L vibration driver** (I²C `0x5A`, enable P1.05), run for an LRA
  with ROM library 6 as in Meshtastic. Off unless `haptic` is set: a buzz with
  the switch-on tones, a double click with the switch-off tones, a click for a
  press that was acted on. The effect plays by itself once started, so it
  runs alongside the tones. `caps` has `haptic` when the driver answers.
- **Charger lines:** `chgSt` in the status, so the page can tell charging from
  full.

The X1's buzzer hardly gets quieter with a smaller duty cycle; the pitch
shifts a little instead. The volume setting does next to nothing there.

### Traps worth knowing about

**`GNSS_RST` must be held low.** Driven high, the receiver sits in permanent
reset and emits nothing at all, regardless of baud rate or pin assignment.

**P1.06 is not a general 3.3 V rail.** It switches a small regulator for the
thermistor, the light sensor and the battery divider, and the manufacturer's
firmware turns it on for the length of a measurement only. The button does not
depend on it, tempting as that guess is on a board without a schematic. Left
on while the device is switched off, it drains the battery for nothing.

**The antenna switch needs configuring.** It hangs on four of the LR1110's own
pins. Without the switch table the radio still transmits and receives through
what leaks across the switch, which is enough to pass a test on the bench next
to a ground station and nowhere near enough in the air.

**Every modem change through the library resets the chip.** `begin()` and
`beginGFSK()` contain a fixed 300 ms wait. Called per frame, as the obvious
implementation does, three protocols keep the main loop blocked for most of
every second. See [Radio driver](#radio-driver).

**The core's UART receive buffer is 64 bytes**, under six milliseconds at
115200 baud, while the receiver's report is around a kilobyte once a second.
Anything that holds the main loop for longer cuts sentences out of it, and the
symptom is a fix that keeps dropping out under an open sky. The buffer is
enlarged with `SERIAL_BUFFER_SIZE` in `platformio.ini`.

**The Bluetooth library drives the red LED.** Bluefruit expects a blue LED as
its connection indicator, blinks it from a timer while advertising and lights
it while connected. The variant has to define `LED_BLUE` for the library to
build and maps it to the red LED, so the indicator is switched off with
`Bluefruit.autoConnLed(false)`. Left on, the main loop hides it by rewriting
the LEDs on every pass, except while the loop is held up: then the red LED
flashes by itself, most visibly during the GNSS shutdown on the way off.

**The core sets every output latch high on start-up**, and pin configuration
survives the reset that wakes the device from system-off. A supply enable left
as a low output while off therefore pulses high on every wake, before
`setup()` runs. Lines that have to hold a level while off are handed to the
internal pull resistors instead, which the latch does not affect.

---

## Bluetooth LE interface

Two services, so that a navigation app and the configuration page do not have
to share a channel, and up to two centrals at the same time:

| Service | UUID | Who may use it | Carries |
|---|---|---|---|
| Nordic UART | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | anyone who connects | NMEA sentences |
| Configuration | `88C00001-13A4-4AAB-998F-26EE246F7E7B` | clients holding a key handed out at the button | one JSON object per line, both ways |

Both have the same shape: a characteristic ending in `0002` that the client
writes to, and one ending in `0003` that notifies. The serial service accepts
writes because applications look for that characteristic, and ignores them.
Device Information and Battery are there as well.

A central is sent a stream only while it is subscribed to it: a navigation app
subscribes to the serial service and gets NMEA, the configuration page
subscribes to its own and gets JSON, and one that wants both subscribes to
both. There is no mode to switch.

Anyone within Bluetooth range can read the position from the NMEA stream. That
is deliberate: the beacon broadcasts the same position over the air on purpose.

### Sending never waits

Outgoing data goes into a queue per connection and stream (`byte_ring.h`) and
is handed to the stack from `blePoll()` only when the stack has room. A message
enters a queue whole or not at all, so a full queue costs a sentence or a
status report, never half of one. Host tests are in `test/test_ring`.

The reason is the radio. The library's own send call waits for room, up to a
tenth of a second per packet, and that wait would sit in the loop that has to
hit the FLARM and ADS-L time slots. Room is known without asking: the code
counts the notifications it handed over and the ones the stack reported as
sent (`BLE_GATTS_EVT_HVN_TX_COMPLETE`), and never has more outstanding than the
stack was configured to hold.

Packets are as large as the negotiated MTU allows, up to 244 bytes, instead of
a fixed twenty. Replies go before NMEA when both are waiting.

Incoming bytes are collected in the Bluetooth task and parsed in the main loop,
so a command never runs in the middle of a transmission.

### Protocol, version 1

Before a client is let in, only two commands count, see *Who may configure*:

```json
{"cmd":"auth","mac":"<64 hex>"}        HMAC-SHA-256 of the nonce under the client's key
{"cmd":"pair"}                         asks for a key; needs the button
```

Afterwards. Any of these may carry an `id`, which is echoed in the reply:

```json
{"cmd":"hello","v":1}                  opens the session
{"cmd":"get"}                          whole configuration
{"cmd":"set","cfg":{"pilot":"Flo"}}    partial update
{"cmd":"status"}                       live status, once
{"cmd":"beep","vol":60}                preview tone, changes nothing
{"cmd":"air","on":true}                transmit as if flying, not stored
{"cmd":"resetId"}                      the device's own address back, answers with cfg
{"cmd":"reboot"}
{"cmd":"bootloader"}                   enter the UF2 bootloader
```

Replies:

```json
{"r":"hello","v":1,"fw":"0.4.1","mtu":244,"mot":true,"radio":true,"board":"T1000-E","flash":8388608,"addr":12389208,"caps":["fanet","flarm","adsl","ldr","idreset","anyaddr","rx","vario"]}
{"r":"cfg","cfg":{...}}
{"r":"ok","cmd":"set"}
{"r":"ok","cmd":"set","refused":true}  an address was not allowed and kept its value; a cfg follows
{"r":"err","cmd":"set","msg":"missing cfg"}
```

Events, sent without being asked for:

```json
{"r":"auth","ok":false,"nonce":"<32 hex>","dev":"<12 hex>"}   prove yourself
{"r":"auth","ok":false,"wait":true}    waiting for the button
{"r":"auth","ok":true}                 let in; with "key":"<64 hex>" when the key is new
{"r":"status",...}                     once a second
{"r":"traffic"|"weather"|"name",...}   see Receiving
{"r":"saved","ok":true}                outcome of a deferred configuration write
{"r":"cfg","cfg":{...}}                the configuration changed on the device (double tap)
```

`hello` carries what does not change during a session, so the status message
does not repeat it every second:

| Field | Meaning |
|---|---|
| `v` | protocol version of the firmware |
| `fw` | firmware version string |
| `mtu` | largest write the client may send in one piece, in bytes |
| `mot` | something can sense movement: accelerometer, IMU or barometer |
| `radio` | radio initialised |
| `board` | `T1000-E` or `X1` |
| `flash` | external flash in bytes, `0` if it did not answer |
| `addr` | the address the device has by itself, as a number; what `resetId` goes back to |
| `caps` | what this build can do, for clients that want to hide the rest; `pps` on a board with a pulse line, `baro`, `imu`, `mag` and `haptic` when those parts were found. The page shows the ADS-L LDR switch only for `ldr`, the vibration switch only for `haptic`, and FLARM and ADS-L as one choice for `rxboth` |

The rules that let either side grow without breaking the other: unknown
commands get an error, unknown fields are ignored, absent fields keep their
value, and a client ignores events it does not know. A change that cannot be
expressed that way raises `v`.

On the client side, register the notification listener *before* enabling
notifications, decode with a streaming decoder, because a character can be
split across two packets, and run one GATT operation at a time: some platforms
refuse a second one while the first is in the air.

### Configuration fields

| Field | Meaning |
|---|---|
| `pilot` | name transmitted in FANET type 2 |
| `vendor`, `devId` | FANET identity |
| `fVendor`, `fDevId` | FLARM identity, independent of FANET |
| `fProto` | FLARM format: `0` alternate, `6` V6 only, `7` V7 only |
| `acType` | aircraft type 0–7 |
| `online`, `fanet`, `flarm`, `adsl` | feature switches |
| `ldr` | ADS-L on the O-band low data rate channel, independent of `adsl` |
| `rxOn` | listen for other aircraft; off leaves the receiver idle |
| `rxProto` | what to listen for: `0` FLARM and ADS-L, `1` FANET. `2` was ADS-L alone up to 0.7.0, when `0` was FLARM alone; it is taken as `0` now |
| `adslAddr` | ADS-L device address (24 bit), `0` derives it from the FLARM identity |
| `adslTable` | ADS-L address mapping table: `5` ICAO, `7` OGN (default), `8` FANET; with `anyAddr` also `6` FLARM |
| `anyAddr` | testing: addresses of other manufacturers are taken as well, see below. Stored |
| `gnssVrtc` | keep the GNSS backup supply on while the device is off, so the receiver keeps its clock and satellite data and the next fix is quick |
| `autoRx` | Listen as much as it takes to count the FANET neighbours, on by default, see "Counting the neighbours" |
| `trackMs`, `nameMs` | FANET intervals: position, 5 to 60 s (5 s is what FANET recommends at the least; older settings below it are raised), and name, up to 2000 s, `0` never. FLARM always sends twice a second, once in each slot; ADS-L once a second, switching frequency with every frame |
| `txPower` | −9 … +22 dBm; the band allows 25 mW e.r.p., see [Sharing the band](#sharing-the-band). Does not apply to `ldr` |
| `lbt` | listen before talk; off keeps to the 1 % duty cycle |
| `vario` | vario tones on the buzzer, see [Vario](#vario) |
| `buzzer` | 0–100 % |
| `haptic` | vibration with switching on and off and for presses, where there is a motor (X1); off by default |
| `lowVoltMv` | cutoff voltage, `0` disables |
| `autoOffMin` | motion timeout in minutes, `0` disables |

The identity is one 24 bit number shared by all three protocols, so a receiver
hearing the device twice sees one aircraft rather than two. The upper byte is
the FANET manufacturer id `0xBD`, held by this project; the lower two bytes are
the device number and are derived from the factory serial number in `FICR`
(`cfgResetIdentity()` in `config.cpp`).

Deriving it rather than shipping a constant means every unit is distinct out of
the box, which matters because most users never open the settings: a fixed
default would put every device on the same address. `FICR` is read only, so the
number survives reflashing and a configuration reset.

Because the number is self assigned, the transmitted address type says so:
FLARM frames use tag `3` (self assigned, OGN) rather than `2` (issued by
FLARM), and ADS-L uses mapping table `7` for the same reason. Register the
address at [ddb.glidernet.org](https://ddb.glidernet.org/) as device type OGN
to be identified by name on tracking sites.

**What may be entered** is decided in `identity.h`, for the page and for
anything else that talks to the device, and checked again by the page so that
the user is told why:

| | Allowed |
|---|---|
| Manufacturer byte, FANET and FLARM | `BD`, and `FC` and `FD`, which the FANET specification sets aside for devices without one of their own |
| Device number | `0001` to `FFFE`; FANET reserves the other two |
| ADS-L address | `0`, or an address as above; with table ICAO any address but `0` and `FFFFFF`, and never `0` |
| ADS-L table | ICAO, OGN, FANET. Not FLARM, which this device was never issued an address by; not the random address of table 0, which would have to change at every start; not the manufacturer pages, which are assigned on application |

Every other manufacturer byte belongs to somebody whose devices number
themselves within it, FLARM's among them, or is reserved. A part of a `set`
that is not allowed keeps the value it had, the reply says `"refused":true`,
and the configuration follows so that the client shows what is in effect. A
stored configuration goes through the same check when it is loaded.

**`anyAddr`** lifts the rule on the manufacturer byte, for tests against other
devices: every byte but `00`, `FE` and `FF`, and the ADS-L table FLARM. The
device numbers `0000` and `FFFF`, the random table and the manufacturer pages
stay out. It is a switch in the page's debug section, it is stored, and it is
applied before the addresses of the same `set`.

Switched off under an address that needed it, that address goes back to the
device's own, whole: the own manufacturer byte in front of another device's
number would be an address nobody chose. The page asks first.

A configuration file written before these rules does not have the field. If
its addresses only pass with it, `cfgLoad()` switches it on: somebody chose
that address when it was still possible, and an update must not change an
address behind its owner's back.

`resetId` puts the device's own address back on every protocol. The Bluetooth
name follows the FANET device number at the next start.

Changing the identity is a migration concern: a stored configuration wins over
the defaults, so `cfgLoad()` compares `CFG_VERSION` against the file and
re-derives the identity when the file is older, keeping every other setting.

### Status fields

| Field | Meaning |
|---|---|
| `fix`, `sat` | fix state and satellites in view (GSV, all constellations) |
| `lat`, `lon`, `alt` | position, only present with a fix |
| `spd`, `clb`, `hdg` | speed in km/h, climb in m/s (from the barometer where there is one), track in degrees |
| `bat`, `batP` | battery volts and percent |
| `chg` | USB VBUS present, i.e. charging |
| `chgSt` | only where the charger's lines are wired (X1): `0` not charging, `1` charging, `2` charged |
| `tx`, `txF`, `txA`, `txL` | FANET, FLARM, ADS-L and ADS-L LDR frame counts |
| `skip` | frames held back by the airtime account |
| `busy` | times the channel was found in use before a frame |
| `satU` | satellites used in the position; `sat` is those in view |
| `load` | percent of the recent FLARM and ADS-L frames that found the channel in use, see [A busy sky](#a-busy-sky) |
| `lvl`, `nb` | how much the beacon listens for FANET neighbours, 0 to 3, and how many it counted, the latter only once it knows, see [Counting the neighbours](#counting-the-neighbours) |
| `fV7` | whether the last FLARM frame used the newer format |
| `fSt` | last radio status code, `0` is success |
| `noMot` | seconds since movement |
| `air` | transmitting as if flying, see the `air` command |
| `gHz` | positions per second from the GNSS receiver: 4 as configured, 1 if it ignored that |
| `utc` | GNSS clock as unix seconds, `0` while unknown; the debug console shows how far it is from the computer's |
| `geo` | sea level above the WGS84 ellipsoid in metres, from the receiver |
| `pps` | only on a board with a pulse line: `0` no pulses, `1` pulses that are not believed, `2` the pulse sets the second, see [Where the second starts](#where-the-second-starts) |
| `lag` | with a steady pulse: milliseconds from the pulse to the end of the position sentence, the figure the boards without a pulse line have to assume |

### Who may configure

Both configuration characteristics are open at the Bluetooth level. Access is
decided above that, by a key.

A client is let in once it has shown that it holds a key this device handed
out, and a key is handed out only after a short press on the button. The
confirmation is physical on purpose: an attacker in radio range has the radio,
but the button is on the device.

```
client                                   device
  hello                          ->
                                 <-      auth ok:false, nonce, dev
  auth mac=HMAC(key, nonce)      ->                         (has a key for dev)
                                 <-      auth ok:true
  hello                          ->
                                 <-      hello ...

  pair                           ->                (no key, or key refused)
                                 <-      auth ok:false, wait      (repeated)
                                          ... button pressed ...
                                 <-      auth ok:true, key
  hello                          ->
```

- The key is 32 random bytes from the SoftDevice's hardware generator. The
  device keeps the last four in `/config.json` beside the settings; they are
  not part of what `get` returns or `set` accepts. The client files its key
  under `dev`, the device's own Bluetooth address.
- The key goes over the air once, when it is handed out. On every later
  connection the device sends a fresh 16 byte nonce and the client answers
  with its HMAC-SHA-256 under the key, so a recorded session holds nothing
  that could be replayed. A nonce is good for one answer.
- While a client waits for the button, the LED alternates green and red and a
  two-tone figure plays that is deliberately unlike the fix melodies. Ten
  seconds without a press drop the connection, with a low double tone to say
  so. While a request waits, a press means "let it in" and nothing else, which
  is why the wait is short. A new request may follow at once.
- The press is acted on as it goes down, not on release, with a click at once.
  It does nothing else, however long it is held: holding it until the melody
  used to switch the beacon off.
  The key is sent before it is written to flash, which takes a good part of a
  second; were that write lost, the client would only be asked for the button
  again.
- Two clients waiting at once are both turned away by the press: it cannot say
  which of the two it means, and the other may be a stranger who was waiting
  for exactly this moment.
- A client that has not been let in is told nothing but the challenge. No
  status, no settings, no events.

`sha256.*` is plain C++ and is checked against the FIPS 180-4 and RFC 4231
vectors in `test/test_sha256`; the page uses the browser's WebCrypto for the
same computation.

**Why not Bluetooth's own pairing.** The obvious design is to make the
characteristics require an encrypted link and let bonding identify the client.
That works on Android and macOS, where the system pairs on its own when a
protected characteristic is touched. Chrome and Edge on Windows and Linux do
not: pairing without a passkey is behind a browser flag there
(`enable-web-bluetooth-confirm-pairing-support`), and without it the first
subscription simply fails. A configuration page that needs a flag set is not
one to publish.

**What this does not cover.** The link is not encrypted. Someone recording the
connection at the moment a key is handed out has the key; pairing without a
passkey has the same gap in its older form. Someone recording a later session
sees the settings and the status, which is the position the beacon broadcasts
anyway, and gains nothing that lets them in.

The library still accepts a pairing request from anyone and stores a file per
bond. Nothing here relies on those bonds, so `limitBonds()` clears them at
start-up once there are more than eight, before they crowd the file system the
configuration lives in.

### Connection parameters and advertising

Five seconds after a central connects, once discovery is through, the device
asks for an interval of 60 to 90 ms; the same range is published as
the preferred parameters. The central is free to refuse. Slow enough to let the
radio rest between events, fast enough that a client limited to twenty byte
packets still gets the whole NMEA stream.

Advertising runs at 152.5 ms for thirty seconds after start-up or a
disconnect, then at about one second. It continues while one of the two links
is free; the library on its own restarts it only once every link is gone.

Both are small savings next to the GNSS receiver, which is what the battery
really goes on. They are taken because they cost nothing.

Two links cost SoftDevice memory, which comes out of a reserve at the bottom
of RAM. The linker script sets it to 32 KB, eight more than the core's
default, because how much the stack needs for a given configuration can only
be found out on the running device. If the connection settings (`kMaxMtu`,
`kEventLength`, `kNotifyQueue` in `ble_link.cpp`) are raised beyond what fits,
the stack refuses to start and the serial log says `ble: stack did not start`.

### Persistence

The configuration is written to `/config.json` in the internal filesystem
fifteen seconds after the last change, and again on disconnect and on shutdown.
A device without that file has not run this firmware before, and its file
system is formatted on that first start, see
[Bootloader and SoftDevice](#the-first-start-clears-the-file-system).
Waiting for the end of the session alone is not enough: a flat battery or a
client that never disconnects cleanly would cost the changes. Fifteen seconds
is long enough that dragging a slider is one write rather than fifty, and the
device runs for days on a charge, so there is no hurry.

Writing is atomic and verified. `FILE_O_WRITE` in Adafruit_LittleFS seeks to the
end of the file rather than truncating, so the old file has to be removed
first — appending would leave two JSON objects in the file, and a parser reading
the first one would faithfully restore the older settings on every start. The
new configuration is therefore written to `/config.new`, read back and parsed,
and only then moved into place. The outcome is reported to the client as
`{"r":"saved","ok":true|false}`, so a failure shows up in the configuration page
rather than at the next start.

### NMEA output

Limited to `GGA` and `RMC`. The full GNSS stream is more than a client limited
to twenty byte packets can take. `GSV` is consumed on the device to count
satellites in view, but not forwarded. With a barometer `$LK8EX1` follows ten
times a second, with an IMU `$PCPROBE` five times, see [Vario](#vario).

---

## Bootloader and SoftDevice

The firmware is built for the device as it is delivered, so that installing it
is copying one file and going back to other firmware is copying another.

| From | What | Installed by |
|---|---|---|
| `0x00000` | MBR | the factory; never written here |
| `0x01000` | SoftDevice S140 **7.3.0**, Nordic's Bluetooth stack | the factory, or `firmware-full.uf2` |
| `0x27000` | the application | `firmware.uf2` or `firmware-full.uf2` |
| `0xED000` | internal file system, 28 KB | |
| `0xF4000` | UF2 bootloader | the factory; see below |

`INFO_UF2.TXT` on the bootloader drive says what a device carries. As
delivered:

```
UF2 Bootloader 0.9.1-5-g488711a ...
Model: Seeed T1000-E for Meshtastic
Board-ID: nRF52840-T1000-E-v1
SoftDevice: S140 7.3.0
```

### Building for 7.3.0

An application is linked against one SoftDevice version and starts where that
version ends: `0x26000` under 6.1.1, `0x27000` under 7.3.0. On the wrong one
it installs without complaint and never starts.

The Arduino core builds for this chip against 6.1.1 and has no linker script
for anything else, although it carries the 7.3.0 headers. Three things in this
repository change that:

| | |
|---|---|
| `boards/t1000e.json` | selects `sd_version` 7.3.0 and its firmware id `0x0123`, which is also what the DFU package the build produces asks for |
| `linker/nrf52840_s140_v7.ld` | the core's script with the application moved up one page and a larger RAM reserve for the SoftDevice |
| `uf2_postbuild.py` | checks that the SoftDevice it packs is the one the application was built for |

### When the SoftDevice is a different one

Other firmware for this board runs on 6.1.1 and replaces the SoftDevice when
it is installed. For a device in that state there is `firmware-full.uf2`,
which carries S140 7.3.0 in front of the application.

That is something the bootloader provides for: it counts the SoftDevice as
part of the application space, writes everything from the end of the MBR up to
its own start, skips blocks addressed to the MBR, and finds the application by
asking the SoftDevice in flash for its size rather than assuming one. One file
thus replaces the SoftDevice and installs the application, and neither the MBR
nor the bootloader is touched. If the copy is interrupted, the bootloader is
still there and the file can be copied again.

`uf2_postbuild.py` takes the SoftDevice out of a bootloader image that ships
with the Arduino core and puts the application behind it. The image is one for
the nRF52833, the board the core does build against 7.3.0; the SoftDevice is
the same file for both chips, and nothing else is taken from it. The result
has been compared byte for byte with the SoftDevice file Nordic publishes.

### The first start clears the file system

The internal file system is 28 KB and shared by whatever firmware is on the
device. What a predecessor left in it can be enough to make every attempt to
store the settings fail. `cfgLoad()` therefore formats it when it finds no
configuration of its own, which is exactly the case in which nothing of this
firmware's is in it yet. The other firmware's settings are gone after that; it
starts with its defaults when it is installed again.

### The bootloader

Leave it alone unless there is a reason. It is the one thing that cannot be
repaired by copying a file: the device is sealed and has no debug connector on
the outside, so a bootloader that does not start stays that way.

The bootloader is the
[Adafruit nRF52 bootloader](https://github.com/adafruit/Adafruit_nRF52_Bootloader),
which knows this board as `t1000_e`. What the device is delivered with is that
project at the commit which added the board, a few days before version 0.9.2.
Its [releases](https://github.com/adafruit/Adafruit_nRF52_Bootloader/releases)
hold two files for the board, and only files with that board name may be used:

| File | Contains | How |
|---|---|---|
| `update-t1000_e_bootloader-<version>_nosd.uf2` | the bootloader alone | copy onto the bootloader drive, like a firmware |
| `t1000_e_bootloader-<version>_s140_7.3.0.zip` | bootloader and SoftDevice 7.3.0 | `adafruit-nrfutil`, below |

```bash
pip3 install --user adafruit-nrfutil
adafruit-nrfutil --verbose dfu serial --package t1000_e_bootloader-<version>_s140_7.3.0.zip -p <port> -b 115200 --singlebank --touch 1200
```

`<port>` is the serial port the device shows up as. `--touch 1200` asks a
running firmware to enter the bootloader; leave it out when the device is in
the bootloader already. Seeed describes the same procedure, with the package
the device was delivered with, in the
[T1000-E guide](https://wiki.seeedstudio.com/sensecap_t1000_e/). It is also
the way to bring a device back to the delivered state from anything else.

Versions after 0.9.2 reworked large parts of the bootloader. What this
firmware relies on, see below and under [Power](#power), has been checked
against 0.9.2 only.

Devices sold with Seeed's LoRaWAN firmware carry a different bootloader, and
nothing here has been tried on one. Reports in Seeed's forum say that it shows
no serial port in update mode, which rules out the procedure above, and does
not accept a bootloader file on its drive, but that an application for
SoftDevice 7.3.0, Meshtastic in that case, installs on it as it is.

One has been looked at since (issue 3), together with Seeed's bootloader
image (`UF2 Bootloader 1.00`, model `Seeed T1000-E for LoRaWAN`). It compares
none of the values this firmware leaves in `GPREGRET`, so the configuration
page cannot start its update mode, and it starts that mode whenever the button
is held at reset, which a long press for switching on is. It also left the
last flash page of a file unwritten when the page was only partly filled;
`uf2_postbuild.py` now pads both files to a full page, which does nothing to
other bootloaders. Switching on and updating would work differently from every
other device, so that variant is listed as not supported.

The MeshTracker X1 enters update mode the same way as the T1000-E, by the
button and a double connection of its USB-C plug, according to the SoftRF
instructions for that board. From the computer, the 1200 baud touch works as
on the T1000-E; its bootloader then shows a serial port, not a drive.

### Licences

The project is under CC BY-NC 4.0, see [LICENSE.txt](LICENSE.txt).

The SoftDevice is Nordic Semiconductor's and is distributed in binary form
under [their licence](licenses/nordic-softdevice.txt): redistribution is
allowed with the notice attached, for use on Nordic chips only, unmodified.
That is why `firmware-full.uf2` can be published, and why the licence text is
in this repository. The SoftDevice itself is not: the build takes it from the
Arduino core. The bootloader is MIT licensed and is not redistributed here.

Two parts of the source carry their own licence: the vario fusion and tone map
(`src/vario_fusion.*`, `src/vario_tones.*`) are under the MPL 2.0, file by
file, and Bosch's BMM350 driver in `lib/bmm350/` under BSD-3-Clause.

The Arduino core and TinyGPSPlus are under the LGPL 2.1, which asks that
whoever receives the firmware can rebuild it with a changed library. With the
complete source and build in this repository, that holds.

### Entering the bootloader from the configuration page

`{"cmd":"bootloader"}` resets into the UF2 bootloader, where the device appears
as a mass storage volume. Bluetooth is not available there: UF2 mode brings up
USB, not the radio.

**Triggering it away from a computer is harmless.** `enterUf2Dfu()` sets
`GPREGRET` to `DFU_MAGIC_UF2_RESET`, and the Adafruit bootloader treats that
path as `bootloader_dfu_start(false, 3000, true)`: if the host has not
enumerated USB within three seconds, it gives up and starts the application
again. Checked against the source of version 0.9.2, which is the delivered
bootloader plus one change for another board. The bootloader also returns to the application when a cable that was
enumerated is unplugged again.

The application then comes up running rather than switched off, because the
wake gesture is only required when the reset reason is `RESETREAS.OFF`. A reset
out of the bootloader is a software reset, so `confirmWake()` is skipped.

### No update over Bluetooth

Updating without a cable would be convenient and is not offered. Each of the
three ways to do it runs into something:

| Route | What stops it |
|---|---|
| From the configuration page | The bootloader's update service (`00001530-1212-EFDE-1523-785FEABCD123`) is on the Web Bluetooth blocklist, so no page can open it |
| Through the configuration channel, with the application receiving the image | The bootloader keeps a single copy of the application. It cannot take over an image the application has stored, and the application cannot overwrite itself |
| From a phone, with a DFU app and the `firmware.zip` the build also produces | Works: `enterOTADfu()` starts it. But that mode has no timeout. Entered by mistake away from a computer, the device stays in the bootloader until an update completes or it is reset |

The third is the one that could be added, behind a confirmation that makes the
consequence clear.

---

## GNSS

AG3335 on UART at 115200 baud, set to four fixes a second (`$PAIR050,250`). The X1's receiver refuses that and runs at one.

The part is an **Airoha** design and takes the `$PAIR` command set. It accepts
some of the older MediaTek `$PMTK` sentences and silently ignores the rest,
which is a good way to end up with a receiver in a mode nobody asked for:
duty-cycling it with `$PMTK225`, for one, leaves it not updating after the
first fix. There is no duty cycling at all.
Reception is what the device exists for, and the battery is looked after by
switching off after a period without motion instead.

### Starting and stopping

The sequence is the one in the manufacturer's driver (`ag3335.c`):

| | Step | Why |
|---|---|---|
| Start | main supply on, wait 50 ms | |
| | 3 ms high pulse on `RINT` | brings the receiver out of backup mode |
| | `$PAIR382,1`, 25 times at 40 ms | stops it from dozing between fixes; repeated because the first ones are lost while it is still asleep |
| | the settings below | only now is it certain to be listening |
| Stop | `$PAIR382,0`, 4 times | allow sleep again |
| | `$PAIR650,0`, 25 times | enter backup mode until woken by pin |
| | wait 50 ms, main supply off | |

Backup mode is what makes the next start quick. With the backup supply on, the
receiver keeps its clock and what it knows about the satellites, and comes back
with a hot or warm start instead of searching the sky from nothing. Every step
matters. Cutting the main supply without asking for backup mode, or starting
without the pulse on `RINT`, keeps the backup supply on to no reliable effect,
and the fix takes as long as a cold start. Settings sent once, a second after
power-up, go to a receiver that may not be awake to hear them.

The start is stepped from the main loop (`gnssTick()`), because it is two
seconds of mostly waiting. The stop is blocking; it happens on the way to
switching off.

There is no supply for an antenna amplifier to switch, and no other enable
line: `EN`, `VRTC`, `RST`, `SINT`, `RINT` and `RESETB` are all there is.

### Settings

Applied on every start and deliberately **not** written to the receiver's own
memory (`$PAIR513`), so the module is in a known state whatever a previous
firmware left behind:

| Command | Purpose |
|---|---|
| `$PAIR050,250` | four fixes a second, for the 500 ms limit on the age of an ADS-L position. Sentences from the full second mark the UTC second and go to Bluetooth; the others only update the position |
| `$PAIR066,1,1,1,1,0,0` | GPS, GLONASS, Galileo and BeiDou. Four constellations rather than GPS alone is the single biggest lever on time to first fix and on holding a fix under a wing |
| `$PAIR062,<id>,<rate>` | `GGA` and `RMC` on every fix, `GSV` on every fourth, for the satellite display; everything else off |
| `$PAIR752,2,100` | only on a board with a pulse line: a pulse of 100 ms each second while there is a 3D fix. From the protocol specification of Quectel's modules on the same chip (packet type 752: `2` is "3D fix only", the width is in milliseconds); **not tried on a device** |

The receiver answers each command with `$PAIR001,<command>,<result>`, `0`
for done. A setting is sent again every 300 ms until its answer is in, up to
ten times. What became of each is in the start-up text on the USB port, for
example `setup 066:0 050:0 062:0 ... rate:250`, with `-1` for no answer and
`x3` behind a command that had to be sent three times.

**The receiver falls asleep if it is not talked to.** Without `$PAIR382,1`
within about a second of its start it still reports once a second, but hears
nothing for some twelve seconds. Measured on a T1000-E, ten starts each, off
the normal way in between:

| First command after power-up | Heard |
|---|---|
| after 0.1 s | 10 of 10 |
| after 1 s | 3 of 10 |

Up to 0.5.2 the receiver was switched on early in `setup()`, which then took
another second for the radio, Bluetooth and the melody. One normal start in
four sent every setting to a receiver that did not hear it, which then stayed
at one fix a second for the session. `gnssStart()` is therefore the last thing
in `setup()`, and nothing that takes time may go behind it.

**It restarts on `$PAIR066`**, the command that sets the constellations; the
answer comes after the restart, some 300 ms later. Sent again before that, the
command only causes the next restart. The receiver forgets the setting
whenever it is switched off.

The start goes like this:

1. `$PAIR382,1`, the lock against sleeping
2. `$PAIR067` asks what the receiver searches for. No answer means that it does
   not hear: its supply is switched off and on, three times at most (`gnss does
   not hear` on the USB port). If it is not all four constellations, `$PAIR066`
   is sent, and the start begins again at 1 as soon as the answer is in.
3. the fix rate and the sentences
4. `$PAIR051` reads the fix interval back. If it is not 250 ms, step 3 runs
   again; `rate:` in the start-up text is what the receiver said.

That takes 2.5 s. 15 normal starts and 12 restarts in a row came out right.

**First report from an X1** (0.5.3, issue 8): the board is recognised
(`radio reply 07 11 01 18 00`), FANET is sent, and three things were wrong.

- FLARM and ADS-L failed with error -706, "parameter error". On the LR2021 bit
  rate, deviation and bandwidth are one command, which the library sends from
  each of the three setters with what it remembers for the other two; started
  in LoRa it remembers zeros. `Lr2021Traits::modulation()` now lets the first
  two fill that in and only requires the third to succeed. Not tried on an X1.
- Its receiver refused `$PAIR050,250` (result 2) and stayed at one fix a
  second. `$PAIR050,500` is tried next; whether it takes that is not known.
  `$PAIR021` is sent at the end of the set-up, so that the log has the
  receiver's firmware (`gnss says $PAIR021,...`).
- The second press for switching on, and the double press, were hard to hit:
  1500 ms instead of 800 for the first, 500 instead of 350 for the second.

It also printed more satellites in the position than in view (`sat 24/15`).
Probably a receiver for two bands, which reports each constellation once per
band, and the second report replaced the first; see `sats_in_view.h`, which
keeps the larger one, and counts QZSS and NavIC too. The start-up text lists
the satellites by constellation.

**Second report from an X1** (0.6.0): FLARM is sent now. Its receiver refuses
`$PAIR050` at 500 ms too and runs at one fix a second, as Quectel documents
for some modules on this chip; nothing to be done about that, and with the
pulse line the transmit timing does not depend on it. FANET was held back as
busy on every try and ADS-L on most, error -706: with listening before talk
and receiving both on, the receiver was started while it was receiving
already, which the LR2021 refuses. It is started from standby now
(`Radio::startReceiveFresh()`); the status field `rxerr` counts the starts
that still fail; it is in the `st` line on the USB port, not in the status
sent to the page. Not tried on an X1.

**On an X1 here** (0.6.3): the board, the LR2021 and every protocol work;
what the reports above left untried is confirmed. Fixed on the way:

- FLARM and ADS-L were never received. The LR2021 detected the preamble and
  never found the sync word: RadioLib switches on an 8 bit preamble detector,
  which these short preambles do not satisfy. `Lr2021Modem` sends the packet
  parameters once more with the detector off.
- The pulse line read low with a pull-down, see [Where the second starts](#where-the-second-starts).
- The button lost presses, see [Button](#button).

While running, a receiver whose fix times are a second apart for 15 s is set
up again from step 1, three times a session at most (`again:` in the start-up
text, `gnss at one fix a second` on the USB port). Everything the receiver says
besides its sentences is printed there as well (`gnss says`).

Until the receiver knows the time, its fixes are not on the quarter seconds
(`.012`, `.262`, ...). None of them is on the full second then, so the clock
for the transmit slots stays unsynchronised, which is right: the time is not
known yet either.

A receiver that runs sends sentences all the time, with a fix or without. If
nothing arrives for ten seconds its supply is taken away for half a second and
the start sequence runs again (`gnss silent` on the USB port). Not tried on a
device: no receiver has gone silent here yet.

What remains outside the firmware's reach is the antenna: a small one, in a
case that also holds a transmitter. A cold start, after the backup supply was
off or the device lay unused for hours, takes as long as the sky allows. An
A-GNSS aid would shorten that and is not implemented.

### Position filter

Nothing transmits straight from the parser. `gnss_filter.*` holds a small
filter that every fix passes through, and the transmit paths, the NMEA output
and the status all read its result. It is plain arithmetic with no Arduino
dependency, so it is covered by host tests in `test/test_gnss`.

| Rule | Reason |
|---|---|
| At least four satellites | Fewer is not a three dimensional solution |
| Step under 100 m/s | Catches receiver artefacts, not flying |
| Altitude step under 30 m/s | Altitude is the noisiest quantity a GNSS produces |
| Re-seed after four rejections | A fix regained far from the last one is real; insisting on a stale reference would reject the truth forever |
| Exponential smoothing of altitude, climb, speed and heading | Time constant based, so the result does not depend on how often the receiver reports |
| Heading held below 1 m/s | A stationary receiver reports meaningless headings |

Climb rate comes from the smoothed altitude; the board has no barometer, so
this is as good as it gets and is not comparable to a variometer.

### Walking or flying

`flight_state.*` decides which, because the protocols ask outright: FANET has
two different frame types and ADS-L a flight state flag. Host tests are in
`test/test_flight`.

Ground speed on its own does not answer it. A paraglider into wind stands still
over the ground for minutes, and walking to a launch in the mountains gains
altitude the whole way, so neither speed nor a changing altitude decides
anything alone.

| | Evidence | Held for |
|---|---|---|
| Takeoff | speed ≥ 15 km/h **or** climb ≥ 1.0 m/s | 5 s |
| Landing | speed ≤ 12 km/h **and** climb ≤ 0.5 m/s **and** altitude within 15 m over the whole period | 45 s |

The asymmetry is deliberate. Being shown as a walker while airborne is the
worse error, so a takeoff is accepted quickly; a moment of hanging still in the
air is not a landing, so the other direction takes a long, uninterrupted stretch
of evidence. The altitude range is what separates a glider parked in ridge lift
from someone standing in a field: both have almost no speed and gentle vertical
movement, but only one of them keeps drifting. A brisk walk uphill is about
0.3 m/s, comfortably below the 1.0 m/s that counts as flying.

The detector reads the **filtered** speed and altitude; raw values jitter enough
on the ground to change its mind. A lost fix resets the evidence but not the
state: what happened while nothing was received cannot count towards either.

**Climb does not count for the first minute after a fix.** A receiver that has
just found its position is still finding its altitude. On a table a T1000-E
brought it in by 20 m over half a minute, at up to 1.4 m/s, and reported a
flight thirteen seconds after its first fix, for a minute, on every start.
Speed counts from the first reading, so a beacon switched on in the air or
shortly before a launch is not held back by this; what it costs is that a
pilot who switches on while already parked in lift without ground speed is
shown as on the ground for up to a minute.

**A known limitation:** driving to a launch reads as flying, because it is fast
and the rule says fast is flying. FANET has a `Vehicle` ground status that would
cover it, but nothing on this board can tell a car from an aircraft.

### FANET frame selection

| State | Frame | Contents |
|---|---|---|
| Airborne | type 1, tracking | position, altitude, speed, climb, heading, aircraft type |
| On the ground | type 7, ground tracking | position and a status, here `Walking` |

Ground tracking carries no altitude, velocity or aircraft category, which is
the point: on the ground there is nothing to report about any of them, and
receivers show a walker rather than an aircraft at zero speed. Sending type 1
regardless would show a pilot on launch as an aircraft standing still in the
air.

**Transmission requires a live fix.** `haveFix()` demands that the filter holds
a position, that the satellite count is sufficient, and that the fix is younger
than four seconds. TinyGPS++ marks a location valid from the first fix onwards
and never takes it back, so the age check is what separates a live fix from the
memory of one — without it the device keeps transmitting a position it no
longer has.

Transmission stops the moment the fix goes stale, but the **tones wait ten
seconds**. A dropout of a second or two is ordinary and announcing it would
mean a beacon that chirps continuously under a wing. A loss that outlasts the
grace period plays a falling two note melody, the inverse of the one that
announces a fix, and resets the filter; regaining the fix is only announced if
the loss was.

---

## Power

### While switched off

The processor is in system-off, a few microamps, and wakes on the button
through GPIO sense, or when a cable is plugged in. That says nothing about the rest of the board. Pin
configuration is retained in system-off, and every line that still reaches a
part without supply feeds it through that part's protection diodes. The states
below are taken from the manufacturer's power-off routine; held with the
internal pull resistors rather than driven, for the reason given under
[Traps](#traps-worth-knowing-about).

| Line | State while off | What goes wrong otherwise |
|---|---|---|
| GNSS `EN`, `RST`, `RINT`, `SINT` | pulled low | `SINT` driven high feeds an unpowered receiver |
| GNSS `VRTC` | pulled high, or low with `gnssVrtc` off | |
| GNSS `RESETB` | disconnected | 13 kΩ pull-up into the receiver's output |
| GNSS UART | stopped, pins disconnected | |
| I²C SDA, SCL | disconnected | `Wire.begin()` enables both pull-ups, which keep the accelerometer half alive through its inputs |
| Accelerometer supply | pulled low | |
| Sensor supply (P1.06) | pulled low | left on, the thermistor, light sensor and divider draw several hundred microamps |
| Flash supply | pulled low | left floating, the flash may be half powered |
| LR1110 | cold sleep, NSS pulled high, SCK and MOSI pulled low | |
| Buzzer, LEDs | pulled low | |

Before the receiver's supply goes, it is sent into backup mode, see
[Starting and stopping](#starting-and-stopping). The radio is taken to standby,
its oscillator supply released, which resets it, and then put to sleep without
retention; the reset is what guarantees it is in a state sleep can be entered
from.

None of this has been measured. The board has no accessible test point in its
sealed case, so the figures come from what each path can carry, not from an
ammeter. What can be checked without one is the battery after a few days off.

### Switching off must not fail

`sd_power_system_off()` is documented to return only when the chip did not
power off, and writing `SYSTEMOFF` directly is ignored while the SoftDevice
owns the POWER peripheral. A device that falls through both sits in system-on
with the processor parked, where neither the button nor plugging in USB can
reach it: both only reset the chip out of system-off. `powerOffNow()` therefore
ends in system-off or in a reset, and after the reset the attempt is repeated
before the SoftDevice is started, where it cannot be refused.

The retained register is set to the value that tells the bootloader to start
the application directly.

### Watchdog

Sixty seconds, fed from the main loop. It is the only thing that gets the
device out of a hang, for the same reason as above: the button is read by the
loop that would be stuck. The library's start-up, for one, waits for the
radio's busy line with no timeout.

It stops by itself in system-off, and the bootloader feeds it while a firmware
file is being copied, so it interferes with neither. It cannot be stopped or
reconfigured once started and survives a soft reset.

### While running

- The main loop yields for a tick on every pass. Spinning flat out costs
  several milliamps and gains nothing: everything it polls is buffered or
  slower than a millisecond.
- The radio is asked for received frames when its interrupt line says there is
  one, not over the bus on every pass.
- The LR1110 runs from its switching regulator; the library selects the linear
  one, which roughly doubles the receive current.
- The battery is sampled every ten seconds with the sensor supply on for 30 ms,
  and everything else reads the stored value. The percentage follows the
  discharge curve of the cell rather than a straight line.
- Lying still, the device transmits less. Fifteen seconds without a movement
  report from the accelerometer drop the tracking interval to ten seconds
  (`kIdleTrackingMs`); any movement restores the configured one. A device whose
  accelerometer does not answer counts as moving.

### Switching on and off

| | Behaviour | Why |
|---|---|---|
| Wake | The press that woke the processor, a release, then a second press that is held (`confirmWake()`); anything else goes back to system-off | A button squeezed in a rucksack must not switch the device on |
| Start with an empty battery | Refused, with a low double tone | Starting the radio and the receiver would pull the cell further down |
| Hold for three seconds | Melody, then off on release | |
| No movement for `autoOffMin` | Off | Only while the accelerometer answers: a silent sensor looks like no movement and must never switch the device off by itself |
| Below `lowVoltMv` | Off after three samples in a row, ten seconds apart | The supply dips during a transmission, and one reading must not end the flight |
| Cable in or out | No change; off stays off, on stays on | Charging is not a reason to fly, and pulling a cable out is not a reason to start |

Whether the device should be running is kept in a one-byte file, `/power`
(`cfgPowerIntent()`), because nothing else survives everything that restarts
the chip: plugging in a cable wakes it from system-off, and pulling one out can
reset it outright as the supply changes over. `setup()` decides from the reset
reason and that file:

| Restarted by | Was | Then |
|---|---|---|
| The button, out of system-off | off | the wake gesture; failing it goes back to off |
| A cable, out of system-off | off | the charging state, with two rising tones |
| Anything else: power-up, watchdog, the firmware's own reset | on | runs straight away |
| | off | the charging state if a cable is in, otherwise system-off |

The charging state (`chargingIdle()`) starts nothing: no GNSS, radio or
Bluetooth, and the LEDs stay dark. The processor stays awake on USB power and
watches for the cable to come out, which ends in system-off with two falling
tones, and for the wake gesture, which switches the device on.

Switching off with a cable in leads there too. System-off would not notice the
cable coming out, so `enterSystemOff()` shuts the board down as usual and then
restarts into the charging state instead.

---

## Vario

### Sensors and fusion

`VarioSensors` probes the bus at start and uses what answers:

| Found | Climb rate | Lag |
|---|---|---|
| barometer and IMU | UltraBeep's fusion: attitude (Mahony), then a Kalman filter over altitude, climb and accelerometer bias | about 0.2 s |
| barometer | the two-state filter from the same source | about 0.4 s |
| neither (T1000-E) | the GNSS filter's climb, from the altitude | several seconds |

`vario_fusion.*` and `vario_tones.*` are ported from UltraBeep, by the same
author, and stay under the Mozilla Public License 2.0 as the originals are;
their headers name the revision. They carry what was learned flying with it:
adaptive barometer weight against airflow, holding the barometer off after a
button press, a spiral mode against the pressure modulation at 2 to 4 g. Keep
them in step with UltraBeep; `test/test_fusion` is its test suite.

A button press squeezes the case and moves the pressure; the press handler
tells the fusion to discount the barometer for 1.5 s. The SPA06-003 runs at
32 Hz with eight-fold oversampling, the rate the fusion's weights are given
for. Pressure altitude uses the standard atmosphere (QNH 1013.25 hPa), as
flight software expects when it is given a pressure.

With a magnetometer the attitude is turned about the vertical so that the
world's y axis is magnetic north (`alignToNorth()`); without one its heading is
arbitrary, which the climb does not care about. The magnetometer is not
calibrated for hard or soft iron: on a board with a battery a few centimetres
away that will need doing before the heading is worth showing.

The climb rate that goes into FANET, FLARM and ADS-L frames and into the status
message is the barometer's once it has settled (two seconds), the GNSS one
otherwise. The flight state keeps deciding from GNSS, as before.

### Movement without an accelerometer

The X1 has no accelerometer until the IMU arrives. For the idle cadence and
the auto-off, movement is then a fused climb or sink above 0.3 m/s, or a GNSS
ground speed above 1 m/s. That notices being carried uphill or walked, but not
slow level movement, and nothing at all while there is no fix. With the IMU,
rotation above 6 deg/s or a change of the acceleration above 0.5 m/s² counts,
as the T1000-E's accelerometer does.

### Tones

`VarioSound` plays UltraBeep's tone map without blocking: it is called on every
loop pass and switches the PWM on and off itself. The rules are UltraBeep's:
integration time 25 % (0.7 s), lift from 0.1 m/s, sink alarm below -2.5 m/s, a
weak-lift tick just below the lift threshold, a running beep cut short when
lift arrives, hysteresis at both thresholds. The pitches are moved up, since
UltraBeep's sink tones start at 62 Hz, which this piezo does not reproduce; the
climb rates, periods and duty cycles are unchanged.

They sound only while the flight state says airborne. Switching the mode on,
by double tap or from the page, and starting with it on gives a minute of lift
tones on the ground, so the pilot can hear it work by raising the device; the
sink alarm and the weak-lift tick stay off on the ground, where every time the
device is put down would set them off.

### Button

The button's edges are taken by an interrupt, with the time they happened, and
bounces within 25 ms are ignored. Read in the main loop instead, a press was
seen late or not at all whenever the loop was held up, by a transmission for
up to 46 ms or by saving the settings for most of a second, and a contact that
bounced turned a double press into three on an X1.

### Double tap

A short press is answered only once no second one has followed within 300 ms,
so the status beep comes that much later than before. Two short presses toggle
`vario`, store it like any setting and send the new configuration to every
connected configuration client, so the page does not show a stale switch.

### Sentences for flight software

| Sentence | When | Content |
|---|---|---|
| `$LK8EX1` | barometer, 10 Hz | pressure in Pa, pressure altitude, climb in cm/s, temperature, 1000 + battery % |
| `$PCPROBE` | IMU, 5 Hz | `T`, quaternion × 1000, acceleration in mg, temperature in 0.1 °C, battery %, as 16 bit hexadecimal |

`$LK8EX1` is what external varios send and what XCTrack, XCSoar and LK8000
read; the format matches UltraBeep's. `$PCPROBE` is LK8000's C-Probe sentence.
XCTrack lists it among those it accepts, but not what it does with it, and
the quaternion convention it expects is not documented. It is sent as body to
world, w first, north along y when a magnetometer is present, and should be
treated as experimental until checked against the app.

---

## Receiving

Reception decodes into one common shape (`proto/report.h`) so that everything
downstream works on `Traffic`, `Weather` and `Name` alone and never branches per
protocol.

What each protocol yields:

| Protocol | Decoded |
|---|---|
| FLARM | aircraft position, velocity and category, both frame formats |
| FANET | aircraft (type 1), ground objects (type 7), pilot names (type 2) and weather stations (type 4) |
| ADS-L | aircraft position, velocity and category |

FLARM is the awkward one. Positions are transmitted with their most significant
bits removed and are only meaningful against a nearby reference, and the
timestamp keys the cipher, so nothing can be decoded before the receiver has its
own fix and a correct clock. A clock more than a second out simply fails to
decrypt, which looks identical to no traffic at all.

FANET and ADS-L carry absolute positions and decode on their own.

The ADS-L address mapping table is wider than the data port's `<IDType>`, which
only distinguishes unassigned, ICAO and FLARM addresses. ICAO and FLARM map
across; OGN, FANET and the manufacturer pages have no counterpart and are
reported as unassigned rather than misattributed.

### NMEA output

Navigation applications understand the FLARM data port sentences, so every
protocol is reported through those regardless of how the frame arrived. The
field layout follows the FLARM Data Port Interface Control Document (FTD-012).

```
$PFLAU,<RX>,<TX>,<GPS>,<Power>,<AlarmLevel>,<RelativeBearing>,<AlarmType>,
       <RelativeVertical>,<RelativeDistance>[,<ID>]

$PFLAA,<AlarmLevel>,<RelativeNorth>,<RelativeEast>,<RelativeVertical>,<IDType>,
       <ID>,<Track>,<TurnRate>,<GroundSpeed>,<ClimbRate>,<AcftType>
```

`$PFLAU` goes out once a second while receiving and is what a consumer uses to
detect that a compatible stream exists at all. `$PFLAA` follows for each
aircraft. Positions are expressed relative to our own, so both a fix and a
decoded target position are required; without either, no sentence is produced.

No collision computation happens on the device, so `<AlarmLevel>` is always `0`
and the alarm fields stay empty. Consumers read that as traffic information
rather than a warning, which is the intent: this is a beacon, and any warning
logic belongs to the application.

Aircraft categories use the data port enumeration (`1` glider, `7` paraglider,
`8` powered and so on). FANET and ADS-L categories are mapped onto it; several
have no counterpart and become `A`, unknown.

Weather stations have no standard sentence, so they use a proprietary one.
Empty fields mean the station did not report that value:

```
$PBDWX,<id>,<lat>,<lon>,<temp C>,<dir deg>,<wind km/h>,<gust km/h>,
       <humidity %>,<pressure hPa>,<battery %>
```

### Status events

Each decoded frame is also pushed to configuration clients as an event, which
is what the configuration page lists:

```json
{"r":"traffic","src":"FANET","id":12388875,"type":7,"n":3,
 "lat":47.891290,"lon":12.194160,"alt":1200,"spd":36,"clb":-2.5,"trk":90,"rssi":-78}
{"r":"weather","id":12388875,"temp":21.0,"wdir":90,"wind":10.0,"gust":16.0,
 "hum":50,"press":1013.2,"bat":100}
{"r":"name","id":12388875,"name":"Test Pilot"}
```

`age`, in seconds, appears on reports replayed from the cache when a session
opens and is absent on live ones.

Clients ignore any `r` they do not recognise, so these can be extended without
breaking older ones.

### The station cache

Sent straight to whoever is connected and then forgotten, decoded reports
would leave a client that connects a minute later with an empty list until the
next frame happens to arrive. `rx_cache.*` therefore keeps the last five
minutes: one
entry per address, holding its position, its name and, for a weather station,
its measurements, because those arrive in separate frames that belong together.
Twenty-four entries, oldest evicted when full, cleared when reception is
switched off. Host tests are in `test/test_rxcache`.

It is handed over when a client opens its session with `hello`, a few entries
per pass as the queue empties (`continueReplay()` in `main.cpp`), because the
whole cache is larger than the queue. Each replayed report carries an `age` in
seconds, so nothing minutes old is shown as if it had just come in; live
reports omit the field.

The cache lives in RAM only. Switching the device off loses it, which is
correct: what was in the air five minutes and one power cycle ago is not
information.

---

## Configuration page

`tools/index.html` is one file with no dependencies. Styles, script and the
logo are inline, and it loads nothing from anywhere. It is served at
<https://beacon.breezedude.de/>, and publishing a new version is copying the
file there. A local copy works as well, from a web server on
`localhost` or opened directly; Web Bluetooth needs a secure origin, which
excludes plain `http` from anywhere else. It needs Web Bluetooth, which means a Chromium browser on
Windows, macOS, Linux, ChromeOS or Android. Firefox and Safari, and with them
every browser on iOS, do not have it.

| | |
|---|---|
| Language | `TEXT` holds one dictionary per language. Static text is filled in through `data-i18n` attributes, the rest through `t(key)`. The browser's preference decides, the button in the header overrides it. Adding a language is a new dictionary and one more entry in the toggle |
| Theme | Follows the system; the button overrides it. Every colour is a token defined for both themes |
| Key | The key from the beacon is kept in `localStorage`, filed under the beacon's address. Storage belongs to the origin the page was opened from, so a copy opened from somewhere else asks for the button once more |
| Settings | Every change is sent at once; typing is held back until it settles. There is no save button to forget |
| Received stations | Kept as received and put into words when drawn, so the list follows a change of language |

### Debug console

Hidden behind an **Enable debug** button in the footer, off by default and
remembered. It shows the raw configuration traffic in both directions with a
timestamp, one switch per direction, and a line cap of 300. Autoscroll sticks
to the bottom only while the reader is already there, so scrolling back through
the log is not fought by every arriving line.

**Capture NMEA** subscribes the page to the serial service, exactly as a
navigation app does, so what the console then shows is what such an app
receives. Nothing changes on the device, and the subscription ends with the
connection.

Every ten seconds the console prints a line about the clock: the GNSS time and
how far it is from the computer's, the geoid height, the GNSS rate, and on a
board with a pulse line whether the pulse is in use and how long after it the
report arrived.

**Force air** makes the beacon transmit as flying and at the full rate whatever
the flight detector says: FANET as tracking rather than ground tracking, FLARM
and ADS-L with their airborne state. It is for testing on the ground, where
receivers may hide aircraft that are parked; the speed sent is still the real
one, and a receiver may look at that as well. The switch lives in RAM only, so
it ends when the beacon restarts or is switched off, and stays on when the page
disconnects. It does not affect the vario tones or the auto-off.

**Allow all addresses** is the setting `anyAddr`, see
[Configuration fields](#configuration-fields). Unlike the others here it is
stored on the device, and the Identifiers section says so while it is on.

A failed connection names the step it stopped at, in brackets after the
message: `gatt`, `service`, `characteristic`, `notify` or `hello`, and the
error's name.

A configuration service that is not found, on a beacon that has one, means the
phone or computer answered from the service list it kept from an earlier
firmware. Android keeps one for every device it is paired with, Windows for
devices it has seen. The page says so and what to do: unpair or remove the
beacon in the Bluetooth settings, switch Bluetooth off and on, connect again.
A change to the services in a firmware update brings this on for anyone paired,
which is a reason to keep the service layout stable.

### Working on it without a beacon

The connection can be exercised without hardware by replacing
`navigator.bluetooth` from the browser console with an object whose
`requestDevice()` returns a stand-in: a `gatt` with `connect()` and
`getPrimaryService()`, and characteristics that answer the commands of the
protocol above. That is enough to walk through the first connection, the
button, a reconnect with a stored key and a failure.

---

## Diagnostic output

The USB serial port (115200 baud, any terminal) is silent until something
opens it, and then prints. It never waits for the terminal: a line that does
not fit into the port's buffer is dropped, so a terminal that stops reading
cannot disturb the transmit timing.

When the port is opened, what the device is:

```
=== Breezedude Beacon 0.5.0 ===
Board    : T1000-E (radio reply 07 22 01 03 07)
Sensors  : accel yes, baro no, imu no, mag no
Radio    : ok (status 0)
Transmit : fanet 1, flarm 1, adsl 1, ldr 1, lbt 1, power 16 dBm
Receive  : fanet
GNSS     : running, setup 066:0 050:0 062:0 062:0 062:0 062:0 062:0 062:0 062:0
```

Then lines, each led by the millisecond counter at the moment it was written:

| Line | Meaning |
|---|---|
| `gga 140604.250` | a position sentence is complete, with the fix time it carries; `rmc` likewise |
| `tx flarm7 sent at 473 took 42 radio 0 setup 8789 listen 9766 air 12695` | a transmission: what (FLARM with its format, `flarm7-upper` for the frame in slot 1 on 868.4), the outcome (`sent`, `busy`, `nobudget`, `FAILED`), where in the second it was due by the device's own clock, how long the radio was occupied in ms, the radio's status code, and in microseconds the time to set the modem up, to listen, and in the transmit call |
| `rx flarm 868.4 end 873 ms 3F0004 -78 dBm ok` | a frame received for the pilot (receiving on, key `v` in the bench build): protocol, frequency, ms into the UTC second when it was picked up, shortly after its end, the sender where known, the signal, and what came of it: `ok`, `undecoded` (checksum, or for FLARM a key that did not fit the second), `manchester` (ADS-L coding broken), `nofix` (FLARM needs the own position and time first), `short` |
| `st fix 1 sat 12/34 hdop 1.1 ghz 4 sync 1 pps 0 air 0 moving 0 bat 4.16 alt 505 spd 0.1 clb 0.0 tx 21/34/17/17 skip 0 busy 0 rxerr 0 load 0 nb 1 lvl 1 airtime 9000` | once a second: fix, satellites used and in view, fixes a second, whether the slot clock is synchronised, the pulse state, whether it transmits as flying, movement, battery, the filtered altitude, ground speed and climb, the counters for FANET, FLARM, ADS-L and ADS-L LDR, the frames held back, the busy channels and the receive starts that failed, the channel load, the FANET neighbours counted and the listening level, and what the airtime account holds in milliseconds |
| `gnss setup 066:0 ...` | the receiver's answers once the settings are through |

All of the above is output. A release build takes nothing from the port:
what arrives there is read and thrown away, so that nothing plugged into the
USB socket can change what the beacon transmits.

The bench build, `pio run -e t1000e-bench` (`-DBENCH_KEYS=1`), takes single
keys, and says so in its start-up text. `a` switches Force air on and off, the
same switch as in the page's debug console, `f` steps the FLARM format through
V6, V7, alternating and back to the configured one, and `?` lists the keys.
Neither is stored. `g` prints the GSV sentences, and `n` pretends 4 FANET
devices in range, then 25, then none. `v` switches receiving for the pilot on
and changes between FANET and FLARM with ADS-L, and `R` switches it off and on;
neither is stored. `w` compares receiving with the 16 bits FLARM and ADS-L
share against the whole sync word of either, see
[Receiving FLARM and ADS-L](#receiving-flarm-and-ads-l), and ends that again.
`p` is a short press on the button, `x` switches the device
off, `o` on again while it is charging, and `r` restarts it. Four keys bring
about faults to see them dealt with: `1` sets the satellite receiver to one fix
a second, `c` to GPS alone, `d` leaves it alone after switching it on until it
sleeps, and `h` hangs the device as if in the start of the sensors.

`t` feeds test traffic through the receive path: an aircraft for FANET, for
each FLARM format and for ADS-L, at known offsets from the beacon's own
position, a FANET name and a weather station. The frames are built by the
encoders and handled like received ones, so the sentences a navigation app
gets for them can be checked without a second transmitter
(`tools/check_ble_nmea.py` reads them as such an app would). It does not
exercise the radio's receiver.

**A start that hangs.** Each part of the start leaves its name in a register
(`enterStage()` in `main.cpp`), and a timer restarts the device when the
sensors, the radio or another part takes longer than twenty seconds. The
watchdog would do that too, but the register does not survive its reset. The
next start flickers red for a few seconds and says where the last one stopped,
to whoever has the port open then and again in the start-up text:

```
Watchdog : the last start hung in 'sensors', 2 in a row; starting without sensors
```

After two in a row at the sensors or the radio the start does without that
part, so that a device with one part that does not
answer comes up and can be asked. Half a minute of running clears the count.

`tools/measure_timing.py` reads these lines, corrects the computer's clock by
NTP, and reports how long the position sentence takes and where in the true
UTC second every transmission was on the air. It runs on Windows and macOS
(`python3` there) and finds the beacon's port itself; to choose one, put it in
front of the seconds, as in `COM15 240` or `/dev/cu.usbmodem1101 240`:

```
python tools/measure_timing.py 240
gga .000  n=240  earliest   38.4  5%   39.5  median   44.8  95%   49.0 ms after the fix
tx flarm7     n= 22 sent= 22  on air  486.. 568 ms of the true second, slot 400..800, outside 0  ...  own clock -1 ms from UTC
```

Its accuracy is that of the NTP exchange, a few milliseconds on a good
connection; it prints the round trip and how far the servers disagree.

## Radio driver

The chip is reset and calibrated once, in `Radio::initChip()`. After that a
change of modem is the packet type command followed by every setting of the
new modem, 9 ms in all for the FSK modems. The library keeps the packet type command
to itself, because its own way of changing modem is `begin()`; `Lr1110Modem`
makes it reachable.

Both chips sit behind `ChipDriver` in `radio_chip.h`; `Radio` only sees that.
The LR2021 is reached the same way as the LR1110, except that RadioLib keeps
its packet type command private rather than protected, so the subclass sends
the raw command. Its receiver has no 234 kHz setting and uses 238 kHz.

A radio that does not start is tried again every ten seconds.

FSK settings are sent afresh before every FLARM and ADS-L frame rather than
only when the mode changes. A run of frames on one configuration was once seen
to stop being received after the first; that was observed together with several
other faults and never isolated, so the cheap precaution stays. Should a chip
turn out to need the full reset after all, building with
`-DRADIO_REINIT_EACH_FRAME=1` restores it, at the price of the slot timing.

Board specifics, all three from the manufacturer's board support code:

| | |
|---|---|
| Antenna switch | DIO5 and DIO8 high to receive; DIO5, DIO6 and DIO8 to transmit on the low power amplifier; DIO6 and DIO8 on the high power one |
| Regulator | DC-DC |
| TCXO | supplied from DIO3 |

The FSK receive bandwidth is 234 kHz. The signal is 200 kHz wide, 100 kbit/s
with 50 kHz deviation, and the next narrower setting cuts into it.

The low data rate channel of ADS-L is a fourth modem setting: other bit rate,
deviation, filter and frequency, and its own power, see [ADS-L](#ads-l). It
only transmits. `FskSettings` carries the Gaussian filter for that reason.

## Timing and channels

FLARM and ADS-L divide each UTC second into two slots, and in Europe each slot
belongs to one of two frequencies:

| | Slot 0, 400 to 800 ms | Slot 1, 800 to 1200 ms |
|---|---|---|
| FLARM | 868.2 MHz | 868.4 MHz |
| ADS-L, OGN | 868.4 MHz | 868.2 MHz |

Receivers hop between the two in step with this. A frame on the right
frequency in the wrong slot is not heard, and a ground station that listens on
one frequency all the time does not show the problem, which is how an
unsynchronised transmitter passes a bench test.

What is sent when:

| | Frequency | Due, ms into the second | Measured on the air |
|---|---|---|---|
| FANET | 868.2 MHz | 125 to 250, when due | not yet |
| FLARM | 868.2 MHz | 425 to 590, every second; 425 to 505 ahead of an early ADS-L frame on 868.2 | not yet |
| ADS-L, early | 868.4 MHz, one in four 868.2 | 640 to 715, every other second on average | not yet |
| ADS-L, late | 868.2 MHz, one in four 868.4 | 836 to 911, in the other seconds | not yet |
| ADS-L LDR | 869.525 MHz | 738 to 809, every second | not yet |
| FLARM, second slot | 868.4 MHz | 1000 to 1110, every second, keyed with the second before | 1007 to 1132 |

A frame is on the air some 20 ms after it is due: 9 ms to set the modem up,
10 ms to listen, and a few more inside the transmit call. The last column is
from a T1000-E over four minutes, in true UTC, with 0.7.0; windows that are
new since then are marked "not yet".

The moment inside each window is random per second, so devices whose clocks
agree do not transmit on top of each other.

FLARM goes out in both slots, as dedicated FLARM devices do. Up to 0.6.1 it
went in slot 0 only, so that a receiver on 868.2 MHz alone heard every frame;
but devices that also send FANET listen and send FLARM in slot 1 only
(SoftRF-MB issue 13), and for them that beacon was not there. The second frame
is due in the first 110 ms of the next second, which is 1000 to 1110 ms of
the slot, and is keyed with the second the slot began in, as receivers expect
and as the FANET+ devices do (their frames were logged up to 1320 ms). Before
1000 ms the late ADS-L frame has the radio. In 0.6.2 the window was 972 to
990 ms, so that the key came out right without further thought; two beacons
side by side then sent within milliseconds of each other every second, each
deaf to the other while sending its own, and received each other in 3 % of
the seconds in slot 1 against 55 % in slot 0 (issue 12). With the format set to alternate, slot 0 and slot 1
carry different formats, and which gets which is pseudo-random per second
(`proto::flarm::alternateFormat()`). A regular pattern met receivers in step:
the ground station listens to one slot a second, the other one the next, and
with the formats swapping by second it only ever heard V7.

LoRa is not slotted, but it occupies the radio for tens of milliseconds and is
kept clear of the rest. FANET's window opens at 125 ms, when FLARM's frame of
the slot before is either under way or given up; if it is still on the air,
FANET waits. It has let go of the radio by 390 ms at the latest. The deadline
of 330 ms is early on purpose: beacons that send FANET in the same second meet
again every five seconds, and one that finds no gap by the deadline moves to
the next second, out of step with the others. In a simulated crowd of 10
beacons and 20 FLARM devices 16 % of the FANET frames collided with it, 33 %
with a deadline of 380 ms; **not measured on a device.**

**ADS-L in the other slot.** ADS-L goes out once a second and changes its
frequency with every frame (C.2.5). The slot that goes with a frequency in the
table at the top is what SoftRF and this beacon hop by. GATAS hops in FLARM's
order instead (`countryregulations_v2.hpp`), and the one test there is of an
XC Tracer has it receiving ADS-L on 868.2 MHz before 800 ms (SoftRF-MB issue
26). Up to 0.7.0 they could not hear this beacon in ADS-L at all. So one frame
in every four is swapped into the other slot (`timing::AdslSchedule`), at a
random place in the block and on 868.2 and 868.4 MHz in turn. In a swapped
second with the early frame on 868.2, FLARM's frame on that frequency is due
by 505 ms, to leave it its 100 ms of rest.

The low data rate frame has the middle, around 800 ms, and the two ADS-L
windows lie on either side of it. What mirrors at 800 ms is the time on the
air, typically 662 to 742 ms, 760 to 840 for the low data rate frame, and 858
to 938. The rest of slot 0 belongs to FLARM. Both ADS-L windows are 75 ms wide
and not narrower because a beacon is deaf for some 36 ms while it sends:
in a narrow window two beacons send at the same moment more often and miss
each other. If the channel is busy, the backoff of 15 to 250 ms rarely leaves
room for a second attempt in the same window.

The share of a quarter is a compromise found by simulation, **not measured on
a device**: seconds with a frame received went from 94 to 71 % for SoftRF with
two beacons in the air and from 62 to 51 % in a crowd of 10 beacons and 20
FLARM devices, while GATAS with two radios went from never to a frame within
the last 10 s for 87 and 34 % of the time.

Nobody hops on the low data rate channel, so the two slots mean nothing to it.
The spec defines no time slot for it either, but describes its receivers as
listening in the Direct slot, 450 to 1000 ms (G.2.3), so that is where the
frame goes, in the same window every second. That window overlaps the other two
by a little; the frame that finds the radio taken waits for it. A frame
occupies the radio for up to 46 ms, from setting up the modem to being back in
receive. The host test holds the end of every other window that far from the
start of the next, and all deadlines that far from each other: a frame that
had to wait until its deadline may delay the next one, which then still fits
before its own.

### Where the second starts

On the T1000-E, which has no pulse-per-second line, the start of the second is
taken from the arrival of the `GGA` sentence, which leads each report, minus a
latency of 45 ms (`slot_clock.*`). A report can be seen late, when the
loop was busy, but never early, so the earliest of the last five is used; a
lasting shift, such as the receiver aligning its output to UTC after the first
fix, is followed within five seconds.

The latency is measured, on one T1000-E, with `tools/measure_timing.py`: the
sentence of the full second is complete 37 to 50 ms after the fix, 45 ms in the
middle, at one fix a second as at four. Until then the firmware assumed 90 ms,
the figure other firmware for this receiver uses, and its clock ran 46 ms
ahead; with 45 ms it is within 2 ms of UTC. That is one device and one
receiver firmware, so the windows are placed so that an error of 35 ms either
way still lands every emission inside its slot, and a host test holds them to
that. A frame that cannot start before its deadline is dropped for that second
rather than sent in the wrong slot.

The X1 has a pulse line. Its rising edge is the start of the second, noted by
an interrupt to the millisecond, and with it the late ADS-L window grows from
75 to 115 ms. The receiver drives it weakly: with the pull-down the firmware
first set, the line read low all the time. It is read without a pull resistor.
The pulse is believed only while it behaves like one
(`SecondClock::pulseState()`):

- edges one second apart, within 20 ms, three in a row
- the last one less than 2.5 s ago
- the second it marks within 250 ms of the one the reports imply
- and reports arriving, because the pulse says nothing about which second it is

Anything else, a floating pin, a line that carries something other than the
pulse, a receiver that pulses before it has aligned itself to UTC, leaves the
clock on the reports exactly as on the T1000-E. The status field `pps` says
which it is, and `lag` gives the measured time from the pulse to the end of the
sentence, to compare with the 45 ms measured on the T1000-E from outside. On
an X1 `lag` is 65 to 100 ms, so its latency for the time without a pulse is
set to 75 ms (`Board::gnssLatencyMs`).

Reception follows the slots, see [Receiving FLARM and ADS-L](#receiving-flarm-and-adsl).

## Sharing the band

FANET, FLARM and the two main channels of ADS-L transmit between 868.0 and
868.6 MHz. ETSI EN 300 220-2
(V3.3.1, 2025) calls that band M and allows two ways of using it:

| | Duty cycle | Polite spectrum access |
|---|---|---|
| Clause | 4.4.3 | 4.6, Tables 17 and 18 |
| Before each transmission | nothing | listen at least 160 µs; defer while the channel is above the CCA threshold |
| Time on air | at most 1 % of an hour, 36 s, across the whole band | at most 100 s per hour for each 200 kHz |
| Pause on one frequency | none | at least 100 ms between two transmissions |
| Single transmission | | at most 1 s |
| Power | 25 mW e.r.p. | 25 mW e.r.p. |

Polite access may add frequency agility, moving to another channel when one is
busy, but does not have to. These protocols cannot: their frequencies are fixed.

The `lbt` setting chooses between the two, and is on by default.

ADS-L LDR is in another band, 869.4 to 869.65 MHz: 500 mW e.r.p. and 10 % duty
cycle. It is kept out of the account below. The beacon sends at most one such
frame a second, 9 ms, which is under 1 % without any bookkeeping. It listens
before the frame like the others while `lbt` is on.

### The account

`airtime.*` keeps a bucket of microseconds that fills at a steady rate and is
emptied by every transmission. Whatever the pattern of transmissions, no hour
can hold more than the capacity plus an hour of refill, and both are chosen to
stay under the limit:

| | Refill | Capacity | Worst hour | Limit |
|---|---|---|---|---|
| Duty cycle | 9 ms per second | 3 s | 35.4 s | 36 s |
| Polite | 25 ms per second | 9 s | 99 s | 100 s |

The polite limit applies per 200 kHz, so 868.2 and 868.4 MHz could each have
their own. One account for both is stricter than required and simpler. The
host tests in `test/test_airtime` drive the account with a sender that takes
every chance it gets, for hours and across the millisecond counter wrapping,
and check the worst hour.

A frame is admitted on, and booked at, its computed time on air
(`airtime::loraUs`, `airtime::fskUs`): preamble, sync word and payload at the
bit rate, which is exact. Up to 0.5.1 it was booked at the longer of that and
the time the driver's transmit call took, to be on the safe side. Measured,
that call takes 13 ms for a frame of 5 ms and 30 ms for a FANET frame of 25,
the rest being bus transfers. Booked that way FLARM and ADS-L alone came to
26 ms a second against a refill of 25, and after some ten minutes of flight
with all three FANET all but stopped. `test/test_airtime` flies both cases.

| Frame | Time on air |
|---|---|
| FANET tracking, 15 bytes | 25.2 ms |
| FANET ground tracking, 11 bytes | 22.7 ms |
| FANET name, up to 28 bytes | up to 35.5 ms |
| FLARM | 4.9 ms |
| ADS-L | 4.6 ms |
| ADS-L LDR, not in this account | 9.0 ms |

### Who gives way

FLARM and ADS-L are sent once a second in fixed slots, and a frame that misses
its slot is lost. FANET is not slotted. So FANET is the one that gives way: it
is only sent while the account holds, besides the frame itself, two seconds'
worth of whichever slotted protocols are switched on. A FANET frame that does
not fit stays due and is tried again in the next second.

What that means in practice, while moving:

| Switched on | With `lbt` | Without |
|---|---|---|
| FANET, every 5 s | every 5 s | every 5 s |
| FANET every 5 s, FLARM, ADS-L | all as set | about a third of the FLARM and ADS-L frames lost, FANET hardly at all |

FLARM twice and ADS-L once a second come to some 14 ms a second, FANET every
5 s at the longer coding rate to 7 more, against the 25 the polite rule
refills; the 1 % rule refills 9 (`test_everything_as_sent_fits_for_four_hours`,
`test_without_listening_the_slotted_frames_do_not_fit`).

### A busy sky

FANET asks for the position interval to grow with the number of neighbours,
`(neighbours / 10 + 1)` times the basic one. Counting neighbours needs a
receiver that runs, which this beacon by default does not have. What it has
for nothing is the result of listening before every FLARM and ADS-L frame:
`airtime::Load` keeps a running average of how often the channel was in use,
over the last 48 attempts, some 16 s. A frame holds the channel for some 7 ms
of a slot of 400, its 5 ms and the 2 ms of listening: a FLARM device, with
one frame in each slot, comes to 1.75 % on each frequency, a beacon like this
one, with three slotted frames a second, to about 2.6 %. Taken as 2 % a
sender, that gives an estimate of the neighbours and from it the factor,
`airtime::fanetStretch()`: 1 below 20 %, 2 from there, 3 from 40 %, at most 6. The status field `load` is
that percentage. It is an estimate from other protocols' traffic, not a count
of FANET devices, and nothing of it has been seen in a crowded sky yet.

`lbt`, listening before talk, is on and belongs there: ADS-L requires it
(specification D.3), and without it the 1 % limit applies, which FLARM and
ADS-L alone use up. The switch is under Debug on the settings page, for tests.

### Receiving FLARM and ADS-L

Both have two slots a second on two channels: FLARM 400 to 800 ms on 868.2 and
800 to 1200 ms on 868.4, ADS-L the other way round. Devices that send FANET
as well send FLARM only in the second slot, on 868.4 (Skytraxx 5, Oudie N,
Maxx II, logged in SoftRF-MB issue 13), seen up to 1320 ms. Up to 0.6.0 the
receiver stayed on 868.2 and never heard them (issue 11). It changes frequency
with the slots now, at 400 and 800 ms only. Up to 0.7.0 one of the two was
received at a time, on 868.4 from 790 to 1350 ms for FLARM and from 420 to 800
for ADS-L.
The change takes the radio some 15 ms (estimated, **not measured**), so a
FLARM frame in the first 15 ms or so of either slot is missed.

Tried on a T1000-E with 0.7.0 and its times: two changes a second, all own
frames in their slots, the ground station decodes all three protocols.
Receiving a Skytraxx has not been tried, none was at hand.

Both are received at the same time. A radio looks for one sync word, and
theirs differ, but they begin alike: the 16 bits from the third on, `56 66`,
are the same in both (`proto/fsk_sync.h`). The receiver looks for these alone
and takes in 58 bytes after them. The first 46 bits are the rest of the sync
word and say which of the two it is, up to three wrong bits allowed where the
two differ in 24; the frame behind is moved by six bits, and its checksum has
the last word, as before.

The LR1110 of a T1000-E finds frames by these 16 bits as well as by the whole
sync word, as far as the measurements below can tell. **On the LR2021 of
the X1 this is not verified.** The host tests start from the bits that follow.
Sixteen bits also turn up in noise: about 1.5 times a second
by calculation where the chip does not ask for a preamble first, each costing
5 ms, some 1 % of the listening time. The LR2021 of the X1 is such a case, its
preamble detector has to stay off, see the reports from an X1 above; the
LR1110 of the T1000-E wants 8 bits of preamble. The key `v` of the bench build
prints how many captures were false.

On which frequency is a second question, since in each slot FLARM is on one
and ADS-L on the other. FLARM comes first (`timing::ReceivePlan`):

| Share of the slots | 400 to 800 ms | 800 to 1400 ms |
|---|---|---|
| 75 % | 868.2 MHz | 868.4 MHz |
| 25 % | 868.4 MHz | 868.2 MHz |

The two columns are drawn separately. Of every four slots of one column one is
swapped, at a random place among them, so there are at most six others between
two swapped ones. At random, because a fixed rhythm can fall into step with a
sender's and then never hear it. Both slots give up the same share, because
nothing is assumed about how many FLARM devices send in one of them only.

Simulated, against staying on FLARM's frequencies: share of the seconds in
which a sender is heard, and in brackets how often it is heard within 10 s. In
range are 20 FLARM devices, five beacons with this plan and five with 0.7.0.

| Sender | FLARM's frequencies only | This plan |
|---|---|---|
| FLARM in slot 0 only | 36 % (99) | 27 % (96) |
| FLARM in slot 1 only | 53 % (100) | 40 % (100) |
| FLARM in both slots | 61 % (100) | 50 % (100) |
| ADS-L, GATAS | 42 % (99) | 32 % (98) |
| ADS-L, SoftRF | 4 % (26) | 35 % (100) |
| ADS-L, beacon with 0.7.0 | 0 % (1) | 15 % (81) |
| ADS-L, beacon with this version | 8 % (61) | 17 % (84) |

The simulation takes the shared sync word to work without losses, all signals
to be equally strong, two that overlap to be both lost, and 15 ms without
reception after each change. The simulated numbers have **not been compared with
devices**; what was measured is the shared sync word, with a single sender.

The key `w` of the bench build measures it. The receiver takes turns, 20 s each,
between the shared bits (`shared`), the whole sync word of FLARM (`flarm`) and
that of ADS-L (`adsl`), all with the same receive plan, and prints the sums once
a minute:

```
rxtest shared <s> s, flarm <n> ok <n>, adsl <n> ok <n>, false <n>, mean <dBm> dBm
```

That is the time listened, the frames recognised and those decoded, the
captures that were neither, and the mean signal of the decoded frames. `flarm`
in the first line compares with `flarm` in the second, `adsl` with `adsl` in the
third. It needs a fix and another device that sends. Behind
the line of each frame received with the shared bits stands the second reading
of the signal, see the end of this section.

**First runs**, one sender, a beacon with 0.7.0, frames decoded per second:

| | FLARM shared | FLARM whole | ADS-L shared | ADS-L whole |
|---|---|---|---|---|
| −28 to −60 dBm, 312, 280 and 280 s | 1.50 | 1.46 | 0.22 | 0.25 |
| −74 to −86 dBm, 260, 242 and 200 s | 0.54 | 0.57 | 0.10 | 0.09 |

The times are those of shared, whole FLARM and whole ADS-L. ADS-L rests on 17 to
69 frames each, so smaller differences cannot be ruled out. False captures came
0.15 times a second with the strong signal and 0.25 with the weak one.

**Outdoors**, the same sender and a T1000-E with the bench build as receiver:

| | Short run | Main run |
|---|---|---|
| Distance, power as set | 100 m at most, −5 dBm | about 650 m, 14 dBm |
| Path | in sight, receiver in the hand | through the crown of a bare tree near the sender; sender in a bush 2 m, receiver on a wall 1.5 m above the ground |
| Duration, median signal | 6 min, −83 dBm | 20 min, −92 dBm |

Frames recognised / decoded, in about the same time each:

| | FLARM shared | FLARM whole | ADS-L shared | ADS-L whole |
|---|---|---|---|---|
| Short run | 110 / 59 | 101 / 65 | 13 / 6 | 25 / 18 |
| Main run | 406 / 179 | 349 / 162 | 73 / 37 | 65 / 32 |

In the main run the shared bits were no worse than the whole sync words. For
FLARM a loss of more than about 15 % is unlikely by these numbers; ADS-L has too
few frames to say it as closely. False captures came 0.26 times a second.

**The signal of ADS-L.** The capture is as long as a FLARM frame, and behind an
ADS-L frame it ends in noise. The chip's reading for the whole frame then is
that of the noise: −92 dBm for a sender that had −58 with the whole sync word,
from the same place. So for ADS-L the reading at the sync word is taken.
Outdoors it agreed with the reading for FLARM from the same sender: medians of
−83 dBm for both in the short run and −92 for both in the main run, where the
old reading for ADS-L was −96 and −105. On an X1 it has not been tried.

This beacon sends FLARM in both slots since 0.6.2, see [Timing and channels](#timing-and-channels).

### Counting the neighbours

The load is an estimate from other protocols. The number FANET means is the
FANET devices in range, and counting them takes a receiver. One that runs all
the time costs, going by the data sheet, 6 to 8 mA beside the 23 or so the
beacon draws, a quarter of the battery; **not measured on the device.** So the
listening is matched to what it finds (`neighbours.h`, setting `autoRx`, on):

| Level | When | Listening | Battery, estimated |
|---|---|---|---|
| 1 sniff | always while FANET is sent at its full rate | 10 s every 2 min | 2 % |
| 2 watch | 3 devices in one window, or a load of 20 % | 15 s every minute | 7 % |
| 3 full | 6 in one window, or 8 in the table | all the time between the frames | 25 % |

Up at once, also in the middle of a window. Down from full after five minutes
with fewer than 5 in the table, from watch after five quiet windows. Lying
still or with FANET off there is no listening. Every neighbour sends at least
every 5 to 10 s, which is why 10 s tell nobody from somebody. The table keeps
64 addresses for 250 s, as FANET's own implementation does; whoever sent a
frame counts, whatever the frame says.

From the count follow the interval, `(neighbours / 10 + 1)` times the one set,
at most 6 times, or what the load asks for if that is more; and the coding
rate, 4/8 among fewer than 8 and 4/5 from there, as the specification has it.
Before the first window is through the count is unknown and the frame goes
out at 4/5. With the pilot's own receiving switched on for FANET the table is
fed from that; with it on for FLARM or ADS-L the radio is taken and only the
load is left.

The status has `lvl`, and `nb` once the count is known. Every FANET frame
heard is printed on the USB port (`fanet heard BD:C58D type 4, -21 dBm`).

Tried on a T1000-E over 25 minutes, with a FANET weather station beside it and
further devices pretended on the device itself (key `n` of the bench build):

| In range | Level | FANET position every | Coding rate |
|---|---|---|---|
| the station alone | 1 | 5 s | 4/8 |
| 4 devices | 2, in the next window | 5 s | 4/8 |
| 25 devices | 3, within 2 s of the next window | 15 s | 4/5 |
| all gone again | 2 after 9 min, 1 after another 4 | 5 s once the table ran out | 4/8 |

The station was heard and counted, at level 3 in most of its frames but not in
all: while the beacon sends its own slotted frames, for some 250 ms of each
second, it is deaf to FANET. A device that sends every 39 s, as a weather
station does, is usually missed by a window of 10 s; for aircraft, which send
at least every 10 s, that is different. **A real crowd has not been tried.**

With FLARM in both slots and ADS-L once a second everything fits, counted
over both frequencies together, which is stricter than the 100 s an hour per
200 kHz the standard allows. FANET leaves two seconds' worth of FLARM and
ADS-L in the account, `Radio::setAccess()`: two FLARM frames and one ADS-L
frame a second. 0.6.2 counted ADS-L twice there, and its notes said FANET
would give way to one every 5.2 s; both came from the wrong belief that
ADS-L went out twice a second (issue 14).

The status field `skip` counts the frames the account held back, and the page
says so beside the counters while it is going up.

Lying still, every protocol drops to one frame in ten seconds, FLARM to one
in each slot, which fits either way.

### Listening

Before each frame the radio is switched to receive on that frequency, with the
modem set for the protocol, and the received level is sampled eight times over
two milliseconds (`Radio::channelClear()`). If the loudest sample is at or
above −85 dBm the channel counts as busy, and the frame is tried again after a
random 5 to 25 ms, still inside its window; past the window's deadline it is
dropped for that second. The 100 ms pause per frequency is handled the same
way. ADS-L asks for longer pauses, 15 to 250 ms on its main channels and 10 to
50 ms on the low data rate one, and gets them.

The standard measures the threshold at the antenna: 15 dB above the
sensitivity it requires, −79 dBm for 200 kHz and −78 dBm for 250 kHz of
channel, assuming an antenna with no gain over a dipole. This one has less,
which would allow a higher figure at the chip. −85 dBm stays clear of that and
far above the noise floor.

The sampling is two milliseconds, but measured from outside the step takes
10 ms after a change of modem and 4 ms without one: the receiver has to start,
and each reading of the level is a transfer on the bus. With one to four
frames a second that is a few tenths of a milliamp on average.

The pause per frequency interacts with the windows. FANET and FLARM share
868.2 MHz, and a long FANET frame late in its window can push FLARM towards the
end of its own. FLARM then goes out later in the slot, or not at all in that
second.

### Transmit power

The band allows 25 mW e.r.p., about 14 dBm, which is the default. The setting
goes up to the chip's 22 dBm, and the firmware does not cap it: the antenna in
the case is small, and what it radiates is left to the user's judgement.

ADS-L LDR ignores the setting and always uses 22 dBm. Its band allows 27 dBm
e.r.p., and the spec names 20 to 27 dBm as the nominal power of the channel.

## Radio formats

### FANET

FANET is openly documented by its author:
<https://github.com/3s1d/fanet-stm32/blob/master/Src/fanet/radio/protocol.txt>

The implementation follows that document. Parameters for the European band:

```
868.2 MHz, 250 kHz bandwidth, SF7, coding rate 4/8 among fewer than 8 known neighbours and 4/5 otherwise, sync word 0xF1, preamble 12
coordinates: latitude × 93206, longitude × 46603, 24 bit little endian
header: type:6 | forward:1 | extended:1, vendor:8, address:16
altitude 11 bit metres with a 4× scale bit, speed in 0.5 km/h with a 5× scale
bit, climb in 0.1 m/s with a 5× scale bit, heading as 360/256 degrees
```

### FLARM legacy

FLARM is a proprietary air interface without a public specification. The field
layouts, scaling rules, key derivation and checksum parameters used here are
protocol facts taken from reverse-engineering notes circulated publicly without
any author, copyright or licence statement.

Physical layer: 2-FSK, 100 kbit/s, 50 kHz deviation, Gaussian shaping BT 0.5,
sync word `55 99 A5 A9 55 66 65 96`, preamble 8, fixed frame length.

Frame construction: a 24 byte payload, checksum appended, then the whole thing
Manchester encoded to 52 bytes.

Several details in this implementation differ from what the available
descriptions imply. Each was established by comparing transmitted frames against
recordings from a receiving ground station, and each is documented at the point
in the code where it matters and covered by a host test:

| | | Where |
|---|---|---|
| Framing | Fixed length is mandatory. In variable length mode the radio prepends a length byte and shifts the whole frame: measurable on a spectrum analyser, accepted by no receiver | `radio.cpp` |
| Manchester | 1 → 01, 0 → 10. The other way round, the receiver synchronises and decodes the exact bitwise complement of every byte | `proto/bits.h` |
| Payload | Not inverted. Inverting it and using the wrong Manchester polarity cancel out, which is how both mistakes survive together | `proto/flarm.cpp` |
| Checksum | CRC-16 with seed `0x051E`, not `0xFFFF`. Found by trying all 65536 seeds against three frames a receiver had accepted | `proto/flarm.cpp` |
| Altitude | Above the WGS84 ellipsoid, not above sea level; the difference (45 to 50 m around the Alps) comes from the receiver's GGA sentence. The same holds for ADS-L. FANET and everything shown to the pilot are above sea level | `main.cpp` |
| Flight state | Taken from the flight detector, as for the other protocols. From the ground speed alone, a glider soaring into wind counts as parked, and receivers may hide parked aircraft | `main.cpp` |
| Time | The timestamp keys the cipher and has to be exact UTC. `mktime()` reads its input as local time and is wrong everywhere outside UTC | `main.cpp` |

The two frame formats differ substantially:

| | V6 | V7 |
|---|---|---|
| Header type | 0 | 2 |
| Coordinates | `>> 7` | `/ 52`, longitude divisor varies with latitude |
| Altitude, speed, climb | linear with scale bits | pseudo floating point |
| Encryption | XXTEA over words 1–5 | XOR with a derived key, then XXTEA over words 2–5 |
| Parity | dedicated bit | none |

The checksum covers the encrypted frame, so it says nothing about whether the
key was right, and the constant fields of V7 are not encrypted. The V7 key also
changes little from one 16 second block to the next: decrypted with the
neighbouring one, about one frame in five lands within 100 km, often with the
right latitude and altitude. A decoded frame therefore has to pass checks on
its encrypted fields: parity and ten zero bits for V6, the time bits and the
last byte for V7. That the last byte is always zero is an observation (other
receivers rely on it too), not a documented fact. The receiver tries two seconds either
side of its own clock. The decoder is tested against recorded frames of another
sender, because a round trip through one's own encoder cannot find a cipher
that is wrong on both sides.

Key mixing uses XXTEA by Needham and Wheeler, whose reference implementation is
in the public domain.

### ADS-L

ADS-L is EASA's conspicuity protocol for light aircraft and air sports,
published as ADS-L 4 SRD-860 (ED Decision 2022/024/R). This implementation
follows Issue 2 and transmits protocol version 0, the Issue 1 encoding, since
nothing it sends needs a field Issue 2 added (spec E.1.1: the lowest version
that encodes the payload).

Physical layer: 2-GFSK, 100 kchip/s, 50 kHz deviation, BT 0.5. The radio's
sync word `55 99 95 A6 9A 65 A9 6A` is the end of the preamble (`01` repeated,
then `1001 1001`), the Manchester-coded sync word `72 4B` and the
Manchester-coded length byte `18`, so the radio needs no variable length
handling. Manchester encoding is 1 -> 01. Frames alternate between 868.2 and
868.4 MHz (C.2.5).

Frame: version byte (protocol version, signature flag, key index, parity type),
20 byte body, CRC-24 (`0xFFFA0480`, E.3.1, single bit errors repaired by
syndrome on reception). The body is scrambled with XXTEA, key index 0, 6
rounds (E.2). The traffic payload:

```
type 0x02, sender address (6 bit table, 24 bit address), relay flag
timestamp: quarter seconds since the hour, modulo 60, of the position's fix
flight state 1 ground / 2 airborne, category (G.1.3), emergency 1
latitude x 93206, longitude x 46603, 24 bit each
ground speed 0.25 m/s, altitude above the ellipsoid + 320 m, climb 0.125 m/s,
all in the exponential encoding of G.1.6; track 360/512 degrees
quality: SIL, SDA, NIC 0 (uncertified, no protection level); horizontal
accuracy from HDOP; vertical and velocity accuracy 0 (unknown)
```

Rules that shape the transmit side:

| | | |
|---|---|---|
| G.1.16 | A position may be at most 500 ms old when it goes out | the receiver reports four times a second (`$PAIR050,250`), and a frame is only built from a fix younger than that. A receiver that keeps reporting once a second is reported as `gHz` 1, and frames then go out anyway, too old |
| G.1.16 | On the ground once every 10 seconds | while walking as well; Force air lifts it |
| G.1.17 | Uncertified devices report their accuracy rather than all zeros | HFOM = 2 x HDOP x 6 m (G.1.14) |
| C.5 | Traffic goes out in the Direct slot, 450 to 1000 ms | C.5 is written for the HDR channel; on 868.2 and 868.4 the beacon keeps to it by choice. With the receivers' slot convention (868.4 in 400-800 ms, 868.2 in 800-1200 ms), the frame after 800 ms is on the air before 1000 ms |
| C.2 | Backoff after a busy channel 15 to 250 ms | ADS-L only; a frame whose backoff runs past its window is dropped for that second |
| G.1.7-9 | The all-ones code of a field means "not available" | the largest values encode one below it (236 m/s, 61104 m, -118 m/s) |

The receiver drops frames without a fix (`0x800000`) and with a protocol
version above Issue 2, and leaves altitude, speed or climb out of `$PFLAA`
when the sender marked them unavailable. The Issue 2 categories 14 to 17 are
mapped.

#### O-band low data rate channel

The same 24 byte frame, sent once more on 869.525 MHz (`ldr`, off by default).
Only the physical layer and the wrapping differ (C.3, D.1.2):

| | Main channels | LDR |
|---|---|---|
| Frequency | 868.2 and 868.4 MHz in turn | 869.525 MHz |
| Modulation | 2-GFSK, 100 kchip/s, ±50 kHz, BT 0.5 | 2-GFSK, 38.4 kbit/s, ±12.5 kHz, BT 1.0 |
| Line coding | Manchester | none |
| Preamble | `01` at least five times, then `1001 1001` | `10` forty times |
| Sync word | `72 4B`, Manchester coded | `B4 2B` |
| Packet | length byte, frame | `00 00 00 00 18 71`, frame, CRC-8 |
| Power | as set, 14 dBm by default | 22 dBm |
| Backoff | 15 to 250 ms | 10 to 50 ms |

The channel and its wrapping come from PilotAware; the spec says as much
(C.1, D.1.2: "for compatibility with legacy hardware"). Read against that
format, the header is four address bytes, the length of the frame, and the
starting value of the CRC-8 (polynomial `0x07`, start `0x71`).

Three things the spec leaves open, and how they are settled here:

- **What the CRC-8 covers.** The routine is printed without saying what it runs
  over. Here it is the frame alone: the header ends in the starting value,
  which makes no sense as part of the sum, and the OGN tracker firmware by one
  of the spec's authors (`Radio_TxLDR()` in `ogn-radio.cpp`) does the same.
- **When to send.** There is no slot for this channel, see
  [Timing and channels](#timing-and-channels).
- **How often.** Nothing channel specific, so the rules of the traffic payload
  apply as on the main channels: every second in flight, every ten seconds on
  the ground, and only from a position no older than 500 ms.

The radio sends 32 bits of preamble itself and gets the other 48, `AA` six
times, as the start of its eight byte sync word, followed by `B4 2B`. The data
sheets do not say which of the two alternating patterns each chip uses for its
own preamble, and this way the bits right before the sync word are the spec's
either way.

Issue 1 of the spec describes this channel with other parameters and Issue 2
tells implementers not to use them.

Who listens there: PilotAware writes that it moved its devices and its ground
stations, in the United Kingdom and on the continent, to ADS-L in the O-band
in December 2025
([announcement](https://www.pilotaware.com/post/ads-l-4-srd860-issue-2-and-the-future-of-european-electronic-conspicuity)),
and FLARM lists ADS-L on 869 MHz for its SkyLens ground receivers. The OGN
tracker firmware sends and receives the channel. None of them has been tried
against this beacon, and the beacon does not receive the channel itself.

Not implemented: the Status payload (G.2), the O-band high data rate channel,
signatures, forcing a frame through a channel held busy for 3 s (D.3,
optional). Hang
gliders go out as category 7, shared with paragliders: their own category, 16,
would need protocol version 1, which Issue 1 receivers cannot read.

---

## Known limitations

- FLARM and ADS-L leave the device at the right time, which is measured, but
  reception by a receiver that hops with the slots is not yet confirmed, see
  [Feature status](#feature-status).
- The threshold for listening before each frame has not been checked against
  a calibrated signal.
- Without `lbt`, FLARM and ADS-L together need more than the 1 % allows:
  about a third of their frames is lost, and FANET hardly goes out, see
  [Who gives way](#who-gives-way). The switch is under Debug for that reason.
- The configuration link is not encrypted, see
  [Who may configure](#who-may-configure).
- The configuration page has only been used with a Chromium browser on Windows.
- There is no firmware update over Bluetooth, see
  [Bootloader](#no-update-over-bluetooth).
- LFCLK runs on the internal RC oscillator. Whether a 32.768 kHz crystal is
  fitted was never established; RC is the safe choice but costs current.
- The current while switched off has not been measured, see [Power](#power).
- The latency of the GNSS report, which the transmit slots are timed from, is
  measured on a single T1000-E. Other units and receiver firmware may differ;
  the windows allow for 35 ms.
- Listening and setting the modem up take 19 ms per FSK frame, most of it bus
  transfers. Nothing depends on it being shorter, but it is time the radio is
  not receiving.
- ADS-L LDR has not been received by anything yet, and the beacon cannot
  receive it itself.
- The pulse per second of the X1 is unverified: the pin, the command that
  configures it, and the interrupt have not run on a device. A pulse that
  does not check out is ignored, so the worst case is the T1000-E's timing.
- Reception is on one frequency at a time. FLARM and ADS-L frames on the other
  one are missed, and those on the low data rate channel always.
- The ADS-L slot swap, the windows that go with it and the mixed reception
  are simulated and host tested only. That GATAS and XC Tracer hear the
  swapped frames is still to be shown.
- The motion threshold for the auto-off is set conservatively and has not been
  validated in flight.
- The I²C device at `0x7E` is unidentified.
- Turn rate is not derived and is transmitted as zero in FLARM V7.
- FANET cannot be received together with FLARM and ADS-L, which is a property of
  having one radio rather than a software limitation.
- Receiving FLARM and ADS-L with the 16 bits their sync words share has been
  measured on one T1000-E with one sender, down to about −92 dBm. Several
  senders and the X1 are still to be tried.
- The MeshTracker X1 support has not been seen running. The first try on a
  device failed on the board detection, see
  [Telling the boards apart](#telling-the-boards-apart); whether the fix is
  all it needs is open. The pins come from a third-party board definition.
- On the T1000-E the vario follows the GNSS climb, several seconds late.
- The vario pitches have not been tuned on the piezo, and the sink alarm has
  not been heard in flight.
- The magnetometer is not calibrated; the heading in `$PCPROBE` is only as good
  as the board's magnetic environment allows.
- The I2C driver of the core waits for the end of a transfer without a limit.
  `i2c::busFree()` refuses to start one while a line is held low, which covers
  a part that hangs the bus for good; one that lets go and then stops in the
  middle of a later transfer still stalls the device until the watchdog.
- Backlog: the clock inside the sensor fusion is a 32 bit float that stops
  advancing after about three days without a restart (only with an IMU).
  UltraBeep has the same; to be fixed there and taken over.
- Backlog: positions on both sides of the date line, 180 degrees east and
  west, are not brought together, in the GNSS filter, in the relative
  positions for `$PFLAA`, and in the FLARM decoder. No concern in Europe.
- Planned: ADS-B reception on the MeshTracker X1, as a fourth protocol to
  receive. The LR2021 can demodulate 1090 MHz in its OOK mode, outside the
  frequency range its data sheet specifies, through an antenna tuned for
  868 MHz; it would listen between our own transmissions. To be measured on a
  device before anything is built on it.
- Planned: recording the flight into the external flash (8 MB on both
  boards), for download over Bluetooth as IGC.
- FANET weather wind and gust scaling follows the published convention of a
  seven bit value in 0.2 km/h with a five times scale bit; it has not been
  checked against a station of every make.

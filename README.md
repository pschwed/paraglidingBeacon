# Breezedude Beacon

A position beacon for free flight on the **Seeed SenseCAP T1000-E** and the
**Seeed MeshTracker X1**. It transmits FANET, FLARM and ADS-L, feeds your
navigation app over Bluetooth, on the X1 with barometer data for its vario,
and is set up from a web page in your browser.

One firmware file serves both devices. The MeshTracker X1 is a target in its
own right, as a sensor box for your flight app, and so is its version with a
motion sensor, announced for spring 2027. The X1 runs and is tested on the
bench; it has not been flown yet. The version with motion sensor is written
from the data sheets and not yet tested.

It is firmware for the European 868 MHz band, and a hobby project: see
[Before you fly with it](#before-you-fly-with-it).

[Quick start](#quick-start) ·
[Which device](#which-device) ·
[Installing](#installing-the-firmware) ·
[Using it](#using-it) ·
[Settings](#settings) ·
[Protocols](#which-protocols-to-switch-on) ·
[Checking it](#checking-that-it-works) ·
[Address](#your-address) ·
[Navigation app](#connecting-a-navigation-app) ·
[Receiving](#receiving-other-aircraft) ·
[Problems](#questions-and-problems)

---

## Quick start

1. **Get a device**, see [Which device](#which-device).
2. **Install the firmware**: put the device into update mode and copy
   `firmware.uf2` from the
   [releases](https://github.com/Breezedude/paraglidingBeacon/releases) onto
   the drive it shows. [Step by step](#installing-the-firmware).
3. **Switch it on**: press the button briefly, release, press again and hold
   for half a second. Outdoors it finds its position, the first time after a
   few minutes and later within seconds, and says so with two rising tones.
4. **Set it up** at [beacon.breezedude.de](https://beacon.breezedude.de/) in
   Chrome or Edge: your name, your aircraft, and
   [which protocols to transmit](#which-protocols-to-switch-on).
5. **Check once that others see you**:
   [Checking that it works](#checking-that-it-works).

Out of the box it transmits FANET only, as a paraglider, named `Beacon-` plus
four characters.

---

## What it does

- **Knows whether you are walking or flying**, and says so in what it
  transmits. Soaring into wind without ground speed still counts as flying.
- **Sends your position on three protocols at once**, from one radio. Which of
  them you need: [Which protocols to switch on](#which-protocols-to-switch-on).
- **Is configured from your browser.** Nothing to install.
- **Can listen as well** and pass other aircraft and weather stations to your
  navigation app.
- **Feeds the vario of your flight app.** On the X1, pressure and climb go to
  XCTrack and other flight apps as an external sensor; that is its main use
  there. The buzzer can beep with your climb as well, as a backup vario. See
  [Which device](#which-device).
- **Looks after the battery.** It switches itself off after a set time without
  movement, and before the battery runs empty. How long a charge lasts has not
  been measured yet; more than 30 hours of operation are expected.
- **Tells you what it is doing** through the LED and short melodies.

---

## Which device

| Device | State | Install with |
|---|---|---|
| **SenseCAP T1000-E for Meshtastic** | the device this firmware is developed and flown on | `firmware.uf2` |
| SenseCAP T1000-E for MeshCore | same hardware, not tested | `firmware.uf2`, if `INFO_UF2.TXT` on the update drive names SoftDevice S140 7.3.0 |
| SenseCAP T1000-E for LoRaWAN | **not supported.** Same hardware, but Seeed's own bootloader: a long press when switching on starts its update mode, and the settings page cannot. Seeed warns against other firmware on it | — |
| **Seeed MeshTracker X1** | runs on a device here, all protocols sent and received; not flown yet | `firmware.uf2` |
| Seeed MeshTracker X1 with motion sensor (IMU) | announced for spring 2027; its motion sensor and magnetometer are supported in the code, written from the data sheets | `firmware.uf2` |

What the devices differ in:

| | T1000-E | X1 | X1 with IMU |
|---|---|---|---|
| **Climb comes from** | the satellite altitude | the barometer | barometer and motion sensor, fused |
| **Vario reacts after** | several seconds | about 0.4 s | about 0.2 s |
| **Vario for flight apps** | — | pressure and climb | pressure and climb; attitude, experimental |
| **Transmit timing** | estimated, measured to be within a few ms | from the satellite receiver's time pulse | the same |

The X1 is the one to take for the vario. The fusion of barometer and motion
sensor is the one from [UltraBeep](https://github.com/Breezedude/UltraBeep);
without a motion sensor the X1 runs on the barometer alone. On the T1000-E the
climb comes from the satellite altitude alone, which is slow. Whether that is
of any use as a vario has not been tried in flight, and the function may be
taken out of the T1000-E again.

---

## Installing the firmware

The firmware is a `.uf2` file from the
[releases](https://github.com/Breezedude/paraglidingBeacon/releases), installed
by drag and drop.

| File | When |
|---|---|
| `firmware.uf2` | A device as delivered, or one that has only run Meshtastic. Also for every update |
| `firmware-full.uf2` | A device on which other firmware has replaced the Bluetooth stack, for example after SoftRF |

1. **Hold the button down** and plug the device into USB. Keep holding, unplug,
   and plug it in again **within about half a second**. On the T1000-E, flick
   the magnetic connector sideways and let it snap back; on the X1, pull the
   USB-C plug and push it back in. The device appears as a USB drive.
2. Copy the `.uf2` file onto that drive.
3. The device restarts by itself and the drive disappears. If it was switched
   off before, switch it on as usual.

Good to know:

- **No drive?** Try the double connection again and hold the button a little
  longer.
- **The drive does not take the file?** A device whose bootloader was replaced,
  for Bluetooth updates of Meshtastic for one, may refuse it. Put the original
  bootloader back as Seeed describes for the
  [T1000-E](https://wiki.seeedstudio.com/sensecap_t1000_e/), then install as
  above.
- **Not sure which file?** Open `INFO_UF2.TXT` on the drive. `SoftDevice: S140
  7.3.0` means `firmware.uf2`; anything else means `firmware-full.uf2`.
- **The bootloader stays as it is.** Unlike some other firmware, this one needs
  no older bootloader. Neither file touches it, so a copy that goes wrong can
  simply be repeated.
- **Going back:** Meshtastic installs the same way as before, by copying its
  file onto the drive.
- The first start clears the settings earlier firmware stored on the device.
- The settings page can put the device into update mode as well. Done by
  accident without a cable, it starts normally again after three seconds.

---

## Using it

| Situation | Button | LED | Sound |
|---|---|---|---|
| **Turn on** | Press briefly, release, then press again and hold about half a second | Green fades up, red flashes alongside | Short tone, then a rising three-tone melody |
| **Searching for satellites** | — | Amber, red blinking out twice a second | — |
| **Satellite count** | — | Short dark gaps in the amber, one per satellite found | — |
| **Position acquired** | — | Amber stops | Two rising tones |
| **Position lost** | — | Amber returns | Two falling tones, after ten seconds |
| **Settings page asking for access** | Press briefly to allow | Alternating green and red | Two-tone question; a click as you press, then a rising confirmation |
| **Transmitting** | — | Short green flash for each transmission | — |
| **Settings page connected** (X1) | — | Short blue blink once a second, between the green ones | — |
| **Lying still** | — | Very short green blink once a second | — |
| **Check status** | Press briefly | — | Single beep, a moment after you release |
| **Vario tones on / off** | Press twice quickly | — | Three rising tones (on) or falling tones (off) |
| **Turn off** | Hold three seconds, then release | Green fades down, red flashes alongside | Falling three-tone melody |
| **Auto-off after no movement** | — | Green fades down, red flashes | Falling melody |
| **Battery too empty to start** | — | Stays dark | Low double tone |
| **Battery empty, shutting down** | — | Green fades down | Sad, drooping melody |
| **Cable plugged in while off** | — | Stays dark | Two short rising tones |
| **Cable pulled out while off** | — | Stays dark | Two short falling tones |

In short: **amber means waiting, green flashes mean working.**

- **Two presses to turn on**, so it cannot switch itself on in a rucksack.
- **It turns off when you let go**, after the falling melody.
- **Charging changes nothing:** off stays off, on stays on.
- **It only transmits with a live position.** Sending the last known one would
  put you somewhere you are not.
- **Lying still**, it drops to one position every ten seconds after about
  fifteen seconds; any movement brings the full rate back.
- **After half an hour without movement it switches itself off.** The time is
  adjustable. An X1 without motion sensor goes by its barometer and the
  satellite speed, which may miss slow, level movement.
- **The settings page has to be allowed once** with a press on the button,
  within ten seconds; a low double tone says that the time is up. A browser
  you allowed connects without asking from then on.
- **The X1 can vibrate** with switching on and off and when a press was
  taken: switch **Vibration** on in the settings page.
- **Vario tones only sound in flight**, and for a minute after switching them
  on, so that you can try them by raising the device.

---

## Settings

The settings are a web page:
**[beacon.breezedude.de](https://beacon.breezedude.de/)**, in **Chrome or
Edge** on a computer or an Android phone. Firefox, Safari and all browsers on
an iPhone or iPad lack the Web Bluetooth it needs. Press **Connect beacon** and
pick `BreezedudeBeacon-` with your four characters. The page is in English or
German.

- **Name** — what other pilots see
- **Aircraft** — paraglider, hang glider, glider and so on
- **Transmit** — a switch for each protocol, see
  [Which protocols to switch on](#which-protocols-to-switch-on). **Online
  visibility** says whether tracking sites may show you; it is part of the
  FANET signal
- **FANET position every**, **Send FANET name every** — how often FANET sends,
  5 s at the least. FLARM always sends twice a second, once in each slot,
  ADS-L once a second, switching frequency with every frame
- **Identifiers** — normally nothing to change, see
  [Your address](#your-address)
- **GPS standby** — keeps the receiver's clock alive while the device is off,
  for a position within seconds at the next start; costs a little battery
- **Sounds** — the volume, down to off
- **Auto-off without movement** — 30 minutes by default
- **Enable reception** — off by default, see
  [Receiving other aircraft](#receiving-other-aircraft)

Changes take effect as you make them; there is nothing to confirm. The page
also shows satellites, position, battery, and a counter per protocol that goes
up with every transmission.

---

## Which protocols to switch on

Each switch is a radio signal of its own on a band everybody in the air
shares. The rule: **switch on what somebody around you can receive.**

| Protocol | Who receives it | Worth knowing |
|---|---|---|
| **FANET** | Paragliders and hang gliders with a FANET instrument, FANET and OGN ground stations, and through them the live-tracking sites | The only one that carries your name. On by default |
| **FLARM** | Gliders, tow planes, helicopters and many light aircraft, and OGN ground stations | What makes powered and glider traffic see you. Not made or approved by FLARM |
| **ADS-L** | OGN ground stations and a growing number of new instruments | The coming European standard. Few aircraft receive it yet |
| **ADS-L LDR** | Receivers of ADS-L's other channel on 869.5 MHz, to which PilotAware, common in the United Kingdom, has moved | The same data once more at full power. New, not yet tried against any receiver |

| You fly | Switch on |
|---|---|
| A paraglider or hang glider, mostly among others like you | **FANET** |
| Where gliders, helicopters or light aircraft fly too, which is most of the Alps | **FANET and FLARM** |
| And you want to be on the coming standard | add **ADS-L** |
| In the United Kingdom, or wherever PilotAware is in use | add **ADS-L LDR** |

If in doubt: **FANET and FLARM**.

- **More protocols cost room on the band**, which matters when a hundred pilots
  at one launch all send everything, and a little battery. ADS-L LDR takes the
  most.
- **Airtime is limited by law**, and all three protocols fit into it. The
  beacon listens before every frame and waits while somebody else is sending.
- **In a busy sky FANET slows down by itself**, as its specification asks: the
  position goes out every 5 s among few, and less often the more aircraft the
  beacon hears around it. For that it listens for a few seconds every two
  minutes, and more only in a crowd, so that the battery is not spent on an
  empty sky. FLARM and ADS-L stay at full rate in flight.
- **All protocols use the same address**, so you are one aircraft everywhere.

---

## Checking that it works

Once after installing, and after an update.

1. **The beacon.** After the two rising tones it has a position, and the green
   LED flashes with every transmission. Without a position it stays silent on
   purpose.
2. **The counters.** On the settings page, each protocol under **Sending**
   shows a number that goes up.
3. **Make it look like flying.** On the ground the beacon says so, and many
   instruments and sites hide such traffic. For testing, click **Enable debug**
   at the very bottom of the settings page and switch on **Force air**. It
   lasts until you switch it off or switch the beacon off.
4. **Look for yourself**, on a second instrument that receives FANET or FLARM,
   a few metres away, or on a site with Open Glider Network traffic such as
   [live.glidernet.org](https://live.glidernet.org/). Online needs a ground
   station in range and, for FANET, **Online visibility** switched on.

Seen on the instrument but not online usually means no ground station in
range.

---

## Your address

Every protocol identifies you by an address of six hexadecimal digits, such as
`BD0B58`.

**Your beacon has one from the first start.** `BD` plus four digits worked out
from the serial number of its chip: random for practical purposes, different
from one beacon to the next, and the same after every update. All protocols
use it. It is shown under **Identifiers**, and its last four digits are in the
Bluetooth name.

**Random is not unique.** Among a hundred beacons, the chance that two share a
number is about one in fourteen. It matters only when both are in range of the
same receiver, or both owners want to register.

**Register it** at [ddb.glidernet.org](https://ddb.glidernet.org/) to be shown
by name on tracking sites: device address type **OGN**, device ID your six
digits. There you also choose whether you are shown by name, anonymously or
not at all. A registration runs for a year. Without one you are still received,
under a random label that changes daily.

**Change it** only if the database says the address is already registered, if
you know of another beacon with the same number, or if your aircraft has an
ICAO address that ADS-L should carry. Under **Identifiers**:

| Field | What to enter |
|---|---|
| **FANET** and **FLARM**, manufacturer · device | leave `BD`; the same new device number in both, picked at random |
| **ADS-L** | leave `0`: it then follows the FLARM field |
| **ADS-L address type** | leave **OGN**; **ICAO** only together with the address an authority assigned to your aircraft |

Then register the new address; the Bluetooth name follows at the next restart.
**Restore** next to the default address puts the original back in all fields.

**What is allowed.** The first two digits say who made a device, and other
makers' devices number themselves inside their own. So the page and the beacon
take only `BD`, and `FC` or `FD`, which are set aside for devices without a
maker's part; the last four digits may be `0001` to `FFFE`. For tests against
other devices, **Allow all addresses** in the debug section lifts the rule on
the first two digits. You then transmit under somebody else's address, so it is
for the bench, not for flying. A beacon that already carried such an address
when it was updated has the switch on.

**Two devices with one address** look like one aircraft jumping between two
places. One of them has to change its number.

---

## Connecting a navigation app

The beacon sends its position as NMEA over Bluetooth LE, on the serial service
most flight apps know as Nordic UART. In the app, choose `BreezedudeBeacon-…`
as the Bluetooth LE GPS or FLARM device. No pairing and no button press are
needed, and the app and the settings page can be connected at the same time.

On the X1 the vario follows as well: pressure and climb ten times a second
(`$LK8EX1`), which XCTrack, XCSoar and other flight apps pick up on their own
as an external vario. With the motion sensor the attitude is sent too
(`$PCPROBE`); what apps do with that is not settled, so it is experimental.

Anyone within Bluetooth range can read your position this way. The beacon
broadcasts the same position by radio on purpose.

---

## Receiving other aircraft

With **Enable reception** on, the beacon passes what it hears to your
navigation app as standard traffic sentences; with FANET, weather stations
too. The settings page lists it under **Received stations**.

- **FLARM and ADS-L together, or FANET.** The device has one radio. It listens
  on one of the two FLARM and ADS-L frequencies at a time, mostly on FLARM's,
  so ADS-L aircraft show up less regularly.
- **It costs battery**, more than anything else the beacon does.
- **It does not warn you.** It forwards what it hears and leaves the judgement
  to your app. Treat what you see as incomplete, always.

---

## Before you fly with it

- **Europe only.** The frequencies are those of the European 868 MHz band.
- **Transmit power is your responsibility.** The band allows 25 mW, about
  14 dBm, which is the default. The setting goes higher. ADS-L LDR is in a band
  that allows 500 mW and always uses the radio's full 22 dBm.
- **Not certified, and not a safety device.** It does not replace looking out,
  and nobody guarantees that another aircraft receives you. FLARM and ADS-L are
  still experimental here, and ADS-L LDR has not been checked against a
  receiver at all.
- **Independent.** Not affiliated with or endorsed by Seeed Studio, FLARM
  Technology or the Open Glider Network.
- **Third-party software** is listed in [LICENSE.txt](LICENSE.txt).
  `firmware-full.uf2` contains the SoftDevice S140 7.3.0 by Nordic
  Semiconductor, unchanged, under
  [Nordic's licence](licenses/nordic-softdevice.txt).

---

## Questions and problems

Ask in the [issues](https://github.com/Breezedude/paraglidingBeacon/issues).
A report is easier to act on with the firmware version and device (bottom of
the settings page), the protocol and the instrument or site that did not show
you, and whether the counters under **Sending** went up.

Build instructions, the Bluetooth protocol and the radio formats are in
[DEVELOPMENT.md](DEVELOPMENT.md).

---

## Licence

Free for non-commercial use under
[CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/). Commercial use
needs a separate agreement; see [LICENSE.txt](LICENSE.txt).

This is a hobby project, published in the hope that it is useful.

If you like this project

<a href='https://ko-fi.com/P5P41RYRWK' target='_blank'><img height='36' style='border:0px;height:36px;' src='https://storage.ko-fi.com/cdn/kofi5.png?v=6' border='0' alt='Buy Me a Coffee at ko-fi.com' /></a>

# RS41-NFW Operation manual

This manual describes how an RS41-NFW sonde behaves and how each feature works.

> [!TIP]
> It is very hard to maintain such a large document all by myself. I do not guarantee that today while You are reading it all guides mentioned here are up-to-date. Instead - **for most recent information, refer to the [Firmware Builder at nfw.flada.ovh](https://nfw.flada.ovh)** - a web-based firmware builder with browser-flashing of the RS41 sondes. All options have long descriptions and you can be assured that the descriptions and manuals there are up-to-date. Thanks!

> [!NOTE]
> **Where the settings live:** all user options are in a single file, [`CONFIG.h`](../rs41-nfw_sonde-firmware/CONFIG.h), grouped into clearly numbered sections with a short comment on every line. You do **not** edit the main `.ino`. The easiest way to set everything is the **[NFW Sounding Software](../README.md#rs41-nfw-sounding-software)** ([nfw.flada.ovh](https://nfw.flada.ovh)), which shows the same options as a guided form and compiles the firmware for you. The per-line comments in `CONFIG.h` are always the authoritative reference; this manual explains the *why* and the *how it behaves*. On RSM4x4 / RSM4x5 the settings can also be [changed in the sonde](#settings-kept-in-the-sonde-rsm4x4--rsm4x5), over the cable.

* [Firmware configuration overview](#firmware-configuration-overview)
  * [Board revision](#board-revision)
  * [First-time settings to change](#first-time-settings-to-change)
  * [Settings kept in the sonde](#settings-kept-in-the-sonde-rsm4x4--rsm4x5)
* [Device operation](#device-operation)
  * [Starting the sonde](#starting-the-sonde)
  * [Operation stages](#operation-stages)
  * [Status LEDs](#status-leds)
  * [Button operation](#button-operation)
* [Transmission modes](#transmission-modes)
  * [TX timing - the GPS-clock scheduler](#tx-timing---the-gps-clock-scheduler)
  * [Horus Binary V3](#horus-binary-v3)
  * [Horus Binary V2 (legacy)](#horus-binary-v2-legacy)
  * [APRS](#aprs)
  * [RTTY](#rtty)
  * [Morse](#morse)
  * [Pip](#pip)
  * [NFW Sounding Protocol](#nfw-sounding-protocol-rsm4x4--rsm4x5)
  * [Fox-hunt mode](#fox-hunt-mode)
* [Sensors and calibration](#sensors-and-calibration)
  * [Sensor boom](#sensor-boom)
  * [Sensor calibration mode (Vaisala calibration data vs NFW calibrations)](#sensor-calibration-mode-vaisala-calibration-data-vs-nfw-calibrations)
  * [Measurement corrections](#measurement-corrections)
  * [Temperature calibration](#temperature-calibration)
  * [Humidity calibration](#humidity-calibration)
  * [Accuracy](#accuracy)
  * [Pressure](#pressure)
  * [Heating](#heating)
* [GNSS](#gnss)
  * [Jamming and spoofing](#jamming-and-spoofing)
* [XDATA port and OIF411 ozone](#xdata-port-and-oif411-ozone)
  * [Simple list of values](#simple-list-of-values)
* [Weather station](#weather-station)
* [Flight computing and recovery](#flight-computing-and-recovery)
  * [Flight detection and burst](#flight-detection-and-burst)
  * [Low-altitude fast-TX](#low-altitude-fast-tx)
  * [Private landing](#private-landing-rsm4x4--rsm4x5-off-by-default)
  * [Data Recorder](#data-recorder)
* [Receiving a sounding](#receiving-a-sounding)
  * [What you need](#what-you-need)
  * [From the ground check to the landing](#from-the-ground-check-to-the-landing)
  * [Sessions](#sessions)
  * [How the values are made](#how-the-values-are-made)
  * [Export](#export)
* [Power management](#power-management)


## Firmware configuration overview

`CONFIG.h` is organised into sections (board revision, TX timing, each radio mode, fox-hunt and weather station modes, status LEDs, XDATA / OIF411, power, GPS, sensor boom, temperature and humidity calibration, pressure, heating, fast-TX, flight computing, system, button, NFC, data recorder, and the filter/PID constants). Each value carries a comment; read it before changing anything.

### Board revision

The one setting you must get right. In Section 1 of `CONFIG.h`, uncomment exactly one line:
```cpp
// #define RSM4x4   // RSM4x4 / RSM4x5  (STM32L412RBT6, LQFP64) - newer boards
// #define RSM4x2   // RSM4x2 / RSM4x1  (STM32F100C8T6B, LQFP48) - older boards
```
The PCB revision is printed at the bottom of the board. If you are unsure which one you have, see [hw/README.md](../hw/README.md#older-vs-newer---how-do-i-know-which-one-im-holding-now). In the Sounding Software you just click your board; the most important differences between the two are listed there. Selecting the wrong board will not compile correctly or will not run properly.

### First-time settings to change

For a first flight, review at least:
* Board revision (above).
* Callsign(s): `aprsCall`, `CALLSIGN` (RTTY/Morse), `HORUS_V3_CALLSIGN`, `soundingCallsign`.
* Which TX modes are enabled and on which frequencies (Sections 2-9).
* TX power per mode (`...RadioPower`, key in the Pip section).
* Sensor boom, temperature and humidity calibration (Sections 15-17).

All of these are explained below.

The Firmware Builder has three **profiles** to start from: a flight with the best data, a flight with a long endurance and a [weather station](#weather-station). A profile sets what depends on the use - transmission intervals, GNSS, sensors, heating, data recorder and the cable port - and leaves callsigns, frequencies, power and calibration alone.

### Settings kept in the sonde (RSM4x4 / RSM4x5)

On the newer boards the settings can be changed without compiling and flashing again. Connect the sonde [over the cable](./FLASHING.md#connecting-the-serial-interface-to-the-sonde) and open the **Firmware settings** tab of Ground Control. It appears by itself when the sonde can do it, and shows the settings of this sonde in the same form as the Firmware Builder. *Save in the sonde* lists the changes, writes them into the memory of the processor and restarts the sonde, which then works with them. They stay there without power as well.

* **What can be changed.** Every setting of the Firmware Builder: callsigns, frequencies, intervals, power, sensors, pressure, heating, GNSS, the profiles. The factory calibration too: enter the serial number of the sonde, download its data and save. So one `.bin` fits every RSM4x4, and what makes the sondes different is entered over the cable.
* **NFW calibration.** After the sonde has calibrated itself, the tab offers to keep the measured scales. The next start is then shorter and does not depend on the surroundings.
* **The build stays.** The settings the firmware was compiled with are not overwritten. *Settings of the build* erases the changes and brings them back, and so does flashing: new firmware always starts with the settings it was built with.
* **The cable port cannot be closed.** `xdataPortMode = 0` is not available here, because there would be no way back. The ozone port (mode 3, 9600 bps) and the list of values (mode 4) are: Ground Control finds the sonde there as well.
* **During a transmission the sonde does not listen,** and Ground Control waits. When the transmissions are very long, switch the sonde off and on: it listens at the start.
* **On the ground only.** In flight the sonde refuses changes.

**Damaged memory.** The settings take one page (2 KB) of the flash memory, with a checksum over all of them. The checksum is written last, and before the restart the sonde reads everything back and compares it. If something is different, Ground Control has it written again, three times at most. If the page still does not hold the values, it is erased and Ground Control says that nothing was saved. When the page does not agree with its checksum at the start, or the processor reports a memory error while reading it, none of it is used. The sonde works with the settings it was compiled with, lights the red LED, and Ground Control tells you that the saved settings are damaged. Saving them again repairs the page. The processor allows 10,000 erasures of a page.

On RSM4x2 / RSM4x1 there is no room for this in the memory, so the settings are always the compiled ones.


## Device operation

### Starting the sonde

Turn the sonde on by either:
* Briefly pressing the onboard button, or
* Holding a phone with NFC (13.56 MHz) against the bottom of the sonde near the button. On RSM4x4 / RSM4x5 the same phone can then [read the sonde](#nfc-rsm4x4--rsm4x5).

On power-up the firmware runs its start-up sequence (hardware init, sensor boom and GPS init, then any enabled calibration) before entering the main loop. Watch the [operation stage](#operation-stages) and the [LEDs](#status-leds) to follow progress.

### Operation stages

The firmware reports a numeric **operation stage** (e.g. `01`...`59`) throughout start-up and flight. With the XDATA port in mode 1 these are printed on the serial log, and Ground Control in the Sounding Software shows live in plain words what the sonde is doing. Stage **59 - READY FOR FLIGHT** means start-up and all calibrations finished without error and the sonde is cleared for launch. A [weather station](#weather-station) ends in stage **71** (working), after **70** (finding its position).

### Status LEDs

The guide *Start and LED signals* in the Sounding Software shows the same on a model of the sonde.

LED meaning during **normal operation**:
* **Solid green** - running OK, a GPS fix is held and there are no warnings. Ready, or flying normally.
* **Solid orange** - running OK, but with fewer than 5 satellites: searching, or the fix is still weak.
* **Solid red** - on-board diagnostics have detected an error (sensor-boom fault, RPM411 fault, calibration error, battery warning, etc.). Ground Control tells which one under *System status*, and the serial log has it as well.
* **Off** - LEDs disabled, or the sonde climbed above the auto-disable altitude.

LED meaning during **start-up and calibration**:
* **Solid red** - hardware initialisation right after power-on.
* **Blinking orange** - a calibration is in progress (temperature / reconditioning / zero-humidity). During reconditioning and zero-humidity the module is hot (~140 C) - keep clear of the boom.
* **Red blinks** - an error during start-up or calibration (e.g. sensor-boom fault or calibration error). Check the log.
* **5 quick green blinks** - boot complete, system started and entering normal operation.

A brief hold of the button in power-off mode is confirmed by **3 red blinks** before the sonde shuts down.

A [weather station](#weather-station) and the [fox-hunt mode](#fox-hunt-mode) use short flashes instead.

LEDs can be disabled entirely (`ledStatusEnable = false`) and turn themselves off above `ledAutoDisableHeight` (default 1000 m above sea level, `0` = never) to save power.

### Button operation

`buttonMode` (Section 23):
* **0** - button disabled. The only way to power off is to remove power. (Useful with solar or 1xAA supplies; you can short the button pads to keep it permanently "pressed".)
* **1** - a brief hold powers the sonde off. Recommended for most use cases.
* **2** - cycling menu: release at the desired option.
  * 1 blink = cancel `improvedGpsPerformance`
  * 2 blinks = turn the radio PA off, or on again
  * long hold = power off

The button only acts after start-up has fully completed. Hold time may vary roughly 1.5-3 s depending on CPU load.

### NFC (RSM4x4 / RSM4x5)

Hold a phone to the sonde and it shows how the sonde is doing. No app, no cable, nothing to set up. Switch NFC on, hold the phone flat against the lower part of the back of the sonde, where its coil is, and tap the notification. The antenna of an iPhone is at its upper edge (XS and newer read tags without an app), that of most Android phones in the middle of the back. The guide *Read the sonde with a phone* on the page shows it. Tested with an iPhone 18 Pro, a Samsung Galaxy S26 and a Xiaomi 12 Pro.

The page has:
* what the sonde is doing now, *Ready for launch* for example, and what to check when something is wrong,
* temperature, humidity, pressure, battery voltage, dew point and the temperatures inside,
* the position on a map, with the satellites and the accuracy,
* after a flight: when it landed, the time in the air, the highest point, the fastest climb and fall, the coldest air,
* every transmission with its callsign, frequencies, power, interval and the packets sent so far,
* the most important settings, and the readings of an [ozone instrument](#xdata-port-and-oif411-ozone),
* the build of its firmware: when it was compiled, the `.bin` and the settings to download, and a button that opens them in the Firmware Builder,
* a few words for whoever finds the sonde, in English, Polish, German or Czech, with your callsign and your message.

Settings (Section 23b):
* `nfcEnable` - on by default.
* `nfwBuildId` - the number of the build. The Firmware Builder fills it in, and the page finds the build on the server with it. The sonde keeps only these 12 characters. Without it, when you compile on your own, the page simply has no build and no message.

**Message for the finder.** Type it in the Firmware Builder before compiling, a phone number for example. Up to 200 characters in any language. The server keeps it together with the build, so it takes no space in the sonde. Anybody who has the sonde in their hands can read it, and download its settings too.

Good to know:
* **The values are those of the moment.** Take the phone away and hold it to the sonde again for new ones.
* **A phone switches the sonde on,** just like the button does. It then needs a few minutes for the start-up, so read it again after that.
* **Not while the humidity sensor is being heated** at the start-up: the measurement comes first. Wait until it has finished.
* **Not in flight.** The NFC is off from the climb to the landing.
* **Your data.** The readings are in the address that the phone opens, behind the `#`. Browsers do not send this part to the server, and the page removes it from the address bar. The server gets only the number of the build, and OpenStreetMap is asked for the map of the area. The page is loaded from the internet, so the phone has to be online.
* **Your own page.** The address is `nfcPage` in `nfc.h`, `nfw.flada.ovh` by default. Change it when you host the Sounding Software [yourself](../README.md#self-hosting): only the server that compiled a build knows it. It needs `https://`.


## Transmission modes

### TX timing - the GPS-clock scheduler

At **5 s and above**, every mode is scheduled against the GPS clock (Section 2). For each mode you set:
* `[mode]TimeSyncSeconds` - transmit every N seconds, aligned to the top of the hour. Example: `15` transmits at :00, :15, :30, :45 of each minute.
* `[mode]TimeSyncOffsetSeconds` - an extra delay after each slot. Example: period 15, offset 2 transmits at :02, :17, :32, :47. Handy for separating several sondes in the air.

A transmission starts within about 0.2 s of its slot and carries sensor readings less than a second old. Modes that share a slot are sent one after another, with the same sensor readings.

**Leave some room.** The modes transmit one after another, so all packets of a cycle have to fit into it together: Horus V3 takes about 4.1 s (data recorder 7.8 s), Horus V2 2.9 s, APRS 1.4 s, RTTY 6 s and a Morse telemetry message over 30 s. If they do not fit, slots slip or are left out, every mode still gets its turn, and the GPS and the sensors are read at least every 10 s plus one transmission.

**Simple fast-TX (interval 0-4).** Setting a *data* mode (Horus V3/V2, APRS, RTTY, Morse) below 5 s switches the whole sonde out of GPS-clock scheduling and into a plain loop: each cycle it refreshes the GPS and the sensor boom, transmits every enabled mode back-to-back, then waits the configured number of seconds (`0` = no wait, as fast as possible). Offsets and slot alignment do not apply - below 5 s the scheduler is oriented for **data density rather than clock synchronisation**. Keep the interval at **5 s or above to retain the GPS-clock-synced slots and offsets** (needed, for example, to interleave several sondes on one frequency or land packets on exact times). The real rate is still bounded by one packet's air-time plus a GPS/sensor read (about 4-5 s for a Horus V3 packet). Your chosen **GPS operation mode is not changed**. The sensor boom is refreshed every cycle, unless its power saving (Section 15) is on - then only every `sensorBoomPowerSavingInterval`. To disable a mode, use its enable switch: in fast mode a `0` interval means quickest, not off. A short Pip interval alone does not trigger fast mode (Pip is only a beacon), but Pip is still sent each cycle when fast mode is active. For Pip alone, an interval of `0` means off.

### Horus Binary V3
<p align="center">
<img src="./photos/horus-waterfall.png" alt="horus-waterfall" style="height:20%"/><br>
</p>

The **primary, recommended** telemetry mode. A 3rd-generation 4FSK protocol from [Project Horus](https://github.com/xssfox/horusbinaryv3) (encoder by Mark Jessop VK5QI). It is extremely efficient and decodes very weak signals, with forward error correction and a CRC.

Key points (Section 5):
* No payload ID to request - the callsign (`HORUS_V3_CALLSIGN`) travels inside the packet. Each character adds 6 bits.
* `horusV3FreqTable` can hold several frequencies; in every TX window the packet is sent on each of them, one after another. The data recorder and low-altitude fast-TX always use the first entry.
* `horusV3ExtraSensorsEnable` adds the temperature of the humidity module to every standard packet (`custom1`), and in ozone mode also the ozone partial pressure in mPa (`p3`) and the mixing ratio in ppbv (`o3ppb`). With it off, the payload matches the Horus V2 field set. As of v70 `gpspwr` is **no longer** in the standard packet - it moved to Data Recorder page A.
* Readings of a disabled sensor boom, and the pressure with `pressureMode = 0`, are left out of the packet, so a receiver never shows a made-up zero.

The `gpspwr` value (in Data Recorder page A) reports the GNSS power/operation mode, and **its meaning depends on the board revision**:
* **RSM4x4 / RSM4x5** (M10 receiver) - the NFW Intelligent GNSS tier, active in operation mode 2:
  * `1` - weak fix (10 sats or fewer): all constellations, continuous tracking (fastest acquisition).
  * `2` - moderate fix (11-15 sats).
  * `3` - strong fix (16 sats or more).
  * What tiers 2 and 3 change depends on the power options, see [GNSS](#gnss). With the default settings nothing: tracking stays continuous.
  * In operation mode 1 it stays `1` (always max performance).
* **RSM4x2 / RSM4x1** (older u-blox) - the GPS power state:
  * `0` - not set yet (for example with GPS disabled, mode 0).
  * `1` - max-performance / continuous tracking.
  * `2` - power-save tracking.
  * In GPS mode 2 it alternates between `1` and `2` with the satellite count.

Decode it with an SDR plus Horus-GUI (or `horusdemodlib`), feeding audio from your SDR software.

### Horus Binary V2 (legacy)
<p align="center">
<img src="./photos/horus-waterfall.png" alt="horus-waterfall" style="height:20%"/><br>
</p>

Kept only for compatibility with older receiver installations. It needs a globally-allocated payload ID (request one at [horusdemodlib/issues](https://github.com/projecthorus/horusdemodlib/issues)) and has a fixed field set. **Use Horus V3 instead** - same modem, a better packet, and no ID needed. Configured in Section 6.

### APRS
<p align="center">
<img src="./photos/aprs-waterfall.png" alt="aprs-waterfall" style="height:20%"/><br>
</p>

AX.25 packets in 1200-baud AFSK, for every APRS receiver. The upper tone is about 2400 Hz instead of the usual 2200 Hz, because a bit always holds whole periods: one of 1200 Hz or two of 2400 Hz. Section 7. Two operation modes (`aprsOperationMode`):
* **1 - NFW HAB tracker.** Position, altitude in feet (`/A=`) and a compact telemetry comment. All its fields are whole numbers:

  | Field | Meaning | Example |
  | --- | --- | --- |
  | `F` | packet number | `F142` |
  | `S` | satellites used | `S18` |
  | `V` | battery voltage in mV | `V3012` = 3.012 V |
  | `C` | climb rate in cm/s, negative when falling | `C512` = 5.12 m/s |
  | `I` | temperature on the PCB in C | `I14` |
  | `T` | air temperature in C | `T-56` |
  | `H` | humidity in %RH | `H37` |
  | `P` | pressure in 0.1 hPa | `P10132` = 1013.2 hPa |
  | `J` | GNSS integrity warning, `1` = the position may be false, see [jamming and spoofing](#jamming-and-spoofing) | `J0` |
  | `R` | board: `4` = RSM4x4 / 4x5, `2` = RSM4x2 / 4x1 | `R4` |
* **2 - Weather report (APRS WX format).** Temperature, humidity and pressure from the onboard sensors; the battery voltage follows as text. A value that cannot be measured is left out. This format always uses the weather station symbol. The pressure is the one at the sonde. For a sonde that stays on the ground use the [weather station](#weather-station) mode instead: it averages the readings and reduces the pressure to sea level, as weather networks expect.

Before the first GPS fix there is no position to report. The sonde then sends an APRS status report with the fields of mode 1, for example `No GPS fix F3S2V3012C0I21T20H45P10132J0R4`, so it can be checked by radio but does not appear on maps at 0, 0. A weather station does the same as long as it does not know its position.

The callsign is limited to 6 characters by the protocol; the SSID is a separate setting. The symbol is chosen with two characters: `aprsSymTable` is `/` for the primary table (balloon `O`, car `>`, ...), and a digit or a capital letter there selects the alternate table with that character drawn over the icon. Leave `aprsDigi` empty to send without a digipeater path.

The AX.25 destination (`aprsDest`) is fixed at **`APRNFW`**, the official registered tocall for this firmware - it identifies the device as running RS41-NFW on the APRS network. It is a system value held in Section 22 of `CONFIG.h` and is **not** exposed in the Firmware Builder. Callsign, SSID, digipeater path, symbol and comment remain configurable.

### RTTY
<p align="center">
<img src="./photos/rtty-waterfall.png" alt="rtty-waterfall" style="height:20%"/><br>
</p>

A 2-FSK signal in the UKHAS format (improvements by OM3BC). Section 8. Baud rate is set by `rttyBitDelay` (22000 us ~ 45 Bd, 13333 us ~ 75 Bd, 10000 us ~ 100 Bd), with configurable data bits (7 or 8), stop bits (1, 1.5 or 2) and tone offsets. RSM4x4 only.

Fields, for RTTY and Morse alike: `callsign, packet number, time (UTC), latitude, longitude, altitude (m), satellites, battery (V), air temperature (C)`, then `*` and the CRC-16 of the line. Without a working sensor boom the temperature is that of the PCB.

### Morse
<p align="center">
<img src="./photos/morse-waterfall.png" alt="morse-waterfall" style="height:20%"/><br>
</p>

CW telemetry in the UKHAS format. Section 9. `morseUnitTime` sets the dot length. Letters, digits and `- . / = ?` are sent as standard Morse code; any other character (such as the commas between the fields) becomes a pause. Setting `morseBeaconMode = true` transmits a fixed custom text (`morseBeaconText`) instead of live telemetry, repeated `morseBeaconRepeat` times per window; without a text it is the `CALLSIGN`. Available on both board families.

A telemetry message takes about 33 s at the default `morseUnitTime` of 40 ms, and nothing else is transmitted meanwhile. Set `morseTimeSyncSeconds` to 60 or more: at 15 a message goes out every 45 s and holds up the other modes.

### Pip
<p align="center">
<img src="./photos/pip-waterfall.png" alt="pip-waterfall" style="height:20%"/><br>
</p>

An unmodulated carrier burst (Section 4) - a simple beacon to show the transmitter's presence, e.g. for direction finding.

### NFW Sounding Protocol (RSM4x4 / RSM4x5)

A mode for atmospheric soundings, off by default (Section 9b). Horus and APRS carry a few rounded values every ten seconds or so, which is right for tracking. A sounding needs more: this mode works like the signal of the original radiosonde and sends **one frame per second with everything the sonde measures**, including the raw values of the sensors. It is received with an RTL-SDR in the *Sounding* section of the Sounding Software, see [Receiving a sounding](#receiving-a-sounding).

| | |
| --- | --- |
| Frequency | `soundingFrequencyMhz`, 437.7 MHz by default. Keep 15 kHz of distance from the other modes and from other sondes |
| Power | `soundingRadioPower`, 100 mW by default |
| Name | `soundingCallsign`, up to 10 characters, sent in every frame |
| Modulation | GFSK, 4800 bit/s, BT 0.5, deviation ±1.6 kHz. 99 % of the power is within 5.3 kHz |
| Error correction | Reed-Solomon RS(255,191), shortened to 175 bytes: 32 wrong bytes are repaired, wherever they are. A CRC-16 confirms the result |
| Frame | 40 bytes `0xAA` as a preamble, 6 bytes of sync word, 175 bytes of data and code: 0.37 s, every second. Every 10 s after the landing. The preamble is as long as the one of an RS41, on a receiver it is heard as a short 2.4 kHz tone |

**In a frame:**
* number of the sonde and of the frame, callsign, operation stage and the states of the sonde,
* position, altitude in cm, ground speed, direction and climb rate, with the time of the GPS solution in ms and its age, satellites of each system, PDOP, the accuracy estimated by the receiver and its jamming indicator,
* air temperature, humidity and pressure with all corrections, the temperature of the humidity sensor and the age of the readings,
* the raw values behind them: resistance of both temperature sensors, capacitance of the humidity sensor, pressure and temperature of the RPM411 before corrections,
* heater, battery, temperature of the electronics, and the data of an [OIF411](#xdata-port-and-oif411-ozone),
* in three of four frames 15 bytes of what a phone reads over [NFC](#nfc-rsm4x4--rsm4x5): transmissions, settings, last flight, build. The receiver puts the parts of successive frames together,
* in every fourth frame the state inside: temperatures at the cutout of the board, of the radio and of the processor, heating of the reference resistors, the solar radiation correction, humidity without the lag correction, and the calibration of the temperature and humidity sensors that is in use.

**Power consumption.** The protocol needs more energy than any other mode, because it transmits 37 % of the time. The radio takes about 75 mA during a frame at 100 mW, which is 28 mA on average, on top of the 100 to 150 mA of the rest. At 50 mW it is 19 mA, at 25 mW 13 mA (from the supply currents in the Si4032 datasheet). After the landing, with a frame every 10 s, it is less than 3 mA. The *Radiosonde* tab of the Sounding section and the *Power and heaters* tab of Ground Control show the estimated power budget and the operating time left on two Energizer L91 cells. It is calculated from the discharge curves in the handbook of the manufacturer (form 12004-A) and corrected with the measured voltage and temperature. With the default settings and the protocol switched on, two new cells last about 20 h near room temperature by this estimate.

**Next to other modes.** The protocol has no time slots. Horus, APRS and the others keep theirs, and the frames fill the gaps: no frame begins when another mode is about to transmit, unless 10 s have passed without one. The frames also wait while the sensor boom is read and while a phone reads the sonde. On its own the protocol gives 60 frames per minute. Together with Horus V3 and APRS at their default intervals it is 32 on average: about every 14 s there is a pause, usually of 7.5 s and never longer than 11.5 s (12 simulated flights, from launch to landing). For a complete profile use the protocol alone or give the other modes long intervals. The [data recorder](#data-recorder) and the [low-altitude fast-TX](#low-altitude-fast-tx) send a frame between their packets.

**Range.** The protocol needs a stronger signal than Horus V3, because it is 24 times faster. Set 100 mW, and use an outdoor antenna with a preamplifier for long distances. For the recovery in the terrain keep Horus V3 or APRS enabled as well.

**What else to know:**
* While [private landing](#private-landing-rsm4x4--rsm4x5-off-by-default) is active nothing is sent, because the frames contain the position.
* The layout of the frame, byte by byte, is in the comment of `soundingData()` in the firmware, everything around it in `sounding.h`. A receiver of your own can start from `frame.js` and `demod.js` in `static/ui/sounding`.

### Fox-hunt mode

A self-contained mode (Section 10), separate from normal HAB operation: the GNSS receiver and the sensors stay off. It can transmit an FM melody (`foxHuntFmMelody`), a 10 s CW tone (`foxHuntCwTone`) and/or a Morse marker in CW (`foxHuntMorseMarker`, text in `foxMorseMsg`). When the battery falls below `vBatWarnValue` (Section 13, `0` = never) an additional marker (`foxMorseMsgVbat`) is sent, useful for transmitter location. In this mode the LEDs are simplified (green blink = OK, orange = low battery). By default the transmissions follow one another without a break; set `foxHuntTransmissionDelay` to add pauses and make the battery last longer.


## Sensors and calibration

### Sensor boom

Each RS41 carries a **sensor boom** - the shiny arm with the characteristic hook. RS41-NFW makes full use of it. The hook holds the main **air-temperature** sensor (resistive one), and the white plate near the base is the **humidity module** - a capacitive humidity sensor with its own temperature sensor and built-in heaters. Enable the boom with `sensorBoomEnable` (Section 15).

The boom measurements are taken with **hardware timers** and custom correction algorithms, which makes the readout fast and effectively free of the measurement noise seen on simpler designs. The temperature sensor is linear and very accurate. Humidity is derived from the sensor's actual **capacitance**, which gives more accurate readings, especially high in the cold, dry upper atmosphere. Both sensors provide astonishing accuracy and response-times.

On start-up the firmware self-tests the boom and flags a temperature fault, a humidity-module fault, or a whole-boom problem with the red LED and on the serial log.

`sensorBoomPowerSaving` reduces how often the boom is read to save power, on the fixed `sensorBoomPowerSavingInterval` (default **10 s**). It is **recommended to set this interval equal to your transmission interval**, so the boom is read exactly once per frame: the data stays as fresh as the telemetry, and the measurement circuits idle the rest of the time - cutting measurement-circuit power by up to about **50%** (at a 10 s frame) versus reading the boom continuously in the gaps between transmissions.

External temperature is sent in Horus V3/V2, APRS, APRS WX, Morse and RTTY; humidity is sent in Horus V3/V2, APRS and APRS WX.

A reading that makes no sense (a broken wire, a shorted sensor, a failed measurement) is never sent as if it were real: the last good value is kept and the fault is flagged on the LED, on the serial log and in the telemetry. Measurements resume by themselves when the sensor comes back.

The firmware also reads the **MCU's own internal temperature sensor** (both board families) and reports it as `mcuTemperature` in telemetry; it is also folded into the averaged onboard (board) temperature.

### Sensor calibration mode (Vaisala calibration data vs NFW calibrations)

A master switch, `sensorCalibrationMode` (Section 15b), chooses where the numbers that belong to your sonde come from. The calculation and the corrections are the same in both modes, and both work on all boards.

* **`1` - NFW calibration.** For a boom whose factory data was never received. The curves of the sensors are the same in every RS41 (compared in 434 sondes made from 2016 to 2026), and three numbers make most of the difference between one sonde and another: the scale of each of the two temperature sensors and the capacitance of the dry humidity sensor. The firmware measures them at every start-up, see [Temperature calibration](#temperature-calibration) and [Humidity calibration](#humidity-calibration).
* **`2` - Vaisala factory (default).** Reproduces the boom's **original Vaisala factory calibration**, using the per-boom coefficients (temperature polynomials, the full humidity `matrixU` surface and its dependence on air pressure) downloaded from SondeHub by serial number. **Expected accuracy is the same you get from a normally received factory sonde.** The factory data belongs to one specific boom, so coefficients are never interchangeable between serials.

> [!NOTE]
> Factory mode is set up in the Sounding Software's sensor-boom section: choose *Factory (Vaisala)* and enter the serial **engraved on the silver measurement boom** (the central part of its structure, not the mainboard). For best results use a matching boom + sonde pair that share the same serial (printed on the styrofoam packaging and on the boom). You may also pair the boom with any mainboard and enter only the boom serial, but because the factory data also captures the original mainboard's small imperfections, expect a deviation of readings with a mismatched board (from empirical home testing) - it may equally well read perfectly, this is just the worst case to be aware of.

In factory mode the NFW start-up calibrations (temperature, zero humidity, humidity range) are **not** run - the factory coefficients are absolute. Instead, two optional **self-checks** run on start-up. They never change a reading; they only raise a diagnostic flag:

* **Temperature check** (`factoryTemperatureCheck`, runs first): compares the main and heater temperature sensors and flags an error if they differ by more than 3 C. It auto-retries up to twice before flagging. Start-up only - it cannot be re-run from Ground Control, because by then the humidity check may have heated the boom.
* **Humidity check** (`factoryHumidityCheck`): heats the sensor to ~138 C and keeps it there for 30 s (reconditioning, counted from the moment it passes 115 C), then holds ~135 C and verifies a bone-dry reading below 3 %RH (Vaisala calls it zero-humidity check). The whole check takes about a minute. It flags an error if the sensor does not exceed 115 C within a minute, or if the hot sensor does not read dry. This one **can** be re-run from Ground Control if needed.

Ground Control recognises the mode and offers the matching commands: the full set for the NFW calibration, or only the humidity check. *Is everything in order?* lists the state of the boom and of every check.

What the two modes give is compared under [Accuracy](#accuracy).

### Measurement corrections

A sensor in the air does not show exactly what the air is like. Three corrections (Section 15b), all on by default, remove the known differences the same way the Vaisala ground station does for a factory sonde. The `$NFW` telemetry carries the uncorrected values as well, so nothing is lost.

* **Sunlight** (`solarRadiationCorrection`, both calibration modes). In daylight the temperature sensor is warmer than the air: by about 0.1 C near the ground, 0.2-0.3 C at the tropopause and 0.8-1.1 C at 35 km. The firmware computes the excess from the elevation of the sun (date, time and position from the GPS), the pressure and the vertical speed, and subtracts it. It works only in flight and with a GPS fix; at night the correction is zero.
* **Airflow** (part of the same option). Air that comes to a stop on the sensor warms up. At the speed of the climb this is 0.01 C, but after the burst it is 0.6 C at 40 m/s and 2 C at 70 m/s. On the way down of 40 factory sondes the temperature was too high by just that much (0.76 of the full stagnation effect, as expected for a thin wire), so the firmware subtracts it.
* **Slow humidity sensor** (`humidityLagCorrection`, both calibration modes). In the cold, water needs time to get into and out of the sensor: about 10 s at -40 C and 45 s at -60 C, so a climbing sonde shows the humidity of the layers it has already left. The firmware works out the true value from how fast the reading changes, with the time constant stored in every RS41. In warm air the sensor is fast and the correction disappears by itself. Compared with the official profiles of 39 flights, the rms difference fell from 4.8 to 2.8 %RH below -60 C and from 2.6 to 1.6 %RH between -50 and -60 C.

Disturbed readings do not get out: when a channel of the boom changes by more than about 1.2 C or 4 %RH since the previous measurement, it is measured again until two readings agree, or three show a steady change, as they do while the humidity sensor is heated. Real changes pass, because the next measurement confirms them. Six readings without such a match are reported as a sensor boom fault, and the last good value is kept.

Sources: [Lee et al. 2022](https://doi.org/10.5194/amt-15-1107-2022) and [von Rohden et al. 2022 (GRUAN)](https://doi.org/10.5194/amt-15-383-2022) for the sunlight, [GRUAN-TD-8](https://www.gruan.org/gruan/editor/documents/gruan/GRUAN-TD-8_RS41_v1.0.0_20230628_final.pdf) for the humidity sensor.

### Temperature calibration

> [!NOTE]
> **NFW calibration** only. With the factory calibration nothing has to be measured.

The resistance of the platinum sensors differs from sonde to sonde by up to 25 %, and one number describes it: the scale (Section 16). The firmware finds the one of the air temperature sensor at power-on, from the known temperature of the air. Choose where that comes from:
1. **Temperature you enter** (`autoTemperatureCalibration = true`, `autoTemperatureCalibrationMethod = 1`): read a good thermometer, set `environmentStartupAirTemperature` and switch the sonde on in that place, after it has had about 15 minutes to take on the temperature. This is the most accurate way. An error made here stays: 1 C at the start is 0.7 C at -60 C.
2. **Temperature of the board** (`autoTemperatureCalibrationMethod = 2`): nothing to enter, but the board must have the temperature of the air, and its own sensors can be 1-3 C off. Works best between 5 and 32 C.
3. **Scale from an earlier start**: read `mainTemperatureScale` from the serial log or Ground Control, enter it in the Firmware Builder and switch `autoTemperatureCalibration` off. Then the sonde can be switched on anywhere.

The temperature sensor of the humidity module is compared with the first one when `autoHumidityModuleTemperatureCorrection` is on (recommended). Otherwise enter `extHeaterTemperatureScale` from an earlier start. The scales are about 1.0 to 1.5; with their averages alone (the defaults) the temperature is typically 20 C off.

A sonde that restarts by itself (watchdog, a dip of the battery voltage, `autoResetEnable`) does not calibrate again. It goes on with what it measured before, the capacitance of the humidity sensor included. To calibrate again, switch it off and on with the button, or use the commands of Ground Control.

### Humidity calibration

> [!NOTE]
> **NFW calibration** only. With the factory calibration none of the routines below are run.

The humidity follows from the **capacitance** of the sensor and its temperature, with the same curves as in factory mode. Only the capacitance of the dry sensor belongs to one sonde (Section 17). Enable the module with `humidityModuleEnable`.

* **Zero-humidity calibration** (`zeroHumidityCalibration`): at the start-up the sensor is heated to 128 C, where it reads almost no humidity, and its capacitance is measured for about 13 s. Vaisala does the same before a launch. The result is `drySensorCapacitance`, 42 to 47 pF. To skip the heating at later starts, for example outdoors in winter, enter it in the Firmware Builder and switch `zeroHumidityCalibration` off. With neither, the average of all sondes is used and the humidity is typically 10 %RH off.
* **Reconditioning** (`reconditioningEnabled`, `reconditioningTemperature`, default 140 C): an optional minute of heat before that measurement, which drives water and contaminants out of the sensor. Recommended.
* **Range** (`humidityRangeScale`): corrects the readings at high humidity. Leave it at 1.0 unless your sensor clearly shows something else than 100 %RH in saturated air; among 434 sondes it differed by 0.8 %. To measure it, enable `humidityCalibrationDebug` or start it from Ground Control, and let the sensor cool down in air of about 100 %RH (above hot water, sensor pointing up, clear of condensation). The highest reading becomes 100 %. The measurement ends by a command or after 30 minutes, the sonde does not transmit until then.

> [!CAUTION]
> **Safety:** during reconditioning and zero-humidity calibration the white humidity plate becomes very hot (well over 100 C). Keep clear of the sensor boom while the orange LED is blinking, and do not touch the boom for a minute after calibration so the readings can settle.

### Accuracy

> [!IMPORTANT]
> These numbers come from simulations: the complete firmware was fed with the raw sensor data of 40 real RS41 flights (December 2026, Europe, South America, Hawaii, Australia and New Zealand) and its readings were compared with the official soundings of the same flights.

**Uncertainty against the true value** on the way up, 95 % (k = 2):

| | Vaisala sounding | RS41-NFW using factory calibrations | RS41-NFW using fallback calibration method (old) |
| --- | --- | --- | --- |
| Temperature, up to 16 km | 0.3 °C | 0.3 °C | 0.6 °C |
| Temperature, above 16 km | 0.4 °C | 0.5 °C | 0.8 °C |
| Humidity, air above -60 °C | 4 %RH | 5 %RH | 6 %RH |
| Pressure with the RPM411, up to 16 km | 1.0 hPa | 1.0 hPa | 1.0 hPa |
| Pressure with the RPM411, above 16 km | 0.6 hPa | 0.6 hPa | 0.6 hPa |

The first column is the data sheet of the RS41-SGP (B212710EN-C). The others add to it, as the root of the sum of squares, what RS41-NFW differs from the official soundings of the same flights. The fallback method is the NFW calibration (`sensorCalibrationMode` 1):

| 95 % of the readings differ by less than | Factory calibrations | Fallback method |
| --- | --- | --- |
| Temperature, up to 16 km / above | 0.12 / 0.36 °C | 0.46 / 0.71 °C |
| Humidity, all / air above 0 °C / below -60 °C | 2.4 / 1.0 / 2.3 %RH | 3.4 / 1.9 / 2.6 %RH |
| Pressure with the RPM411, up to 16 km / above | 0.2 / 0.15 hPa | 0.2 / 0.15 hPa |
| Pressure without a module, up to 16 km / above | 0.4 / 0.12 hPa | 0.5 / 0.35 hPa |

* **Largest single differences:** 2 °C and 22 %RH, in thin layers where the temperature or the humidity jumps and the two soundings do not agree about the exact height.
* **Two sondes in the same air** differ with the NFW calibration by 0.33 °C up to 16 km, 0.47 °C above and 1.5 %RH (standard deviation, 40 pairs of simulated sondes with the scatter of 434 real ones). The data sheet gives 0.15 °C, 0.30 °C and 2 %RH for the factory calibration.
* **The NFW calibration needs the right temperature at the start.** The numbers above assume that the entered value is exact.
* **Pressure without a module** also carries the error of the GNSS altitude, which is not in the table: 10 m are 1.2 hPa near the ground and 0.2 hPa at 16 km. On the way down it can be 2.4 hPa off near the ground.
* **Pressure with the RPM411** is compared with the pressure computed from the GNSS altitude and the official temperature. The official pressure itself is about 0.35 hPa too low in the stratosphere; RS41-NFW corrects this, so the two differ there.

### Pressure

`pressureMode` (Section 18):
* **0** - disabled (reported as 0).
* **1** - **Vaisala RPM411** BARO-CAP sensor (the RS41-SGP pressure board). Plug it into the rear connector; no calibration needed. Highly recommended and required for accurate ozone work.
  * *Counts.* RS41-NFW reads the raw counts of the module and the coefficients stored in it, and computes the pressure itself, like the ground stations of the weather services. The ready-made value that the module sends too is several hPa off near the ground, because it compensates the temperature of the module wrongly ([details](../hw/README.md#internal-expansion-connector)). It is only used if the coefficients cannot be read. After the start the serial log (cable mode 1) says `RPM411 coefficients OK`, or warns that they do not fit.
  * *Clock.* The module measures against a clock supplied by the sonde, and every wobble of that clock becomes pressure noise. RS41-NFW supplies the same external 24 MHz clock as the factory firmware.
  * *Filter.* Between readings the value follows the climb or the fall of the sonde, computed from the GPS altitude, so the filter smooths the noise without lagging behind. How noisy the module is, the firmware finds out by itself while the sonde stands on the ground.
  * *Ground-check factor.* Before a launch the weather service compares the RPM411 with a station barometer and multiplies its readings by the result. The Sounding Software fills in this factor (`rpm411PressureFactor`) with the calibration of your sonde. It belongs to one module, so with another module plugged in the firmware uses the average of 267 sondes instead (`rpm411TypicalFactor`, 1.0014).
  * *Thin air.* The factor is measured on the ground. Compared with the pressure that follows from the GPS altitude, the modules of 23 factory sondes still read too low higher up, each of them, by 0.36 hPa on average at 10 hPa, and more with a larger factor. RS41-NFW corrects this, so above 10 km its pressure is about 0.35 hPa higher than the official one of an RS41-SGP. The error left was 0.04 hPa (median rms).
  * *Way down.* The air that streams against the falling sonde raises the pressure in the housing, by up to 1 hPa right after the burst. This is subtracted, too.
  * *Failure in flight.* If the module stops answering, the pressure is carried on from the GPS altitude as in mode 2, and the fault is flagged.
* **2** - computed from the GPS altitude, for when no RPM411 is fitted. Set `seaLevelPressure` to the current MSL pressure (QNH) for your region. The firmware starts from it and follows the climb using the air temperature measured by the sensor boom (hypsometric equation). On 40 real flights, with the right sea-level pressure entered, the typical error on the way up was 0.19 hPa below 3 km and 0.04 hPa in the stratosphere, and on the way down it grew to 1.7 hPa below 3 km. At every full km on the way up the firmware remembers the pressure and starts from it again on the way down, because an error of 1 % at 30 km would otherwise become 10 hPa at the ground. If the boom fails in flight, the last known difference from the standard atmosphere is kept. With the boom switched off, only the standard atmosphere is left, which can be several percent off. Available on both board families.

### Heating

Two independent heaters (Section 19), both PWM / PID controlled:
* **Reference area heating** (`referenceHeating`): keeps the PCB cutout (where the reference resistors sit) near `referenceAreaTargetTemperature` to improve temperature accuracy. Guideline targets: 18 C with the original Vaisala styrofoam housing, 8 C with an improvised wind cover, 0 C for a bare PCB (very power-hungry). Recommended for flights up to about 18 h on 2xAA; disable on 1xAA or without the boom.
* **Humidity module heating** (`humidityModuleHeating`): keeps the sensor `defrostingOffset` K (default 5 K) above air temperature, as the factory firmware does, preventing frost and condensation. More heating would only magnify the errors of the sensor. Activates below `humidityModuleHeatingTemperatureThreshold`. Recommended whenever the boom is installed. The PID constants live in Section 25; do not change them unless you know what you are doing.

One shared power feature on top of them:
* **Heaters power optimisation** (`heatersPowerOptimisation`, default on): acts only during descent, after burst. Falling faster than 14 m/s lowers the reference-area target by 3 C; faster than 18 m/s lowers it by 6 C and switches the humidity module heater off entirely. In that thin, fast airflow the heat is stripped away faster than the heaters can supply it, so holding the full targets there only wastes battery. At slower descent rates heating is not altered at all, and normal heating resumes automatically as the fall slows down (with about 1 m/s of hysteresis so GPS vertical-velocity noise does not flip the stages). It never changes anything on ascent.


## GNSS

Since v70 the receiver is driven entirely in the native binary **UBX** protocol (no NMEA); the reader returns the instant a fresh fix arrives. `gpsOperationMode` (the uBlox receiver operation mode, Section 14) selects the power strategy:
* **0 - GNSS fully off.** The receiver is shut down completely and never started. For a stationary station: set the fixed position in `gpsLat` / `gpsLong` / `gpsAlt` and the firmware reports those constant coordinates. With the GNSS disabled the radio-quiet acquisition helper is skipped (there is nothing to acquire), so the radio is never silenced on its account and the status LED shows green when no faults are present, instead of the orange "searching for a fix" state.
* **1 - always on, maximum performance.** The receiver runs continuously and never enters a power-saving state. The safe, simplest default, at the cost of the highest GNSS current draw.
* **2 - NFW Intelligent GNSS Algorithms (default, recommended).** The firmware balances tracking and power against the live signal quality. On the **RSM4x4 / RSM4x5** (M10) it runs three tiers by satellite count: weak (10 sats or fewer), moderate (11-15) and strong (16 or more). A weak fix always gets all constellations and continuous tracking, for fastest acquisition. What the other two save is up to the M10 options (the Sounding Software shows these only for RSM4x4): `m10ConstellationOptimization` drops Galileo at a strong fix; `m10CyclicTracking` (with `m10CyclicPeriodSec`) moves to cyclic power-save at a strong fix; `m10AggressiveOpt` starts both already at a moderate fix, and drops the secondary GNSS too. These three are off by default, which favours accuracy: tracking then stays continuous and only `m10SuperS` (u-blox adaptive power management) saves power. **Cyclic tracking (PSMCT) has a hardware constraint:** the M10 power-save modes do not support the BeiDou **B1C** signal and cannot process **SBAS**, so `m10CyclicTracking` only works with `gpsSecondaryGnss` = 1 (B1I only) or 2 (GLONASS only) **and** `gpsSbasEnable` = false. With the default B1C + GLONASS + SBAS set it is not PSM-legal, so the firmware keeps the receiver continuous instead of sending a command the M10 would reject (`m10CyclicTrackingUsable` checks this; the Firmware Builder interlocks it with a prompt). The other tiers still save power through constellation shedding, the tracking profile and Super-S. On the **RSM4x2 / RSM4x1** (G6010, whose only power lever is the power-save nav mode) it switches to power-save at 11 satellites or more and back to max performance at 7 or fewer, saving roughly 30 mA whenever conditions allow.

The single-band M10 tracks GPS + Galileo + SBAS plus a secondary GNSS chosen by `gpsSecondaryGnss`: **0** = BeiDou (B1C) + GLONASS (default), **1** = BeiDou (B1I) only, **2** = GLONASS only. BeiDou's modern **B1C** signal shares the 1575.42 MHz L1 centre with GPS/Galileo, so the single-band receiver can run it *together* with GLONASS for the most satellites; the older **B1I** signal sits on its own frequency (1561 MHz) away from the crowded L1 band, so B1I-only is more resilient to interference/jamming centred on L1 but cannot coexist with GLONASS. QZSS (`gpsQzssEnable`) is optional and only visible where its regional satellites are. The **satellites engine profile** (`gpsTrackingProfile`: Max sensitivity / Balanced / Ultra power saving) sets the elevation and C/N0 masks, and the **uBlox dynamic model** (`gpsDynamicModel`, applied when `ubloxGpsAirborneMode` is on) defaults to Airborne <1g. The multi-constellation options, QZSS, spoofing and the per-constellation satellite counts apply to the **M10 (RSM4x4 / RSM4x5) only**; the u-blox 6 on **RSM4x2 / RSM4x1** is a single-constellation GPS receiver (with SBAS), so the Sounding Software hides those fields for it.

Other GPS settings:
* `ubloxGpsAirborneMode` (Airborne 1G dynamic model) - keep true; required to keep a fix above 12 km, the altitude limit of the receiver's own default model.
* `gpsTimeoutWatchdog` - resets the GPS module only after it has been continuously unhealthy (no fix, or decoded positions stopped refreshing) for this long (default 15 min), or 5 minutes after it stopped sending anything at all. A brief dip to a few or zero satellites does not arm a reset - the countdown is cancelled the moment the fix recovers, so a self-healing wobble can no longer trip a spurious mid-flight reset. Helps it recover a genuinely stuck receiver faster. 0 disables it.
* **`improvedGpsPerformance`** - the Si4032 radio emits wideband spurious noise that desensitises the GPS receiver. While the sonde has fewer than 4 satellites, the radio is silenced for `radioSilenceDuration` (default 2 min), which dramatically speeds up cold starts. If there is still no fix after that, the sonde transmits for just as long (without a position), then goes silent again, and so on. This only applies when the GNSS is enabled - with `gpsOperationMode` = 0 it never engages. `disableGpsImprovementInFlight` (default true) stops this during flight to avoid up to ~2 min data gaps; set it false only if you fly in very high interference. `improvedGpsHoldAfterFix` (default 20 s) keeps the radio silent for that much longer *after* a fix is acquired, so the fix can settle and gather more satellites before the first transmission (which briefly desensitises the receiver) hits it; losing the fix restarts the hold, and it is still capped by `radioSilenceDuration`. Set it to 0 to resume the instant a fix is acquired.
* **`simultaneousGnssSetup`** (default true) - decides when the GPS is powered up during boot, independently of `improvedGpsPerformance`. On (default), the GPS is brought up at the very start and searches for satellites in parallel with hardware setup and sensor-boom calibration; with the boom fitted, calibration takes a while and the receiver uses that time to get a head start on its first fix, so the sonde reaches a valid position much sooner, at the cost of a little extra RF during calibration. Off holds the GPS on reset through setup and calibration and powers it up only afterwards, keeping the sensitive ring-oscillator temperature/humidity measurements fully radio-quiet at the cost of a slower first fix.

### Jamming and spoofing

A jammed receiver has no fix. A deceived one (spoofing) reports a valid fix somewhere else, usually on the ground. A firmware that believes it ends the flight in mid-air: burst, landing, heaters off. So on all boards every fix is compared with the ones before it, and doubted when no sonde could have got there:

| Since the last good fix | Limit |
| --- | --- |
| up | 2 km, and 25 m more for every second |
| down | 2 km, and 200 m more for every second |
| to the side | 10 km, and 150 m more for every second |

The limits are loose on purpose: in doubt the GPS is right. The fastest of 40 real flights fell by 1.2 km in 10 s and by 6.6 km in a minute, and with 4925 gaps in reception cut into these flights at random, not one real position was doubted. The very first fix has nothing to be compared with except an RPM411: the two altitudes have to agree roughly.

* **What is transmitted:** the position as the receiver reports it, but with the integrity warning (`J1` in the APRS comment, `integrity` in the data recorder and in Ground Control). The receiver of the RSM4x4 / RSM4x5 has a spoofing detection of its own (`gpsSpoofingDetection`), which raises the warning too, and so does a `pdop` above 15 in flight.
* **What the firmware does meanwhile:** a doubted position does not count for launch, burst and landing, for the highest altitude or for the pressure. With an RPM411 the flight is followed by the pressure, so even the landing is found. Without one the firmware waits for the GPS. If the interference lasts until after the landing, it takes one to three hours until the sonde counts as landed.
* **When the position is trusted again:** as soon as it is back where the sonde can be, or when the new track moves like a sonde and it turns out that the first one was false.
* **What cannot be noticed:** a false position that has been there since power-on, and, without an RPM411, one that follows a long jamming and lies where the sonde could have got to by then.


## XDATA port and OIF411 ozone

The XDATA expansion port on the bottom of the sonde is configured by `xdataPortMode` (Section 12):
* **0** - disabled. Ground Control cannot connect then.
* **1** - **combined log + telemetry (recommended).** Emits human-readable `[info]` / `[warn]` / `[err]` lines and periodic compact `$NFW` telemetry frames at 115200 bps. This is the mode for **Ground Control**.
* **3** - **OIF411 ozone sonde** (9600 bps). The `$NFW` telemetry frames are sent in this mode too, at the same speed.
* **4** - [simple list of values](#simple-list-of-values) (115200 bps) for data loggers and your own projects.

Mode 2, the old raw-NMEA GPS bridge, was removed in v68: the receiver now runs the binary UBX protocol, so there is no NMEA stream to pass on.

In mode 3 the firmware talks to a Vaisala **OIF411** electro-chemical (ECC) ozone instrument, decodes its readings, and computes ozone partial pressure and ppbv (Section 12b). For accurate results:
* Use an RPM411 for pressure (`pressureMode = 1`): the pump efficiency and the background current are corrected with it.
* [Prepare the solutions](#preparing-the-solutions-for-the-ozone-sensor) that belong to your ozone sensor: 1 % KI with full buffer for the SPC-6A, 0.5 % KI with half buffer for the EN-SCI.
* Fill the cathode with exactly 3.0 cm3 of its solution first, wait 2 minutes, then the anode with 1.5 cm3 of the anode solution.
* Measure the time the pump needs for 100 ml of air and enter it as `ozonePumpTime`.
* Let the background current settle while the sensor draws air through the ozone-destruction filter and enter it as `ozoneBackgroundCurrent`. WMO/ASOPOS recommends below 0.05 uA.
* Enable the Data Recorder to log the full OIF411 telemetry.

The pump efficiency table is the one of Komhyr (1986) for the SPC-6A with 3.0 cm3 of cathode solution, recommended by WMO/ASOPOS 2.0.

### Preparing the solutions for the ozone sensor

An ECC sensor has two chambers. The **cathode** gets a weak solution of potassium iodide (KI) with potassium bromide and a phosphate buffer, which keeps it neutral. The **anode** gets the same solution saturated with KI. If the manual of your sensor gives other amounts, follow the manual.

**What you need:** the salts below in reagent grade (about 150 g of KI in all), water distilled at least twice, a scale that shows 0.01 g, a measuring flask of 1 litre, a dark bottle of 1 litre, a bottle of 100 ml, and two syringes of 5 ml: one is only for the cathode, the other only for the anode. The recipe is the one of Komhyr (NOAA Technical Memorandum ERL ARL-149, 1986) and of WMO/GAW report 201, table 2-2.

**Cathode solution**, amounts for 1 litre:

| Solution | For | KI | KBr | NaH2PO4 · H2O | Na2HPO4 · 12 H2O |
| --- | --- | --- | --- | --- | --- |
| **1 % KI, full buffer** (SST1.0) | SPC-6A | 10 g | 25 g | 1.25 g | 5.0 g |
| **0.5 % KI, half buffer** (SST0.5) | EN-SCI | 5 g | 12.5 g | 0.625 g | 2.5 g |
| 1 % KI, 1/10 buffer (SST0.1) | stations of NOAA | 10 g | 25 g | 0.125 g | 0.50 g |

The phosphates are sold with different amounts of crystal water, so read the label. For the same effect replace

* 5.0 g of Na2HPO4 · 12 H2O with 3.74 g of Na2HPO4 · 7 H2O, 2.49 g of Na2HPO4 · 2 H2O or 1.98 g of the anhydrous salt,
* 1.25 g of NaH2PO4 · H2O with 1.41 g of NaH2PO4 · 2 H2O or 1.09 g of the anhydrous salt.

1. Pour 500 ml of the water into the measuring flask.
2. Add the salts in the order of the table. Shake after each one until it is dissolved completely.
3. Fill up with water to exactly 1000 ml and shake again.
4. Pour the solution into the dark bottle and write the type and the date on it.

One flight takes about 15 ml of it: 3 ml and 2 ml more for storage a few days before, 5 ml for rinsing and 3 ml on the day of the flight. If you make less than a litre, the buffer salts are the difficult part: 250 ml of the half buffer need only 0.16 g of NaH2PO4 · H2O.

**Anode solution:**

1. Pour 50 ml of the finished cathode solution into a bottle of 100 ml.
2. Add 125 g of KI and shake for a few minutes. The bottle gets cold while the salt dissolves.
3. Let it warm up to room temperature and shake once more. Undissolved crystals have to remain at the bottom: they show that the solution is saturated. If none are left, add more KI.
4. For filling take only the clear liquid above the crystals. A flight needs about 3 ml.

**First filling, 3 to 7 days before the flight** (up to 3 weeks is fine):

1. Run the sensor for 10 minutes on air without ozone. The motor should take less than 115 mA (SPC-6A) or 100 mA (EN-SCI).
2. Lead air with much ozone, more than 10 ppm, through the tubes, the pump and the empty cathode chamber for 30 minutes, then air without ozone for 5 minutes.
3. Put 3.0 ml of the cathode solution into the cathode chamber.
4. Wait 2 minutes, so that the bridge between the chambers soaks it up. Then put 1.5 ml of the anode solution into the anode chamber.
5. Run 10 minutes on air without ozone, 10 minutes with so much ozone that the cell gives 5 μA, and 10 minutes without ozone again.
6. Add 2 ml to the cathode, connect the two wires of the cell with each other and keep the sensor in a dark, cool place.

**On the day of the flight:**

1. Pour both chambers out. Rinse the cathode with 5 ml of fresh cathode solution and pour that out, too.
2. Put in 3.0 ml of fresh cathode solution and 1.5 ml of fresh anode solution, and disconnect the wires from each other.
3. Run 10 minutes on air without ozone. The current should be below 0.05 μA now.
4. Run 5 minutes at 5 μA, then on air without ozone again. Within the first minute the current has to fall by at least 80 %. After 10 minutes note it: this is the `ozoneBackgroundCurrent`.
5. Measure the time for 100 ml of air five times. The mean is the `ozonePumpTime`.

**Keeping and handling:**

* Keep both bottles closed, in the dark and at 20 to 25 °C. Make new solutions after a few months, and at once if one turns yellow, which is iodine.
* Do not mix up the syringes. A trace of the anode solution in the cathode spoils the measurement. Rinse them with distilled water after use.
* Do not change the type of solution within a series of flights. The same sensor shows about 5 % more ozone with 1 % KI and full buffer than with 0.5 % KI and half buffer.
* Wear gloves and safety glasses. The salts are not very dangerous, but the solutions sting in the eyes and iodine leaves brown stains.

Sources: W. D. Komhyr, *Operations handbook - ozone measurements to 40-km altitude with model 4A ECC ozonesondes*, [NOAA Technical Memorandum ERL ARL-149](https://repository.library.noaa.gov/view/noaa/22832), 1986, appendix B; *Quality assurance and quality control for ozonesonde measurements in GAW*, [WMO/GAW Report No. 201](https://acd-ext.gsfc.nasa.gov/anonftp/acd/shadoz/nletter/GAW_201.pdf), 2013, table 2-2, section 4.6 and annex A. The amounts for other hydrates are calculated from the molar masses.

### Simple list of values

In mode 4 the port sends plain text: one line of `name=value` pairs, separated by a semicolon and a space.

```
Tair=4.44C; Trh=9.41C; RH=56.0%; Tdew=-3.6C; Prpm=1000.79hPa; Psea=1017.30hPa; Trpm=24.0C; Tmcu=23.0C; Tref=25.0C; refHeatPwr=0%; humHeatPwr=10%; Ubat=3.00V; Rair=1077.86ohm; Rrh=983.15ohm; Crh=47.367pF; lat=52.22970; lon=21.01220; alt=137.9m; up=47137s; state=ok
```

A [weather station](#weather-station) sends a line every `xdataListInterval` (default 1000 ms); 500 ms gives two lines per second as long as no RPM411 is fitted, because a measurement takes 0.4 s, and 0.6 s with one. In flight the radio comes first, so a line comes about every 3 s, and none during a long transmission. **A value that is not available at the moment is left out**, so look for the names and not for the position in the line.

| Name | Meaning |
| --- | --- |
| `Tair` | air temperature |
| `Trh` | temperature of the humidity sensor, which is kept a little warmer than the air |
| `RH` | relative humidity of the air |
| `Tdew` | dew point |
| `Prpm` | pressure at the sonde, measured by the RPM411 |
| `Psea` | the same reduced to sea level (altimeter setting, QNH); weather station only |
| `Pgps` | pressure computed from the GPS altitude; in flight, without a working RPM411 |
| `Trpm`, `Tmcu`, `Tref` | temperature of the RPM411, of the processor and of the board next to the reference resistors |
| `refHeatPwr`, `humHeatPwr` | power of the reference heater and of the humidity sensor heater, in percent of the maximum |
| `Ubat` | battery voltage |
| `Rair`, `Rrh`, `Crh` | raw values for a calibration of your own: resistance of the two temperature sensors and capacitance of the humidity sensor, before any correction |
| `lat`, `lon`, `alt` | position in degrees and altitude above sea level |
| `sats`, `climb` | satellites in use and vertical speed; only while the GNSS receiver is on, `climb` only in flight |
| `up` | time since power-on |
| `state` | `start`, `check` (start-up check or cleaning, the humidity sensor is hot), then for a station `gps` (finding its position), `cooling` (the sensor cools down after a cleaning) and `ok`, for a flight `ground`, `ascent`, `descent` and `landed` |
| `fault` | only when there is one: `boom` (sensor boom), `check` (the start-up check or calibration failed), `rpm411` or `battery` |

Reading it takes a few lines, for example in Python with [pyserial](https://pypi.org/project/pyserial/):

```python
import serial

for line in serial.Serial('/dev/ttyUSB0', 115200):
    values = dict(item.split('=', 1) for item in line.decode('ascii', 'ignore').strip().split('; ') if '=' in item)
    print(values.get('Tair'), values.get('RH'), values.get('Psea'))
```

Ground Control understands this list as well, so its dashboard also works in mode 4.


## Weather station

A sonde that has done its flight still has a very good thermometer, hygrometer and, with an RPM411, barometer. In the weather station mode it stays in one place, measures and sends an APRS weather report every 10 minutes, or only prints the values on the cable. Choose the *Weather station* profile in the Firmware Builder, or set `weatherStationMode = true` (Section 10b). The other radio modes and everything that belongs to a flight are off.

**Reports.** Every `stationReportInterval` (default 600 s) the station sends the averages of the last minute, on all frequencies of `aprsFreqTable`. Each interval is changed by a random time of up to `stationReportSpread` (default 30 s), so that two stations do not keep talking over each other. A report looks like this:

```
!5213.78N/02100.73E_.../...g...t037h84b10148 U=2999mV  NFWv78
```

It means 37 F (2.8 C), 84 %RH and 1014.8 hPa at sea level; the dots stand for the wind, which the sonde cannot measure. A value that is not known is left out. With `aprsEnable = false` the radio stays silent.

**The first minutes.** The first report goes out two to four minutes after power-on, or as soon as the position is known. If there is no position after one interval (indoors, or with a jammed GPS), the station sends the readings as an APRS status report (`No GPS fix ...`), which does not appear on maps, and changes to weather reports once it knows where it is. It shows that the radio works, but the temperature and the humidity may be missing, because the sensor is still warm from the start-up check. The next one follows as soon as it can be complete.

**Setting it up:**
1. *Place.* Outdoors, about 1.5 m above grass, in a ventilated radiation shield that keeps the sun and the rain away. Without a shield the temperature is several degrees too high in the sun; the sunlight correction works only in flight. Let the boom hang free and keep it away from anything that melts or burns: cleaning heats the humidity sensor to about 138 C.
2. *Position.* With the GNSS receiver on, the station averages its altitude for two minutes and then switches the receiver off. Eight metres of altitude error make 1 hPa of sea-level pressure, so for an exact pressure set `gpsOperationMode = 0` and enter `gpsLat`, `gpsLong` and `gpsAlt` by hand, with the altitude from a topographic map.
3. *Radio.* Set your callsign, the SSID (13 is usual for a weather station) and the APRS frequency of your region in Section 7.
4. *Calibration.* Use the factory calibration. With the NFW one, run the automatic calibration once indoors, enter `mainTemperatureScale`, `extHeaterTemperatureScale` and `drySensorCapacitance` by hand and switch it off: it takes the air at power-on for `environmentStartupAirTemperature`, and would do so after every power cut.
5. *Power.* On two AA cells a station lasts a day or two, so for a permanent one use a 3 V supply. It needs about 0.1 A, and up to 0.6 A for a minute while the sensor is cleaned. Bridge the pads of the button and leave `buttonMode = 0`, then the station starts by itself after a power cut. With the cable port off (`xdataPortMode = 0`) it measures only for two minutes before each report, which saves the battery.

**Cleaning.** A humidity sensor left outdoors collects water and dirt and starts to read too high. The station heats it to about 138 C for 30 s, like the start-up check does, at least every `stationReconditioningHours` (default 24, `0` = never). It does so earlier when the sensor stays wet: after 30 minutes above 102 %RH or 3 hours above 97 %RH, and if that does not help, again after 2, 4 and then every 8 hours. The heat disturbs the readings, so the temperature is left out for 3 minutes and the humidity for 5. Reports every 10 minutes stay complete.

**Status LED.** A short flash every 5 s: green - all is well, orange - the position is not known yet, red - a fault (sensor boom, RPM411, start-up check or low battery).

**Left alone.** If the program ever hangs, a hardware watchdog restarts the station within about half a minute, and `autoResetEnable` restarts it every 7 days. Both keep the NFW calibration.


## Flight computing and recovery

### Flight detection and burst

The flight computer (Section 21) tracks minima/maxima and detects the flight, burst and landing phases.

* **Launch:** the sonde is **`flightStartClimbThreshold`** (default 300 m) above the launch site for five consecutive fixes. This works at any elevation and ascent rate, including slow solar / zero-pressure balloons. The altitude of the site is taken 15 s after the first fix (`flightBaselineSettleTime`), because the first altitudes after a cold start can be 100-200 m off, and again whenever the sonde has stayed at one altitude for 5 minutes. So you can switch it on at home and drive to the launch site. If the drive leads over a hill, or the GPS altitude is badly off, a launch may be declared too early. It is called off when the sonde then stays at one altitude, less than 800 m up, for 10 minutes.
* **Burst:** the altitude is more than `burstDetectionThreshold` (default 800 m) below the highest point of the flight. If the sonde climbs above that point again, it was a GPS error, and the burst is called off.
* **Landing:** after the burst, the sonde has stayed at one altitude for 2 minutes, no matter how high the place is. If there is no fix on the ground, it counts as landed when it must have come down: 5 minutes after the last fix, and longer if that was high up. Both heaters then switch off.

All this uses the altitude from the GPS. While the GPS has no fix, or a [doubtful one](#jamming-and-spoofing), the pressure of an RPM411 takes its place, so burst and landing are found without a GPS too.

A sonde that restarts in the air, above 6000 m, continues with the flight. After a landing it is ready for the next one: a climb of 800 m starts it.

### Low-altitude fast-TX

After a burst, once the sonde descends below `lowAltitudeFastTxThreshold` (default 1000 m), it switches to maximum-rate transmissions at 100 mW for `lowAltitudeFastTxDuration` (default 8 min) to capture as many low-altitude fixes as possible for recovery. It sends every enabled mode out of Horus V3, Horus V2, APRS and the NFW Sounding Protocol, on its first frequency. The threshold is a height above sea level, not above the ground, so raise it if you fly over high terrain. The sensors, the XDATA port and the flight computing keep working meanwhile. Set it to 0 to disable. Section 20, RSM4x4 / RSM4x5 only.

### Private landing (RSM4x4 / RSM4x5, off by default)

**Not recommended - please read before using.** With `privateLandingModeEnable` on (Section 20b), the sonde watches for the end of the flight: when it has been above `privateLandingAltitudeThreshold` (default 3500 m), has burst and comes down below that altitude, every enabled mode stops using its normal frequency (or frequency table) and transmits only on its single private frequency (`horusV3PrivateFreq`, `horusPrivateFreq`, `aprsPrivateFreq`, `pipPrivateFreq`, `rttyPrivateFreq`, `morsePrivateFreq`). This keeps the touchdown spot off public tracking maps. It stays that way until power-off, unless the sonde climbs on, because then the burst was a GPS error.

For almost everyone a far better approach is to clearly label the payload as harmless research equipment with a short "reward if returned" note and your contact details, so finders return it to you. Reserve private landing for the rare, marginal situations where that genuinely is not enough (to avoid stealing the payload as an example). The feature is RSM4x4 / RSM4x5 only.

### Data Recorder

When enabled (`dataRecorderEnable`, Section 24), the sonde sends extended diagnostics as dedicated Horus V3 pages every `dataRecorderInterval` (default 5 min). GNSS, the sensor boom and the RPM411 are refreshed between pages so each carries fresh data. The ASN.1 format allows 4 named fields per packet, so five pages carry the flight diagnostics (RSM4x2 / RSM4x1 skip the two M10-only GNSS pages B and C, sending three):
* **Page A - GNSS diagnostics:** `gpspwr` (power/tier), `pdop` (position DOP), `resets` (receiver reset counter), `ubxerrs` (rejected config messages / NAKs; frame-checksum errors are not counted, as they are mostly UART-overrun noise on the slower RSM4x2).
* **Page B - GNSS integrity (RSM4x4 / RSM4x5 only):** `jamlvl` (0-255 raw CW jamming indicator), `spoofing` (what the receiver itself has noticed) and `integrity` (the warning described in [jamming and spoofing](#jamming-and-spoofing)). The u-blox 6 on RSM4x2 / RSM4x1 reports neither of the first two, so this page is not sent there; the warning works there as well and is in the APRS comment and in Ground Control.
* **Page C - satellite counts (RSM4x4 / RSM4x5 only):** `gpscount`, `galcount`, `beicount`, `glocount` - the satellites actually used in the fix per ranging constellation, from UBX-NAV-SAT (an inactive constellation reads 0). The single-constellation u-blox 6 does not report these, so this page is not sent on RSM4x2 / RSM4x1.
* **Page D - flight statistics:** `flying`, `burst`, `hmax` (max altitude, m), `vmax` (max horizontal speed, km/h).
* **Page E - thermal / heater:** `radiotemp` (Si4032 die temp), `rpmtemp` (RPM411 internal temp), `extpwr` (humidity module heater power, 0-500), `refpwr` (reference heater, 0 = off to 3 = high).

When the XDATA port is in OIF411 mode, two further pages (F ozone pump, G OIF411) carry the ozone telemetry. `dataRecorderFlightNoiseFiltering` collects the maxima (height, speed, climb and fall rate) only after liftoff, so a GPS error on the ground cannot get into them.

The Data Recorder runs on **both** board revisions (the older RSM4x2 fits it because that build uses LTO). The older APRS-comment data recorder and its standalone decoder have been retired in favour of this Horus V3 format.


## Receiving a sounding

The *Sounding Protocol* section of the Sounding Software receives the [NFW Sounding Protocol](#nfw-sounding-protocol-rsm4x4--rsm4x5), shows the flight live and calculates what weather services calculate from a sounding. No program has to be installed: the page works the RTL-SDR over WebUSB, and the signal is decoded in the browser.

### What you need

* **RTL-SDR** with an R820T, R828D, R860, FC0013 or E4000 tuner, for example an RTL-SDR Blog V3 or V4.
* **Chrome or Edge** on a computer or an Android phone. Saved soundings and sessions of others open in every browser.
* **A vertical antenna for the 70 cm band** (430-440 MHz) in the open. A quarter-wave ground plane with an element of 16.4 cm and four radials of 17.2 cm covers the whole band, so the frequency of the sonde can be chosen freely. Add a preamplifier next to it when the cable is long.
* **A driver that lets the browser in.** Windows needs WinUSB (with [Zadig](https://zadig.akeo.ie)). On Linux the TV driver has to release the stick, the rules of the package `rtl-sdr` do that. macOS and Android need nothing.

The guide *Set up the receiver* shows it step by step.

### From the ground check to the landing

1. Compile the firmware with the protocol enabled, open *Sounding Protocol* and set the same frequency under *Receiver*.
2. *Connect receiver* and choose the RTL-SDR. When the carrier is off, by the oscillators of the sonde and of the stick, the page finds it within ±40 kHz.
3. Enter the characters of the verification. The [session](#sessions) starts and its code appears.
4. Switch the sonde on and wait for the green light. The launch is recognised automatically, and so are the burst and the landing.
5. Let the page run during the flight. When the computer sleeps, it receives nothing.
   When the signal gets weak, the receiver uses what it knows from the frames before: about 70 of the 111 bytes of the next one. Therefore it hears a sonde that it has received already about 1 dB further into the noise than a new one.
6. Export the sounding under *Data*.

| Tab | Shows |
| --- | --- |
| Overview | present values, skew-T log-p diagram, hodograph, flight data, and the analysis: parcels, indices, wind and shear, characteristic levels, inversions, standard pressure levels |
| Plots and numbers | temperature, humidity, pressure, altitude, speed and ozone against the time, and the inside of the sonde: temperatures, heaters, battery, corrections, satellites |
| Vertical profiles | temperature, dew point, humidity, wind, vertical speed and ozone against the altitude, ascent or descent |
| Map | track with launch, burst and landing, quality of the position |
| Receiver | spectrogram, frequency, gain, correction, bias tee, signal-to-noise ratio, repaired bytes, statistics |
| Radiosonde | state of the sonde, power budget with the operating time left, temperatures, heaters, raw readings of the sensors, transmissions and settings |
| Data | export, session, opening of files |

The question marks explain every quantity, with values to compare. *Simulated flight* shows the section without a receiver. It is a recording of the firmware in a simulator, processed like a received one.

### Sessions

The received frames are stored on the server too, so that a closed tab or a crashed computer does not cost the flight. This is on by default and can be switched off under *Data*. The session has a code of 12 characters.

* **Live on another device.** Enter the code under *Open a session or a file*, or open the link from *Copy link*. New frames appear about 2 s after their reception.
* **Two receivers.** Frames of the same sonde are merged by their number. So a sounding received in part at two places becomes one: open the session or the file of one in the browser of the other.
* **Interruptions.** Without a connection the frames are collected in the browser and sent later. After a reload the page offers to resume.
* **Who can see it.** Everybody with the code, and the frames contain the callsign and the position. Only the browser that began the session can add to it.
* **Limits.** 60,000 frames for a session, more than 16 hours. The sessions stay on the server until its operator deletes them.

### How the values are made

* **Levels.** Every frame of the ascent whose position the sonde trusts is one level. Temperature and humidity are measured up to a second before the frame, and at 5 m/s that is 5 m. The page puts the altitude, the pressure and the wind to the moment of the measurement.
* **Wind.** GPS measures the movement of the sonde, and it swings under the balloon by several m/s. A mean over the time removes the swinging together with the thin layers. The page describes wind, balloon and sonde as a pendulum with drag and finds the wind that fits the measured velocities best (Kalman filter forwards, smoother of Bryson and Frazier backwards). The length of the suspension follows from the period of the swinging above 12 km, 14.9 s for 55 m or 11.0 s for 30 m, or you can enter it under *Profiles*. Until it is known, 30 m is assumed. The wind belongs to the height of the balloon, which is what carries the sonde. In simulated flights with known wind the error was:

  | rms error of the wind vector | Altitude | Mean over time | This method |
  | --- | --- | --- | --- |
  | 55 m, a frame every second | 0-12 km | 1.63 m/s | 1.00 m/s |
  | | 12-30 km | 1.34 m/s | 0.65 m/s |
  | 55 m, with the pauses for other modes | 0-12 km | 1.87 m/s | 1.06 m/s |
  | | 12-30 km | 1.68 m/s | 0.77 m/s |
  | 30 m | 0-12 km | 1.23 m/s | 1.01 m/s |
  | | 12-30 km | 1.04 m/s | 0.65 m/s |
  | Descent | 0-12 km | 1.17 m/s | 0.51 m/s |
  | | 12-30 km | 1.46 m/s | 0.94 m/s |
* **Parcels and indices.** Pseudoadiabatic ascent with the virtual temperature. The mixed layer is the lowest 100 hPa, the most unstable parcel is looked for in the lowest 300 hPa. Tropopause as defined by the WMO, storm motion and helicity after Bunkers et al. (2000). Compared with [MetPy](https://unidata.github.io/MetPy/) on 45 official soundings: K index, totals, shear, storm motion, helicity, SWEAT and the most unstable level agree within 0.02 of their units, the lifted index within 0.07 °C, the condensation level within 0.5 hPa, precipitable water within 0.6 mm and CAPE within about 3 %.
* **An incomplete flight.** When the first frame came from the air, there is no value of the ground. The page says so and leaves out everything that needs one: the surface parcel, shear and helicity, the height above the ground. What the received layers allow is still calculated, but nothing is interpolated over a gap of more than 1 km.

### Export

| Format | Content |
| --- | --- |
| JSON | all received frames, unchanged, with the time and the quality of the reception. Can be opened on the page again |
| CSV | one line per frame: measurements, raw readings, position, wind, reception |
| BUFR | WMO template 3 09 057, a high-resolution ascent as the weather services exchange it. Read back with ecCodes, the values are those of the page |
| SHARPpy | ascent profile for the analysis program SHARPpy |
| KML | track for Google Earth |

The numbers of the station and the instrument types in the BUFR message are left open, because this sonde has none.


## Power management

* **Battery protection** (Section 13): `vBatWarnValue` raises a warning; `batteryCutOffVoltage` powers the sonde off, once the battery has been below it for 10 s, to protect the cells (important for NiMH, which can be damaged below 0.8 V/cell; set 0 for Li or maximum runtime).
* **Watchdog.** If the program hangs, a hardware watchdog restarts the sonde. In the air it transmits again within two minutes, after the start-up checks. The NFW calibration is not repeated, see [Temperature calibration](#temperature-calibration).
* **Processor, radio and LEDs:** the processor sleeps whenever it waits, except during a transmission, which takes about 5.5 mA off its consumption. In simulated flights that is 38% of the time with the default settings and 85% with a packet every minute and `sensorBoomPowerSaving`. The radio sleeps between transmissions, and the LEDs turn off above `ledAutoDisableHeight`.
* **Sensor boom** (`sensorBoomPowerSaving`, Section 15): the boom is read right before every transmission, and in between only when the data is older than `sensorBoomPowerSavingInterval`. If this interval is not shorter than that of the transmissions, it is one reading per packet instead of several, and the packets are just as accurate. While the humidity module is heated the boom is read at least every 30 s, because its heater is regulated by these readings.
* **GPS savings:** see [GNSS](#gnss), mode 2.
* **After landing** the heaters of the sensor boom switch off.
* **Post-landing ultra power-save** (`ultraPowerSaveAfterLanding`, RSM4x4): 20 minutes after landing the GPS and all the sensors switch off too, and the sonde transmits only the last position over Horus + APRS every 3 minutes, maximising battery life before recovery. There is no way back from it, so it waits while the GPS position is doubtful or the air is colder than -40 C: the sonde may still be in the air then.
* **Auto-reset** (`autoResetEnable`, default 7 days): periodically resets the MCU during long stationary deployments to avoid any long-uptime issues.
* **Estimated power draw** (Firmware Builder, RSM4x4): the *Power management* section shows a rough current draw at 3 V across the factory battery terminals for the current settings - the ~400-600 mA humidity-check / zero-RH calibration spike in the first minute after power-on, and the average in-flight draw built up from the base PCB (~48 mA) plus each enabled subsystem (RPM411, sensor boom, humidity and reference heating, GPS mode). The radio's ~75 mA transmit draw is listed separately, as it is only pulled during each packet. These are guide figures, not a spec. They were measured before the processor started to sleep, so the real draw is a few mA lower.


## Final words

If something here is unclear or missing, the per-line comments in [`CONFIG.h`](../rs41-nfw_sonde-firmware/CONFIG.h) are the authoritative reference, and the [Sounding Software](../README.md#rs41-nfw-sounding-software) explains each option inline. Questions and suggestions are welcome in the repository Issues tab. Clear skies and happy flights.

# RS41-NFW

**New firmware for the Vaisala RS41 radiosonde, for [all of its revisions](./hw/README.md#older-vs-newer---how-do-i-know-which-one-im-holding-now).** It turns a sonde found after its flight into an instrument for atmospheric soundings, a balloon tracker, a weather station or a radio beacon. The original sensors work with their factory calibration.

<p align="center"><a href="https://nfw.flada.ovh"><img src="./fw/photos/sounding-software.jpg" alt="The page nfw.flada.ovh with a model of the radiosonde" width="800"></a></p>

> [!TIP]
> ## 🎈 Start at [nfw.flada.ovh](https://nfw.flada.ovh)
> Everything happens there, in the browser: no Arduino IDE, no toolchain, no flashing program. **The instructions are there as well**, as animated 3D guides and descriptions next to every option. You don't need to read the documents in this repository.

| | |
| --- | --- |
| **[Firmware Builder](https://nfw.flada.ovh/#builder)** | Choose the board, set the options, compile, and flash the sonde with an ST-Link. A factory-locked sonde is unlocked on the way. |
| **[Ground Control](https://nfw.flada.ovh/#ground-control)** | Check the sonde over a serial cable before the flight, and change its settings. |
| **[Sounding Protocol](https://nfw.flada.ovh/#sounding)** | Receive a sounding with an RTL-SDR: profiles, skew-T, wind and export while the sonde is flying. |
| **[Guides](https://nfw.flada.ovh/#guides)** | Open the case, connect the wires, prepare the launch, set up the receiver, step by step. |

You need an RS41, an ST-Link and Chrome or Edge on a computer. The rest of this page is for reference. Click a line to open it.

## Firmware features

<details>
<summary><b>What the firmware can do</b></summary>

* **Full support for ALL** RS41 versions (eg. `RSM421`, `RSM412`, `RSM414`, `RSM424`, `RSM425`), including the old and new ones with the '4' at the end of the PCB model
* **For current, up-to-date list of features, please refer to the [firmware builder at nfw.flada.ovh](https://nfw.flada.ovh), which lists all available features, together with guides and descriptions.**
* Multiple, customizable transmission modes
    * [**Horus Binary 4FSK v3**](https://github.com/xssfox/horusbinaryv3)
        * One of the most efficient radio modes for HAB and other simple telemetry designs, allows for decoding of very weak signals
        * Multi-QRG operation (a list of frequencies, every packet is sent on each of them)
        * User can specify any payload callsign without requesting for ID number, additional sensor fields can be sent easily. Encoder provided by Mark VK5QI.
    * [**Horus Binary 4FSK v2**](https://github.com/projecthorus/horusdemodlib/wiki)
        * One of the most efficient radio modes for HAB and other simple telemetry designs, allows for decoding of very weak signals
        * Multi-QRG operation (a list of frequencies, every packet is sent on each of them)
    * **APRS**
      * 1200 baud AFSK, achieved by FSK switching in a precisely tuned loop (very good performance). A bit is one period of 1200 Hz or two of 2400 Hz, which receivers made for the usual 1200 and 2200 Hz decode as well
      * Many config options, including HAB tracker and WX station reporting formats, symbol and overlay, SSID, digi, several frequencies etc. The destination address is `APRNFW`, the tocall registered for this firmware
    * RTTY
        * Customizable 45, 75 and 100 baud rates, also other available
        * Customizable tone spacing as a multiple of 270Hz, default 540Hz
        * Data bits (7 or 8) and stop bits (1, 1.5 or 2) customizable (default 7N2)
        * Compliant with UKHAS format. Provided by OM3BC
    * Morse code (CW)
        * Customizable wpm speed and dot length
        * Compliant with UKHAS format
    * PIP
        * Beacon operation, transmitting short beep with a specified interval
    * [**NFW Sounding Protocol**](./fw/OPERATION_MANUAL.md#nfw-sounding-protocol-rsm4x4--rsm4x5) (RSM4x4 / RSM4x5)
        * For atmospheric soundings: one frame per second with all measurements, the raw values of the sensors, position, velocity and state of the sonde
        * GFSK at 4800 bit/s with Reed-Solomon error correction, like the signal of the original radiosonde
        * Received in the browser with an RTL-SDR, see [Sounding Protocol](https://nfw.flada.ovh/#sounding)
* Thorough support of RS41 hardware, including GPS, radio, power circuitry, heaters etc., timers ...and:
* **Precise atmospheric measurements from the original silver sensor boom** - external air **temperature** and **relative humidity**, read through hardware timers with custom correction algorithms, using **factory calibration** data, for fast, low-noise output!
* **Usage of original Vaisala sensor stalk calibration data** - allows to reproduce readings 1:1 of what you see when you receive one! This is the default and recommended mode. It comes from SondeHub, from the sonde itself before you flash it, or from a file. Only if none of them is possible, let the sonde calibrate itself at the start (NFW calibration, less accurate, on all boards)
* **Corrections known from professional soundings** - heating of the temperature sensor by sunlight and by the airflow, slow response of the humidity sensor in the cold, dependence of the humidity sensor on air pressure, the ground-check factor of the RPM411 and its error in thin air
* **Simple usage** of sensor boom - just type in the serial number in the sounding software and the firmware will be compiled ready-to-launch, without the need for any hard calibration procedures!
* Automatic calibration modes - **temperature check**, **humidity check** and reconditioning - all automatic to ensure best accuracy
* **Onboard pressure sensing** via the original Vaisala **RPM411** BARO-CAP board (RS41-SGP), computed from its raw counts and factory coefficients, or pressure computed from the GPS altitude and the measured air temperature when no sensor is fitted (RS41-SG approach)
* **Intelligent GPS management** - automatic constellation, power and tracking optimisation, u-blox Super-S, and a radio-silence cold-start booster on all boards. RSM4x4, together with the NFW algorithms, performs very well for a tracker of this size
* **Resistance to GPS interference** - positions that cannot be true are recognised and left out, and the firmware follows the flight with the pressure sensor until the GPS position is correct again
* **GPS-clock synchronised scheduler** - every transmission mode fires on a precise, configurable time slot aligned to the top of the hour
* Detailed in-built **debugging** features via LED status and serial messages
* Onboard **button** allowing user to shutdown the sonde
* **Safety features**, including a GPS watchdog, battery voltage protection, sensors defrosting and condensation prevention, system reset watchdog
* **Power saving** features, including GPS power management (together with powersaving modes and OFF mode for stationary use cases), flight modes, after-landing powersave and advanced heating algorithms.
* **User-friendly** firmware and IDE allow users to easily customize the device operation
* **Weather station mode** for a sonde that stays in one place - APRS weather reports at a set interval, averaged readings, pressure reduced to sea level, automatic cleaning of the humidity sensor ([how to set it up](./fw/OPERATION_MANUAL.md#weather-station))
* **Settings kept in the sonde** (RSM4x4 / RSM4x5) - change callsigns, frequencies, the factory calibration and everything else over the cable from Ground Control, without compiling and flashing again ([how it works](./fw/OPERATION_MANUAL.md#settings-kept-in-the-sonde-rsm4x4--rsm4x5))
* **NFC** (RSM4x4 / RSM4x5) - hold a phone to the sonde to open a page with its state, readings, position, last flight, settings and firmware build. It also shows your message to the person who finds the sonde. You need no app and no cable ([how it works](./fw/OPERATION_MANUAL.md#nfc-rsm4x4--rsm4x5))
* **Simple list of values** on the serial port (`Tair=20.1C; RH=45.3%; ...`), once or twice a second, for data loggers and your own projects
* Fox hunting mode, with CW and FM audio beacons
* Flight controlling algorithms, including the ability to rapidly send packets when below a set altitude, to capture the lowest frames on descent
* Support for extending hardware capabilities, including **XDATA port**, which allows usage of Sounding Software or external XDATA instruments (ozone interface)
* **Complete soundings** - ground station in the browser with an RTL-SDR: live profiles, skew-T and hodograph, wind without the swinging of the sonde, stability indices, export to BUFR and other formats ([how it works](./fw/OPERATION_MANUAL.md#receiving-a-sounding))
* **Atmospheric ozone sounding** with the Vaisala **OIF411** ECC instrument over the XDATA port - full telemetry decoded and transmitted to ground
* **Data Recorder** - extended diagnostic telemetry (GPS quality, flight statistics, thermal/heater state) sent as extra Horus V3 pages at a set interval
* Dedicated **[RS41-NFW Sounding Software](#rs41-nfw-sounding-software)** ([nfw.flada.ovh](https://nfw.flada.ovh)) - **firmware builder, ground control and 3D guides in the browser**, so no Arduino IDE or toolchain setup is needed!
* And many many more... (open the firmware builder in NFW Sounding Software to get an idea of all the available features)

</details>

## RS41-NFW Sounding Software

<details>
<summary><b>What is on nfw.flada.ovh, in detail</b></summary>

### Firmware Builder
Builds a ready-to-flash `.bin` without any local toolchain (no Arduino IDE, no STM32 core, no libraries).

* **Firmware source** - fetch the latest firmware straight from this GitHub repository.
* **Board selection** - pick `RSM4x4 / RSM4x5` (STM32L412) or `RSM4x2 / RSM4x1` (STM32F100). The main differences between them (GPS module, power draw, radio modes) are listed there, so you know what your board supports before you build - I really recommend only to use the new RS41 revisions if possible.
* **Profiles** - one click sets up everything that depends on the use: a flight with the best data, a flight with a long endurance or a weather station. Your callsigns, frequencies and calibration stay as they are, the changed settings are marked, and *Undo* brings the previous ones back.
* **Guided configuration** - every firmware option from `CONFIG.h` is exposed as a form with tons of manuals and guides. Irrelevant options hide themselves based on the board and your other choices. Press `/` to search for a setting.
* **Time slots** - a picture of the current minute shows when each mode transmits with your settings, and warns when the packets need more time than there is.
* **Online compile** - one click compiles your configuration fast on the server. When it finishes, you **flash it in the browser** or download the compiled `.bin`, and you can also **Save settings** to reload later.
* **Settings file (local only)** - save the whole configuration to a small text file and load it back later, all in the browser. The file is generated and parsed on your machine and never uploaded, so a configuration you share stays yours. Handy for keeping a per-sonde profile or reusing a known-good setup.
* **Flashing** - after a successful build the page shows exactly what to do next: **flash from your browser** (Chromium WebUSB) with your ST-Link, flash the `.bin` with [OpenOCD](./fw/FLASHING.md) (cross-platform terminal commands auto-matched to your MCU), or with [STM32CubeProgrammer](./fw/FLASHING.md) (Windows/Linux GUI)

### Ground Control
Connects directly to the sonde over USB (to the sonde's XDATA UART pins) and turns the pre-flight routine into a clear checklist. It uses the browser **Web Serial API**, so it runs in a Chromium-based browser (Chrome / Edge) with no driver or app to install. <br>
If you don't know how to connect the sonde to your computer via serial adapter, check the [serial connection guide](./fw/FLASHING.md#connecting-the-serial-interface-to-the-sonde).

* **Ground check** - what the sonde is doing now and what to do next, from switching it on to *Ready for launch*, with a list of everything that is checked and the cause when something is wrong.
* **Sensors, power, GPS and radio** - charts with the exact values under the cursor, raw readings and corrections, heaters, the power budget with the operating time left, a map with the track, satellites of each system, and the transmissions on a waterfall. All readings can be saved as a CSV file.
* **Log and all values** - everything the sonde writes to the serial port, with a filter for warnings and errors, and a searchable list of all values.
* **Firmware settings** (RSM4x4 / RSM4x5) - the settings of the connected sonde, in the same form as in the Firmware Builder. Changes are [saved in its memory](./fw/OPERATION_MANUAL.md#settings-kept-in-the-sonde-rsm4x4--rsm4x5), so you don't have to compile and flash the firmware again.
* **Commands** - check, clean or calibrate the sensors, restart the sonde or switch it off.
* **Simulated flight** - plays a recorded flight, so you can try everything without a sonde.

### Sounding Protocol
Ground station for the [NFW Sounding Protocol](./fw/OPERATION_MANUAL.md#nfw-sounding-protocol-rsm4x4--rsm4x5). You need an RTL-SDR and a Chromium-based browser on a computer or an Android phone. There is no program to install. The [Operation Manual](./fw/OPERATION_MANUAL.md#receiving-a-sounding) describes it in detail.

* **Reception** - the browser decodes the signal itself. It finds the signal even if the frequency is off by up to 40 kHz, uses the previous frames to decode weak ones, and shows the spectrogram, the signal-to-noise ratio and the repaired bytes.
* **Live flight** - present values, profiles, plots, map with launch, burst and landing, raw readings of the sensors, temperatures inside, heaters, the power budget and the settings of the sonde.
* **Analysis** - skew-T log-p diagram, hodograph, CAPE and CIN of three parcels, stability indices, wind shear and helicity, tropopause, inversions, standard pressure levels. Every quantity has an explanation.
* **Wind** - calculated from the movement of balloon and sonde as a pendulum, which removes the swinging and keeps thin layers.
* **Sessions** - the flight is stored on the server under a code. With this code it can be followed live on other devices and opened again later.
* **Export** - WMO BUFR, CSV, SHARPpy, KML and the raw frames.

### Guides
Animated instructions with 3D models that you can turn: the parts of the sonde, how to open the case without damage, its board model and serial number, the RPM411 module, the ST-Link and the serial cable pin by pin, the LED signals, time slots, reading the sonde with a phone, the launch, the receiver with its antenna, and ozone sounding. The *Show me* buttons in the builder and in Ground Control open the matching guide.

</details>

## Documentation

<details>
<summary><b>Manuals in this repository</b></summary>

| | |
| --- | --- |
| [Operation Manual](./fw/OPERATION_MANUAL.md) | How the sonde behaves and how every feature works, transmission modes, accuracy, receiving a sounding |
| [Flashing](./fw/FLASHING.md) | Wiring, and flashing with programs on your computer: OpenOCD, STM32CubeProgrammer |
| [Compilation](./fw/COMPILE.md) | Building on your computer, for those who change the source code |
| [Hardware](./hw/README.md) | The boards RSM425 and RSM414: components, connectors, pins |
| [`CONFIG.h`](./rs41-nfw_sonde-firmware/CONFIG.h) | All settings with comments, always up to date |
| [Licensing](./LICENSING.md) | Which part of the project has which licence |

</details>

## Self-hosting

<details>
<summary><b>Run the Sounding Software on your own server</b></summary>

You don't need this to use NFW, the public instance at [nfw.flada.ovh](https://nfw.flada.ovh) does everything. To run your own copy you need Docker with the compose plugin and a few GB of free disk space (the image contains the whole STM32 toolchain):

```sh
cd rs41-nfw_souding-software
mkdir -p workspace logs          # must be writable by uid 1000
docker compose up -d --build     # http://localhost:5005
```

Then open the page and press **Fetch latest from GitHub** once. After every update of the repository run `docker compose up -d --build` again. Everything the page needs, except map tiles, is served by the container.

Settings (the `environment` section of `docker-compose.yml`):

| Variable | Default | Meaning |
| --- | --- | --- |
| `ALLOW_ZIP_UPLOAD` | `0` | Lets visitors build firmware from their own zip, which means **running their code on your server**. Keep it at `0` on anything reachable from the internet. |
| `ANALYTICS_HEAD` | empty | HTML snippet (for example an Umami `<script>` tag) added to the page. Hosts named in it are allowed by the Content-Security-Policy automatically. |
| `CSP_CONNECT_EXTRA` | empty | More hosts the analytics script may report to, space separated, for example `https://collect.example.com`. |

Good to know when exposing it:
* Put it behind an HTTPS reverse proxy: WebUSB and Web Serial only work on `https://` or `localhost`. Make sure port `5005` itself is not reachable from outside.
* The Content-Security-Policy allows only the page's own scripts and Cloudflare (bot detection and Web Analytics). Cloudflare **Rocket Loader** is not covered, leave it off.
* Every build starts from a clean `CONFIG.h`, so settings never carry over between visitors. A build is reachable only through its random id.
* Every finished build stays in `logs/`, about 200 KB each, in a folder with its date and id: the `.bin`, `CONFIG.h`, the log and the message for the finder. Nothing there is deleted, because a [sonde read over NFC](./fw/OPERATION_MANUAL.md#nfc-rsm4x4--rsm4x5) asks for its build by this id, maybe years later. Include the folder in your backups.
* The [sessions](./fw/OPERATION_MANUAL.md#sessions) of the *Sounding Protocol* section are kept in `logs/soundings`, one text file each, about 0.6 MB per hour of flight. They contain callsign and position, and everybody with the code can open them. Nothing there is deleted either. When all of them together reach 5 GB, or less than 2 GB of the disk are free, no new frames are accepted.

</details>

<details>
<summary><b>Change the page</b></summary>

The page is plain HTML, CSS and JavaScript without a build step, in `rs41-nfw_souding-software/backend/static`:

| File | What it does |
| --- | --- |
| `index.html`, `app.css`, `app.js` | the page, the form of the Firmware Builder, compiling |
| `flasher.js` | flashing over WebUSB |
| `ui/builder.js`, `ui/builder.css` | list of sections, search, picture of the time slots, map of the flash memory |
| `ui/ground.js`, `ui/serial.js`, `ui/charts.js`, `ui/sonde-view.js` | Ground Control |
| `ui/sounding.js` | the *Sounding Protocol* section |
| `ui/power.js` | the power budget and the discharge curves of the Energizer L91 |
| `ui/sounding/` | its parts: `stick.js`, `tuners.js` (FC0013 and E4000), `demod.js` and `worker.js` (from the RTL-SDR to frames), `frame.js` (layout of a frame), `flight.js` (levels and phases), `wind.js`, `profile.js` (analysis), `diagrams.js`, `export.js`, `session.js` |
| `ui/map.js`, `ui/player.js`, `ui/help.js` | map, playback of the simulated flights, explanations behind the question marks |
| `ui/factory.js`, `ui/subframe.js` | calibration without SondeHub: received from a sonde with factory firmware, or from a file. The decoder is `ui/sounding/factory.js` |
| `ui/settings.js` | settings kept in the sonde. Uses the form of the Firmware Builder, which it gets from `lendForm()` in `app.js` |
| `ui/sonde.js` | the page that a phone opens over NFC. The data of the sonde come in the address, see `nfcRefresh()` in the firmware, and its build from the server |
| `ui/home.js`, `ui/guides.js`, `ui/site.css` | home page and guides |
| `ui/sky.js`, `ui/stage.js`, `ui/models.js`, `ui/ozone.js`, `ui/radio.js` | sky, 3D stage, 3D models, time slots with the waterfall |

* `backend/soundings.py` stores the sessions. It accepts only frames with the right length and checksum.
* `vendor/rtlsdr` is [webrtlsdr](https://github.com/jtarrio/webrtlsdr) without changes.
* After using a Tailwind class for the first time run `tools/build-css.sh`, after importing something new from three.js `tools/build-three.sh` (both need Node.js and are in `rs41-nfw_souding-software/backend`).
* Icons are symbols at the top of the Firmware Builder in `index.html`, used as `<svg class="ico"><use href="#i-name"/></svg>`. They come from [Lucide](https://lucide.dev).
* Inline handlers such as `onclick="..."` are blocked by the Content-Security-Policy, use `data-on-click="fn('arg')"` instead (see *Event wiring* in `app.js`).
* The files are served from `/assets/<version>/`, where the version changes with every file. Refer to them as `__ASSETS__/...` in `index.html`, and relative to the module in JavaScript.

</details>

## Firmware changelog

<details>
<summary><b>v79 - steady reference heating, battery estimate, calibration without SondeHub</b></summary>

* **Reference area heating.** The heater was regulated only once in the main loop. During a transmission it stayed at its last level, often the strongest one, and the reference area became much too warm. The power is now regulated twice a second, also while the sonde transmits, and the stronger resistors are used only when the weaker ones are not enough. During the measurements the heater is off, as before, because it uses the same switches. The simulator now contains the reference area. The heat capacity of the real one is not known exactly, so every case ran with several values. Target 18 C:

  | | v78 | v79 |
  | --- | --- | --- |
  | Highest temperature with the NFW Sounding Protocol, Horus V3 and APRS | 32-68 C | 18-20 C |
  | Highest temperature with RTTY and Morse in addition | 35-93 C | 18-20 C |
  | Highest temperature on RSM4x2 with Horus V3 and APRS | up to 59 C | 18-20 C |
  | Mean temperature | | 18.0 C |

  The frames of the Sounding Protocol now contain the mean heating power since the last report, so the power budget is right although the level changes often.
* **Humidity check at the start-up.** The sensor is cleaned at 145 C instead of 138 C, and it passes when it then reads less than 4 %RH instead of 3 %RH. The sensor is read at 130 C instead of 135 C, after it has cooled down from the cleaning. At this temperature the capacitance of a dry sensor hardly depends on the temperature, so the reading shows best whether the zero is right.
* **Battery charge.** The estimate followed the voltage and jumped by up to 20 % with the load. The charge is now calculated from the consumption, and the voltage corrects it only near the end of the discharge. The estimate assumes new Energizer L91 cells. The voltage alone cannot tell used cells from cells with bad contacts, so when it is much lower than expected for new cells, the page also shows how little charge and time may be left.
* **Calibration without SondeHub.** If SondeHub does not know a serial number, the Firmware Builder explains what to check. It can also receive the calibration from a sonde that still has its factory firmware, with an RTL-SDR: it searches from 400 to 406 MHz, collects the 51 parts, verifies the checksum, puts the calibration into the build and saves it as a file. It decodes the older and the newer frame format and the frames of an RS41-SGM. A saved file, or hexadecimal and Base64 text, can be loaded as well. Everything runs in the browser. In a recording of a real sonde it decoded 119 frames, as many as `rs41mod`, and its results for 55 calibrations are the same as those of the server. See the [manual](./fw/OPERATION_MANUAL.md#calibration-without-sondehub).
* **Search engines.** The page has a description, an icon with a fixed address, `robots.txt` and a sitemap.
* **Tests.** 48 random flights with a phone at the sonde (RSM4x4) and 48 random flights on RSM4x2 ran in the simulator without a crash or a hang.

</details>

<details>
<summary><b>v78 - soundings, better measurements, reliability, new Sounding Software</b></summary>

This version brings complete soundings with a ground station in the browser, better measurements, a firmware that keeps working when something fails, a weather station mode, and many fixes for problems found in simulated flights. The numbers below compare v77 with v78 on the same flights. **Tests** at the end of this entry explains where they come from.

* **Sensors**
  * **Temperature.** Sunlight warms the sensor above the air, by 0.1 C near the ground and up to about 1 C at 35 km. The firmware computes this from the elevation of the sun, the pressure and the vertical speed, and subtracts it (`solarRadiationCorrection`, on by default). It also subtracts what the airflow adds after the burst: 2 C at 70 m/s. Difference from the official soundings on the way up: 0.39 -> 0.10 C, above the 100 hPa level 0.62 -> 0.15 C.
  * **Humidity.** The factory dependence on the air pressure (`corHp`, `corHt`) replaces an approximate formula, and a new correction removes the delay of the sensor in the cold (`humidityLagCorrection`, on by default). With the factory calibration the sensor is heated 5 C above the air, as the factory firmware does, without the -40 C floor that magnified its errors. Difference from the official soundings: 4.0 -> 1.2 %RH over the whole way up, 9.2 -> 0.5 %RH below -60 C. The dry-sensor check now uses the humidity at the temperature of the sensor. Before, it used the air temperature, and a tiny error of a good sensor looked like a fault.
  * **Pressure with the RPM411.** It is computed from the raw counts of the module and the 18 coefficients stored in it, as the ground stations of the weather services do. The ready-made value that the module sends, used by all versions so far, compensates the temperature wrongly. Near the ground it was 2.7 hPa too high with the module at 25 C (up to 6.4 hPa, depending on the module) and 3.3 hPa too low at -10 C. The module now gets the external 24 MHz clock, as in a factory sonde. The internal RC oscillator used before made it noisy. The driver is new, written from logic-analyzer captures of the factory firmware, with checksums. The filter follows the motion of the sonde, so it does not lag, and adapts to the noise of the module. The factor of the ground check is downloaded together with the calibration data. Errors in v77 -> v78: above 700 hPa 2.2 -> 0.10 hPa, 300-700 hPa 0.76 -> 0.08, 100-300 hPa 0.73 -> 0.05, 30-100 hPa 0.64 -> 0.04, below 30 hPa 0.57 -> 0.04.
  * **Better than the official pressure up high.** In thin air every RPM411 reads too low, also in the official RS41-SGP data: by 0.36 hPa on average at 10 hPa, which is 4 % (23 flights compared with the GPS altitude). On the way down the airflow in the housing makes it read too high, by up to 1 hPa. The firmware corrects both. See the [hardware notes](./hw/README.md#internal-expansion-connector).
  * **Pressure without the RPM411** (`pressureMode = 2`, or after the module has failed). It is now calculated with the measured air temperature instead of the standard atmosphere. With the right sea-level pressure entered: 300-700 hPa 6.2 -> 0.13 hPa, 100-300 hPa 4.3 -> 0.09, 30-100 hPa 1.4 -> 0.05. The value at every full km is remembered on the way up and used again on the way down, so after a failure of the RPM411 ten minutes before the burst the error at the ground is typically 1.7 instead of 15 hPa. If the fix is lost on the way up, the missing layer is calculated from the temperatures measured in the meantime. After 10-15 km without a position the error at 100-300 hPa is typically 0.4-0.7 hPa.
  * **Broken sensors are reported.** A failed reading could go out as -273 C without an error flag (about -116 C with the NFW calibration), a broken humidity sensor was shown as 0 or 100 %RH, and one bad value could stay in the filters until the end of the flight. A channel that jumps is now measured again until two readings agree. On 206 simulated flights with disturbed readings the temperature error on the way down fell from 19.5 to 1.3 C.
  * **Accuracy in numbers.** The [Operation Manual](./fw/OPERATION_MANUAL.md#accuracy) and the home page of the Sounding Software compare the uncertainty of temperature, humidity and pressure with a Vaisala sounding, for both calibrations.
  * **A torn-off sensor boom** no longer slows the sonde down. The firmware waited about 0.5 s (RSM4x2) or 0.15 s (RSM4x4) for every missing signal, with the clock and the GPS reception stopped. Now it waits 10 ms.
  * **Heaters.** The heater of the humidity module stops when the sensor boom fails, and no longer swings by up to 20 C after long transmissions (Morse, RTTY). With `sensorBoomEnable` off and `humidityModuleHeating` on (the default) it ran at full power for the whole flight. Now it stays off. The heater of the reference area also switches off when its thermistor fails. A temperature calibration started from Ground Control right after a cleaning of the sensor compared the hot sensor with the air, and the heater then ran at full power until the end of the flight (NFW calibration only). Now it waits until the sensor has cooled down.
  * **Start-up checks.** One disturbed reading no longer lights the red LED for the whole flight. The NFW humidity calibration gives up after 40 s when the sensor does not get hot, instead of trying for minutes (546 -> 82-115 s with a weak heater).
* **GPS and flight phases**
  * **Interference.** Spoofed positions near the ground could end the flight in mid-air: a false landing, the GPS switched off by the post-landing power save, the private frequencies on hours too early, and a wrong pressure until the end of the flight. The firmware now compares every position with the last trusted one and with the pressure. A jump that is impossible for a sonde raises the integrity flag (on RSM4x2 as well), and the firmware follows the flight with the RPM411 until the GPS position is correct again. The limits are wide on purpose: 44 real flights with 2400 random gaps in the reception raised no false alarm. The firmware was tested with 1302 random cases of jamming and spoofing, each with and without an RPM411. With an RPM411 the pressure was as accurate as without the interference. In four flights the sonde reported the landing 6-16 minutes too early, when the false position was near the sonde and only 1-3 km below it. In 20 flights it reported the burst too early, and most of them corrected this by themselves within 10 minutes. Seven landings were not recognised. Without an RPM411 a long jamming followed by a false position within the reach of the wind can still deceive the sonde: 18 false landings and 111 landings not recognised, most of them because the false signal lasted until the end.
  * **Launch, burst and landing.** v77 reported the landing as soon as the sonde was back at 300 m above the launch site. In all 40 real flights this was 17-194 s before the touchdown, and a landing in the mountains was never detected. Now the landing is detected about 2 minutes after the touchdown, at any elevation and also without a fix. Driving over a hill to the launch site is no longer detected as a flight, and a GPS jump on the ground is no longer detected as a burst. The firmware also handles a restart in the air and a second flight. A false burst is cancelled when the sonde keeps climbing.
  * **Private landing** waits for the burst. Noise of the altitude around the threshold could turn the private frequencies on during the climb (4 of 434 simulated flights).
  * **No fix, no signal.** A sonde without a GPS fix could stay silent for the whole flight, because every radio-quiet window of 2 minutes was followed by the next one. Now it transmits for 2 minutes between them. In an hour without a fix it sends 157 packets instead of one.
  * **A receiver that restarts or hangs.** A receiver that restarts by itself, for example when the voltage of a cold battery drops, loses its settings, including the airborne mode. There was then no position above 12 km. The firmware now notices this and sends the settings again, and the position is back after about 35 s instead of up to 17 minutes. A receiver that stops responding is restarted after 5 minutes instead of 15. Solutions with impossible coordinates, altitudes (above 65 km), speeds or times, or marked as invalid by the receiver, are not used.
  * **Jumps of the altitude.** A GPS altitude that is kilometres off for a moment no longer spoils the pressure (without an RPM411: 13.2 -> 0.3 hPa) or the highest altitude of the data recorder.
* **Radio**
  * **APRS.** Positions are rounded instead of cut, a callsign over 6 characters no longer breaks the packet, the symbol table works, and with an empty digipeater field no digipeater is used. Before the first GPS fix a status report goes out instead of the position 0, 0. Weather reports (`aprsOperationMode = 2`) have the pressure with `pressureMode = 2` as well, leave a failed sensor out instead of repeating its last value, and temperatures below -73 C no longer break the format.
  * **RTTY.** 1.5 stop bits were sent as 1, and altitudes below sea level were sent as 0. Both are fixed.
  * **Morse.** Minus signs, dots and slashes were skipped, so southern and western positions looked northern and eastern. The gaps between characters and words follow the standard now. In beacon mode without a text the callsign is sent.
  * **Horus V3.** If the callsign contained a character that the format does not support (space, `_`, `.`), the encoder refused every packet and nothing was sent. The Firmware Builder accepts only valid callsigns now (1-15 letters, digits, `-`, `/`), and the firmware does not compile with an invalid one.
  * **Frequency.** It is rounded to the nearest step of the transmitter, so the error is at most 170 Hz instead of 270 Hz.
  * **Timing.** Transmissions started 0.7-1.4 s after their time slot, because the GPS time was taken as if it had just arrived, the clock stood still during a part of the sensor measurement, and the sensors were often read right at the slot. Now they start within 0.2 s of it, typically 0.1 s.
  * **Too many transmissions.** When the packets of all modes together took longer than their intervals, the firmware never left the transmitting loop. The GPS, the sensors and the button were not read, and the packets repeated an old position. Oldest position in a packet with six modes every 30 s: 674 -> 44 s, with four modes every 10 s: 981 -> 11 s. A mode with a short interval gets its turn next to long Morse messages.
  * **Low-altitude fast-TX** (RSM4x4) worked only with Horus V2 enabled. Now it works with Horus V3, Horus V2, APRS and the NFW Sounding Protocol, whichever are enabled, **so with the default settings it is active from now on**. It no longer blocks the telemetry port and the flight computing for 8 minutes.
* **Energy**
  * The processor sleeps whenever it waits (`WFI`), 38 % of the time in a default flight, about 5.5 mA less by calculation. The heaters switch off after the landing. On RSM4x4 the spare oscillator is off, and the post-landing power save also stops the RPM411.
  * `sensorBoomPowerSaving` now means one reading right before each packet, as accurate as before: 6 instead of 36 readings per minute with a packet every 10 s. With long intervals it no longer upsets the heater of the humidity module.
  * The post-landing power save left the humidity heater on, and together with the Data Recorder it ignored the private landing frequencies. Positions could come from GPS data piled up during a transmission.
* **Reliability**
  * **Watchdog in every mode.** If the program hangs, the sonde restarts by itself and transmits again within two minutes, also in the air. It also restarts when its crystal does not start at once.
  * **The NFW calibration survives a restart.** After the watchdog, a crash, a dip of the battery voltage or the automatic restart every 7 days, the sonde goes on with the values measured at the first start. Before, it would have calibrated itself again in flight and assumed that the air at -50 C has the temperature of the launch site.
  * **Single bad readings.** The battery has to stay below `batteryCutOffVoltage` for 10 s to switch the sonde off, and a press of the button has to last 20 ms.
  * **Memory.** Fixed a one-byte stack overflow in every RTTY and Morse frame (time string), and buffers that long callsigns, comments or out-of-range values could overrun. The texts of all radio modes now have a fixed place in the memory, and the Arduino `String` class is no longer used. Burst and landing are now also detected with `dataRecorderFlightNoiseFiltering` off.
  * **Input from the cable.** Commands sent during a running calibration could pile up until the memory ran out, and damaged OIF411 frames gave impossible values. Stopping the humidity range calibration from Ground Control started it again instead, so the sonde stayed silent until it was switched off. Now the calibration ends on the command, or by itself after 30 minutes. After every command the sonde reports its previous stage again.
  * **Size.** All the maths is single-precision, and unused parts of the libraries are left out. RSM4x2 with the default settings takes 90 % of the flash (v77: 97 %), and all its radio modes, the data recorder and the NFW calibration fit together.
  * **LEDs** really turn off above `ledAutoDisableHeight` (`0` = never).
  * **Data recorder on RSM4x2.** Its two switches in the Sounding Software did nothing, the recorder was always on.
* **New**
  * **NFW Sounding Protocol** (RSM4x4 / RSM4x5, off by default). A radio mode for real soundings: one frame per second with all measurements, the raw values of the sensors, position, velocity and state of the sonde, and in every fourth one the temperatures inside, the heating and the corrections in use. GFSK at 4800 bit/s, 100 mW, Reed-Solomon code that repairs 32 of 175 bytes, and a preamble as long as in an original RS41, which is heard as a short tone. It runs next to the other modes, which keep their time slots. When only the protocol is enabled, the sonde sends 60 frames per minute. Together with Horus V3 and APRS at their default intervals it sends 32 on average, with pauses of up to 11.5 s. The receiver decoded all 1,533,560 frames of 195 simulated flights. The radio is on 37 % of the time, which costs about 28 mA at 100 mW. See the [Operation Manual](./fw/OPERATION_MANUAL.md#nfw-sounding-protocol-rsm4x4--rsm4x5).
  * **Ground station in the browser.** The new *Sounding Protocol* section of the Sounding Software receives the protocol with an RTL-SDR. It finds the signal even if the frequency is off by up to 40 kHz, and also works with a strong transmitter nearby.
    * **Weak signals.** About 70 of the 111 data bytes of a frame can be predicted from the previous frames, because the callsign and the settings do not change and most values change slowly. The receiver uses this and works with a signal about 1 dB weaker. In simulated noise it decoded 90 % of the frames at an Eb/N0 of 2 dB (6 % without the prediction) and 99 % at 3 dB. Every frame is verified by a checksum, and no wrong frame was accepted.
    * It shows the flight live, with skew-T, hodograph, profiles, plots and map, and exports it as BUFR (WMO template 3 09 057), CSV, SHARPpy, KML and raw frames. It works with the tuners R820T, R828D, R860, FC0013 and E4000. The drivers of the last two are ported from librtlsdr and set the registers exactly like the original in 138,895 compared operations. See [Receiving a sounding](./fw/OPERATION_MANUAL.md#receiving-a-sounding).
  * **Wind without the swinging of the sonde.** GPS measures the movement of the sonde, which swings under the balloon. Usually the wind is averaged over time to remove the swinging, but this also removes thin layers. The *Sounding Protocol* section calculates the wind with a model of the balloon, the string and the sonde instead, and finds the length of the string by itself (±3 m). Error in 64 simulated flights with known wind, 55 m string: 1.63 -> 1.00 m/s up to 12 km, 1.34 -> 0.65 m/s above. The model comes from the spectra of 38 real flights, where the swinging has a period of 14-16 s.
  * **Analysis of the atmosphere.** CAPE, CIN and levels of three parcels, stability indices, wind shear, storm motion and helicity, tropopause, inversions, precipitable water, standard pressure levels, each with an explanation. Compared with MetPy on 45 official soundings: the indices agree within 0.02-0.07 of their units, CAPE within about 3 %.
  * **Sessions.** The received flight is stored on the server under a code. With this code other people can follow it live, with a delay of about 2 s, and you can open it again later.
  * **Upload to SondeHub Amateur** (off by default). The *Sounding Protocol* section can send one received position every 10 s to the public map, together with the measurements, under the callsign of your receiving station. Simulated flights, unreliable positions and sondes with the callsign `N0CALL` are not uploaded. See the [Operation Manual](./fw/OPERATION_MANUAL.md#upload-to-sondehub-amateur).
  * **Weather station mode** (`weatherStationMode`) for a sonde that stays in one place: an APRS weather report every 10 minutes with averages of the last minute and the pressure reduced to sea level, a GNSS receiver that is switched off once the position is known, automatic cleaning of the humidity sensor, and a watchdog. Without GPS reception it sends its values as a status report until there is a position. In 26 simulated hours: 157 reports, errors 0.17 C, 0.3 %RH and 0.1 hPa. The [Operation Manual](./fw/OPERATION_MANUAL.md#weather-station) shows how to set it up.
  * **Settings kept in the sonde** (RSM4x4 / RSM4x5). Ground Control has a new tab with the settings of the connected sonde, in the same form as in the Firmware Builder. Changes are saved in the memory of the sonde and used after its restart, without compiling and flashing again. This covers all 173 values, including the coefficients of the factory calibration, so you can flash the same `.bin` to every RSM4x4. The settings take 2 KB of the flash memory and are protected by a checksum. If they are damaged, the sonde uses the settings it was compiled with and reports the problem. See the [Operation Manual](./fw/OPERATION_MANUAL.md#settings-kept-in-the-sonde-rsm4x4--rsm4x5).
  * **NFC** (RSM4x4 / RSM4x5). Hold a phone to the lower part of the back of the sonde to open a page with its state, readings, position on a map, last flight, transmissions and settings. A person who finds the sonde can read what it is and who it belongs to. The board has no NFC chip, only a coil with a detector and a transistor, so the firmware does everything else: it decodes the requests of the phone and answers 321 μs later as a read-only NFC Forum Type 5 tag. This time is measured from the end of the last gap in the signal of the phone. The beginning of a gap is not exact enough, because in a strong field the detector notices it up to 5.5 μs later. Read with an iPhone 18 Pro, a Samsung Galaxy S26 and a Xiaomi 12 Pro. In a simulation that includes the signal of the phone, half of 712 readings took less than 0.5 s and 95 % less than 1.4 s, although the sonde went on measuring and transmitting. In 120 random flights a phone read the sonde 2939 times, and the page showed all of these readings correctly. See the [Operation Manual](./fw/OPERATION_MANUAL.md#nfc-rsm4x4--rsm4x5).
  * **Simple list of values.** A new cable mode (4) for data loggers and your own projects. It sends one line of `name=value` pairs once or twice a second instead of the `$NFW` frames, including raw sensor values, so you can do your own calibration.
  * **NFW calibration, rewritten,** for a boom whose factory data was never received. v77 added a fixed number of degrees to a general platinum curve, which is right only near the temperature of the start. A comparison of 434 sondes showed that all RS41 share the same curves and differ mainly in three numbers: the scales of the two temperature sensors and the capacitance of the dry humidity sensor. The firmware now measures these three at the start and uses the curves of the factory mode. Error on the way up, median of the 40 real flights: temperature 3.2 -> 0.16 C, humidity 26 -> 1.5 %RH. It works on RSM4x2 / RSM4x1 again as well.
  * **Power budget** (RSM4x4 / RSM4x5). Ground Control and the Sounding Protocol section show what each part of the sonde takes and how long two Energizer L91 cells last. The currents come from bench measurements, and those of the heaters are calculated from their present power and temperature. Both heaters of the humidity sensor together take about 500 mA when they are cold and 370 mA at 140 °C. The operating time is based on the discharge curves of the manufacturer and corrected with the measured voltage and temperature. The consumption before the page was opened is included. The Firmware Builder shows the same estimate for the selected settings.
  * **Profiles in the Firmware Builder.** Best data, long endurance or weather station: one click sets everything that depends on the use, and *Undo* takes it back.
* **Ozone.** The pump time and the background current entered in the Firmware Builder were ignored. Since v66 the firmware always calculated with 28.5 s and 0.015 μA. With a pump that needs 30 s the ozone was 5 % too low. Now both values are used. The pump efficiency table is the one for 3.0 cm3 of cathode solution (it was an average of two columns), and the preparation guide follows the Vaisala and WMO/ASOPOS documents, with the recipes of the cathode and anode solutions.
* **Sounding Software**
  * **A new page**, also for phones and with a dark theme. The Firmware Builder got a search for settings and a picture of the time slots, and it shows the progress of compiling and flashing step by step. Ground Control was rebuilt. It shows every value, charts, a map, the log and the cause of each fault, and has a simulated flight to try it without a sonde. Animated [guides](https://nfw.flada.ovh/#guides) with 3D models show how to open, wire, flash and launch the sonde and how to set up the receiver, and the flasher links to the guide with the wiring of the ST-Link. The fonts are no longer loaded from Google, the files are compressed and loaded only when they are needed.
  * **Fixed.** The progress bar of the browser flasher stayed at 0 %, the last character of the verification picture was cut off, and the OpenOCD commands that remove the factory protection (here and in [FLASHING.md](./fw/FLASHING.md)) failed on the old boards since OpenOCD 0.11, while the new boards needed a power cycle that was not mentioned anywhere.
  * Calibration data from SondeHub is validated on the server and shown as plain text (it could carry HTML that ran in the browser). Leaflet and Tailwind are served locally, with a Content-Security-Policy on top.
  * Settings of one build no longer leak into the next one, and firmware cannot be replaced while a build is running. On a slow connection the default values no longer overwrite what you have already entered.
  * The Docker image is based on Ubuntu 24.04 with Python 3.12 and the newest versions of the Python packages. In December 2026 the OSV database lists one known vulnerability in them: GHSA-rr9w-vmjp-9cg9 in Pillow, which has no fixed release yet. It does not affect the server, because the server uses Pillow only to draw the verification picture and never uses `ImageMath` or opens images.
  * Build ids are long and random, every build can be rated once, and there are limits on the size of requests, the queue and the memory. The versions of the dependencies and of `arduino-cli` are fixed. The [self-hosting](#self-hosting) instructions are new.
* **Removed settings** that did nothing: `horusV3Bdr`, `oif411MsgWaitTime`. All option descriptions and the documentation were checked against the code.
* **Tests**
  * The real firmware code ran in a simulator on a PC, with models of the GPS receiver, the sensor boom, the RPM411, the radio, the cable and the clocks around it, on both boards. During the work on this version that made over 60,000 simulated flights, about a third of them with checks for memory errors. These are the last runs of each kind, all without a crash or a hang:

    | What | Flights | Data |
    | --- | --- | --- |
    | Real flights | 455 | 41 flights of RS41 from 23-24 December 2026 (Europe, South America, Hawaii, Australia, New Zealand), 24 of them with an RPM411. The simulated sensors return what those sondes measured (SondeHub), and the results are compared with the official soundings and, for the pressure, with the GPS altitude. 195 flights with the NFW Sounding Protocol, 65 of them with the NFW calibration. |
    | Real flights with trouble | 195 | The same with the protocol on and up to three faults each: jamming, false positions, a receiver that hangs or restarts, a dead RPM411, a torn-off boom, disturbed readings, a restart in mid-air. |
    | Random configurations | 360 | Random values of every setting the Firmware Builder offers, with damaged data on the serial ports. |
    | Phone at the sonde | 90 | A phone reads the page over NFC at random moments, before, during and after a flight. |
    | Scenarios | 36 | Weather station for days, fox hunting, ozone sounding, Ground Control commands, power save and private landing, and others. |
    | Random flights * | 2604 | The factory calibrations of 434 sondes, each with other weather, speeds, burst altitude and faults. 868 of them with the NFW calibration. |
    | False GPS signals | 5208 | 1302 random cases of jamming and spoofing (868 on RSM4x4, 434 on RSM4x2), with and without an RPM411. Every flight was also simulated without the interference for comparison. |
    | Ozone soundings * | 137 | Random configurations with an OIF411 on the cable, each with its own pump time and background current, and with damaged data. |

    The groups with a * ran before NFC and the NFW Sounding Protocol were added. Neither changes the measurements or the tracking of the flight.
  * The same 40 real flights with v77 and v78 (rms error of a flight, median of the flights; RSM4x4, RSM4x2 gives the same within a few percent):

    | | v77 | v78 |
    | --- | --- | --- |
    | Temperature | 0.39 C | 0.10 C |
    | Humidity | 4.0 % | 1.2 % |
    | Humidity below -60 C | 9.2 % | 0.55 % |
    | Pressure with the RPM411, above 700 hPa | 2.17 hPa | 0.10 hPa |
    | Pressure with the RPM411, below 30 hPa | 0.57 hPa | 0.04 hPa |
    | Pressure without it, 300-700 hPa | 6.2 hPa | 0.13 hPa |
    | Pressure without it, 30-100 hPa | 1.36 hPa | 0.05 hPa |
    | Landing recognised | 17-194 s too early | 68-129 s after the touchdown |

  * The simulator does not cover the radio signal, the current draw, flashing and the behaviour of the electronics in the cold.

</details>

<details>
<summary><b>v66 to v77</b></summary>

* `v77` - GPS-disabled fixes and a power-draw estimator in the Firmware Builder.
  * **GPS disabled no longer enters radio-quiet mode.** With the GNSS set to disabled (mode 0) the satellite count is always 0, which tricked the radio-quiet acquisition helper into thinking it was waiting for a fix - so the sonde went silent for the whole quiet window and held the status LED orange, for a receiver that was intentionally off. Quiet mode is now skipped entirely when the GNSS is disabled.
  * **Status LED goes green when GPS is disabled.** As a direct result of the above, with the GNSS off and no faults detected the LED now shows green (all-OK) instead of being stuck orange (as if searching for a fix).
  * **Estimated power draw in the Firmware Builder (RSM4x4).** The Power Management section now shows the rough current draw at 3 V across the factory battery terminals for your current settings: the ~400-600 mA humidity-check / zero-RH calibration spike in the first minute after power-on, and the average in-flight draw built up from the base PCB and each subsystem you enable (RPM411, sensor boom, humidity and reference heating, and the GPS mode). The transmit draw (~75 mA) is called out separately, since it is only pulled during each packet.
* `v76` - two critical fixes (RPM411 pressure spikes and GPS resets) plus sensor-boom power-saving improvements.
  * **RPM411 pressure/temperature spikes fixed.** Once every few minutes a single frame from the RPM411 pressure sensor decoded to garbage.
  * **GPS spurious resets fixed.**
  * **Firmware Builder improvements.**
* `v75` - critical fix: GPS readings in certain conditions could freeze.
  * **GPS freeze fixed.** With short transmission intervals plus an APRS transmission landing between the slots, the internal scheduler could enter a state where every moment looked "too close to a transmission" to run the full GPS read. The receiver and the UBX parser kept working the whole time, but the decoded values never got published, so time, position, speed and satellite counts all froze at their last values while the sonde kept transmitting them.
  * **GPS watchdog reworked.** The watchdog only acted when the satellite count dropped below 3 - but in a freeze the count just holds its last good value, so it never fired. It now also restarts the receiver when decoded positions stop refreshing for over a minute, whatever the satellite count says.
  * **GPS diagnostics.** The debug serial output now reports bytes received, frame checksum errors, config NAKs, fix age and the parser state every 30 s, plus a "GPS STALE" alarm and scheduler-health fields in the heartbeat line, so any similar issue immediately shows which stage failed.
  * **Firmware Builder.** The shared RTTY / Morse callsign can now also be edited from the Morse card. On RSM4x2 the RTTY section is hidden (RTTY is RSM4x4-only), which made the callsign impossible to set - issue 56 resolved. The two fields mirror each other live and still compile to the single shared setting.
* `v74` - heaters power optimisation after burst.
  * **Heating.** New **heaters power optimisation** (`heatersPowerOptimisation`, default on): during the fast fall right after burst the heaters fight the airflow and lose, so descending faster than 14 m/s lowers the reference-area heating target by 3 C, and faster than 18 m/s lowers it by 6 C and switches the humidity module heater off entirely. Slower descent is not altered at all and normal heating returns automatically as the fall slows. The minimum humidity-module heating target is now **-40 C**, due to it's sillicon properties.
  * **Firmware Builder.** The heaters power optimisation toggle on the heating card, and the browser flasher notes were cleaned up now that it has proven itself.
* `v73` - factory-locked RSM4x2 sondes now flash correctly from the browser.
  * **Locked RSM4x2 flashing fixed.** A never-unlocked RSM4x2 reported "no sonde detected on the ST-Link" even with correct wiring. [Issue 55](https://github.com/Nevvman18/rs41-nfw/issues/55) fixed.
* `v72` - Horus frames encoding improvement.
  * **Horus v3 omits disabled sensors.** With `pressureMode 0` the pressure field was still sent as a present 0.0 hPa, which a receiver cannot tell apart from a real reading. It is now left out of the frame entirely. The data recorder packets had the same issue for pressure, main temperature, heater temperature and humidity.
  * **Firmware Builder.** Small corrections.
* `v71` - small Firmware Builder improvements and documentation improvements. APRS WX inconsistency corrected.
* `v70` - a large GNSS overhaul: the receiver is now driven entirely in the native **binary UBX protocol** (NMEA removed), for lower latency, much richer data, and no external-libraries dependency.
  * **Native UBX driver.** Both boards talk UBX only: `UBX-NAV-PVT` on the M10 (RSM4x4/4x5), the legacy `NAV-POSLLH`/`VELNED`/`SOL`/`TIMEUTC` set on the u-blox 6 (RSM4x2/4x1). The reader is event-driven and returns the instant a fresh fix arrives (no more fixed ~1 s NMEA wait). New data: true GPS-computed **vertical speed** (velD), **fix type**, horizontal/vertical/speed **accuracy estimates**, and satellite counts beyond the old NMEA cap of 12. Every config message is **ACK-validated** and retried; a rejected one is logged with its key.
  * **NFW Intelligent GNSS Algorithms** are now **available for all revisions**. On the M10 it adaptively tunes constellations and power tiers by fix strength, and also uses many uBlox algorithms and options; on the G6010 it automatically uses the chip's power-save nav mode. Configurable **cyclic-tracking period**. **Cyclic tracking (M10 PSMCT)** obeys the uBlox rules and works properly.
  * **Constellations.** The M10 runs **GPS + Galileo + SBAS** plus a selectable secondary GNSS: **BeiDou (B1C) + GLONASS** together (default - B1C shares the 1575.42 MHz L1 centre so it can coexist with GLONASS, giving the most satellites), **BeiDou (B1I) only** (older signal on 1561 MHz, more resilient to L1-band interference, but no GLONASS), or **GLONASS only**. Optional **QZSS** (regional). **Per-constellation satellite stats** are decoded from `NAV-SAT` and sent to Ground Control and the data recorder now!
  * **GPS Interference & integrity.** A raw 0-255 CW **jamming** indicator (from `UBX-MON-RF` on the M10, `UBX-MON-HW` on the u-blox 6) and **spoofing** detection (from `UBX-NAV-STATUS`).
  * **Data recorder** pages reworked: A GNSS diagnostics (gpspwr, pdop, resets, ubxerrs), B GNSS integrity (jam level, spoofing, integrity), C satellite counts, D flight stats, E thermal, then the ozone pages. RSM4x2 (single-constellation u-blox 6) skips the M10-only pages B and C.
  * **Scheduler & clock.** The transmit scheduler now locks to **sub-second GPS time** (using the NAV-PVT/NAV-TIMEUTC nanosecond fraction), so transmissions land on the GPS second rather than up to a second off. Fixes: the minimum-interval guard now holds a slot instead of skipping it; the heavy GPS read and the sensor-boom read no longer run right before a slot (they were landing transmissions seconds late); the stale NAV-PVT backlog after a transmission is flushed so the clock cannot lurch; the interface keeps sending telemetry through the pre-TX wait (no more Ground Control freeze); and a momentary post-transmission GPS glitch no longer drops the clock or triggers acquisition mode. The `flightHeatingHandler` now runs at ~1 Hz instead of every loop (it was flooding the log and starving GPS reads).
  * **Extras & fixes.** **SBAS, AssistNow Autonomous**, **better uBlox dynamic model configuration** and **satellites engine profile/filter** (Max sensitivity / Balanced / Ultra power saving), **simultaneous GNSS setup** (default on) that powers the receiver up during sensor calibration for a faster first fix, and a configurable **extra radio-quiet hold after fix** (default 20 s) so the fix can settle before the first transmission. Firmware Builder: **pre-defined settings** (Accurate / Energy-efficient), an RSM4x4-only algorithm section, and renamed GNSS options. `gpspwr` dropped from the standard Horus V3 packet (available in data recorder).
* `v69` - stability and polish on top of v68.
  * **Fixed a rare in-flight hard fault on `RSM4x2`.** The Horus V3 telemetry packet (a >1 KB ASN.1 structure) was built on the stack every transmission; on the tight 8 KB F100 this could overrun the stack into the heap and corrupt other data, hard-faulting the sonde after the first transmission. It is now built in a shared, off-stack buffer, so the fault is gone.
  * **Factory (Vaisala) calibration on `RSM4x2` / `RSM4x1`.** The older F100 boards now run the same **Vaisala factory calibration** as the new boards (the maths was moved to single precision so it fits the 64 KB flash), for manufacturer-grade temperature and humidity. They no longer use the NFW calibration model. **Estimated pressure (`pressureMode = 2`)** is now available on the F100 too.
  * **Sounding Software:** a **compilation progress bar**, the page **scrolls to the flashing section** once a build finishes, a **larger flash log**, clearer **pop-up errors** when no ST-Link or no sonde is found (with a shortcut into first-time setup), and the human-verification window is now **1 hour** (was 10 min). Also: disabling the sensor boom no longer asks for a boom serial, and a couple of stale descriptions were corrected.
* `v68` - a big tooling, flashing and licensing release. Highlights:
  * **Browser flashing (WebUSB + ST-Link).** Flash the compiled firmware straight from the Sounding Software with your ST-Link, nothing to install, on **both board families**. A **factory-new sonde is unlocked automatically** (read-out + write protections cleared) and the MCU is reset into the new firmware. ST-Link access check and steps for non-set computers are built in (though if you have flashed STM32s before you will have a working setup already - try the ST-Link veirication button), documented as [Method D](./fw/FLASHING.md#method-d---flash-from-the-browser-webusb--st-link).
  * **Guidance popups.** The builder now speaks up before you commit to a discouraged setting, and guides more throughout the configuration process. Turning the **sensor boom off now automatically disables both heaters** and says so on the heating card - to minimise misconfiguration risks.
  * **Private landing mode (RSM4x4, community-request feature).** Optionally moves every enabled mode onto its own private frequency once the sonde has flown, climbed above a threshold (default 3500 m) and descended back below it, keeping the touchdown spot off public maps. Labelling the payload "reward if returned" with your contact details is the better, friendlier choice, than hiding them from the maps.
  * **Licensing.** The firmware stays GPL-3.0 with a linking exception; the **sensor-boom, heating and GPS-readout / intelligent-GPS modules** are now source-available under the [RS41-NFW Source-Available License](LICENSE.source-available) (see [`LICENSING.md`](LICENSING.md)).
  * **Firmware fixes.** The calculated-pressure path and a couple of other spots moved from double to single-precision math, which drops the double-precision libm from the F100 build (fixes the overflow when switching pressure to *calculations*); added `-fno-strict-aliasing` as an LTO safeguard.
* `v67` - **Vaisala factory calibration mode** (now the default sensor-boom mode). A new master switch in the sensor-boom section chooses between the **Factory (Vaisala) calibration** data or the **NFW calibration algorithms**, which reproduces the boom's original factory calibration - the full temperature polynomials and the humidity matrix surface fetched from SondeHub by the measurement-boom serial number - for manufacturer-grade temperature and humidity, the same accuracy you get from a normally received factory sonde. In factory mode the two optional **self-checks** run on start-up: a **temperature check** (to ensure that temperature sensors are working properly) and a **humidity check** (one-minute reconditioning at ~138 °C, then verifies a dry reading during so-called zero-humidity check at ~135 °C), each with its own operation stage and a diagnostic flag. New **MCU internal temperature** reading on both board families, also folded into the averaged board temperature. The `$NFW` telemetry now carries the measurement mode, MCU temperature, the check flags and the boom serial, and drops unused raw fields (sensor frequencies, resistances and capacitances) for simplicity; **Ground Control auto-detects the mode**, shows the matching command set and a brand-new diagnostics panel. The battery panel shows the pack voltage and a low-voltage warning before flight. Options that apply only to RSM4x4 now show or hide automatically with the selected board, and default `buttonMode` is **0**, as Mark suggested. On new RSM4x4 / RSM4x5 both calibration modes are available and selectable. The older **STM32F100 boards (RSM4x1 / RSM4x2) run the NFW calibration only**: the factory (Vaisala) chain is not compiled there - the F100's flash and 8 KB RAM cannot hold the per-boom coefficients plus the double-precision Vaisala maths - so the Firmware Builder hides the factory option for those boards and they use the proven NFW algorithms. Of course you can compile from source and modify the braces to fit your needs. Ground Control: a separate **Power** tab, a **battery-voltage** and **MCU-temperature** chart, small **OK / FAULT** badges on the temperature and humidity charts, and a **log live-sync** (auto-scroll pauses when you scroll up). Docs improvements and stability checks.
* `v66` - **Brand-new, fully stable transmission scheduler** - rewritten from the ground up so every mode fires on its exact GPS-clock time slot, with the timing jitter of earlier versions gone. **Full, proper OIF411 ozone support** - complete decode of the Vaisala OIF411 ECC instrument over the XDATA port, with ozone partial pressure and ppbv computed and transmitted to ground. The firmware now uses the **board's external TCXO** as the radio reference, for more stable transmission frequency. **NFW Sounding Software** released ([nfw.flada.ovh](https://nfw.flada.ovh)) - a browser-based firmware builder and ground station that replaces the previous *Ground Control Software*, the *gcs_webserial* prototype and the standalone *dataRecorder decoder* (all three removed from the repo). All user settings moved to a dedicated `CONFIG.h` file, which the builder edits for you. Data Recorder reworked: it now rides dedicated Horus V3 pages (packet A - GPS quality, packet B - flight statistics, packet C - thermal/heater state) at a configurable interval, and runs on the RSM4x2 too (the older 64 KB board is now built with LTO so everything fits). New robust flight detection - the sonde declares flight after a configurable climb above the launch baseline (`flightStartClimbThreshold`, default 150 m), which works at any launch elevation and any ascent rate, replacing the old fixed-altitude trigger. Status-LED scheme clarified (5 quick green blinks = setup complete, red blinks = error). Docs overhaul.

</details>

<details>
<summary><b>v65 and below</b></summary>

* `v65` - great code size optimisation (Horus V3 fits with all other freatures on the RSM4x2), lowering RSM4x2 memory usage down to 90%. GPS parser rewritten - now reports up to 99 satellites (no 12 GNSS SVS limits). RSM4x4 big GPS improvements - message and navigation rates optimised, intelligent GPS constellation management (user can select whether the sonde should focus on power efficiency or tracking performance, sonde automatically switches according to the signal quality), automatic GPS PSM modes, u-Blox Super-S technology, for further receiver sensitivity, trakcing performance and jamming-mitigation. GPS satellite filter optimisation - receiver now uses many more satellites for position calculation (can be sometimes over 30 sats). Final fix for overflow problems - dataRecorder is currently available in Horus V3 extraSensors (sent every 3 minutes). Others.
* `v64` - APRS WX pressure bugfix
* `v63` - Scheduler overflow issue, now program will happily run infinitely (auto reset is every 7 days). Docs.
* `v62` - Redefined sensor stalk measurements - now using **hardware timers** and completely new correction algorithms. Much faster and **much more precise** readout, with **measurement noise absent** now. Humidity measurement is now done via actual sensor capacitance measurement, which provides more accurate readings, especially high in the atmosphere. Humidity measurement should now be *somehow accurate* with great claibration (temperature is very accurate), due to new temperature as well as heating correction algorithms. New pressure estimation algorithm, based on the barometric formula. Fixed NTC thermistor R25 and beta values. Rewritten scheduler, addressing non-consistent intervals. Data recorder frames are now send via Horus V3 (apart from APRS), more in the code comments of `dataRecorder`. Pressure readings from RPM411 are now passed through a responsive, light Kalman filter. Device status and fault detection improvements. Fixed morse and RTTY payload creation issue, where comment with lower-case symbols could lock the uC. Quicker zero-humidity check and optimised calibration temperature. Minor fixes. Docs.
* `v61` - Full support for original Vaisala **RPM411** pressure sensor add-on board.
* `v60` - Improved APRS timings and baud rate consistency, with help of Wolfgang DF7PN and Ayar HB9EVW.
* `v59` - Horus Binary V3 bugfix for RSM4x2 revisions, APRS WX wind reporting correction, docs.
* `v58` - **Horus Binary 4FSK V3** support for **all** revisions of sondes. Horus Binary v2/v3 preamble improvements. Code size optimization for old models. Users aren't now required to download libraries in Library Manager - **libraries are now provided** with the downloaded sonde-firmware directory, and work out of the box! [Issue 37](https://github.com/Nevvman18/rs41-nfw/issues/37).
* `v57` - New APRS telemetry format and tocall, with much more data sent, bugfixes.
* `v56` - Introducing **Scheduler** - new CPU time management function. Introducing **RS41-NFW Ground Control Software** (later superseded by the [NFW Sounding Software](#rs41-nfw-sounding-software)), which guides you through different ground check stages and lets you inspect a lot(!) of flight parameters and sensor data. Improved sensor readout - much faster, more acurate, and with slightly reduced oscillations. Support for infinite number of cycling Horus and APRS frequencies. Redefined heating algorithms - now based on precise PID control and PWM, also with new in-flight contrl, allowing for sensor defrosting, while having no impact on the radings. New humidity correction algorithms, based on empirical data from many previous flights. Faster program operation. New LED status messages. Redefined documentation - operation manual markdown file became outdated, but new detailed code comments are here.
* `v55` - Si4032 radio now consumes 10-15mA less current than before, due to a misunderstanding of operation stages, allowing now to sleep properly between transmissions. Ability to specify TX power in each mode. Removed power save mode which changed interval and power below a certain altitude, which was a clone of a newer feature called `lowAltitudeFastTx`. Ability yo specify constant altitude when stationary use with no GPS. Others. + support of the newest `RSM425` boards.
* `v54` - power OFF routine modification, making the procedure status more clear. APRS temperature reporting length improvement.
* `v53` - timing improvements down to milliseconds, with help of Bernd DL1XH. More talkative UART debug messages.
* `v52` - heating bug with time management, APRS format improvement
* `v51` - small corrections and improvements
* `v50` - issue [20 fix](https://github.com/Nevvman18/rs41-nfw/issues/20) corrected description. Improved accuracy of both temperature and humidity reading based on empirical tests. Added optional reconditioning phase before zero-humidity check. Improved reference area heating and humidity sensor heating control algorithms, allowing to run more smoothly and precisely. More customization options.
* `v49` - issue [18 fix](https://github.com/Nevvman18/rs41-nfw/issues/18). Si4032 temperature measurement change, to accurately measure negative temperatures. Option to calibrate temperature sensors using: manual offset setting, automatic calibration with entered air temperature and automatic calibration based on PCB temperature. Sensor boom diagnostics improvement. Vertical velocity calculation algorithm returns 0 if no fix. Default settings changed slightly. Stability and code structure improvements. Repo versioning fix.
* `v48` - RTTY format, timing and customization bugfix and enhancements by OM3BC ([issue 15](https://github.com/Nevvman18/rs41-nfw/issues/15)), firmware crash fix ([issue 16](https://github.com/Nevvman18/rs41-nfw/issues/16)), APRS coordinate bugfix by KB8RCO ([issue 17](https://github.com/Nevvman18/rs41-nfw/issues/17)). Improvement in APRS timings.
* `v47` - watchdog bugfix, which could to a sudden restart of GPS during flight (once every 30 minutes), due to a wrong condition check. Fixed and no problem.
* `v46` - GPS bugfix, previous flights shouldn't have been affected
* `v45` - pressure estimation can now be enabled/disabled. Also added what was forgotten - user input of sea level pressure.
* `v44` - humidity readings accuracy improvement, temperature compensation improvement, GPS abnormalities detection with sending to ground in dataRecorder APRS extended packets, HDOP value in dataRecorder packets, other minor improvements
* `v43` - minor improvements
* `v42` - dataRecorder functionality improvement, which additionally sends power of all 3 heaters, temperatures of radio and references area and battery voltage in mV
* `v41` - PWM humidity sensor heating, just like in the Vaisala firmware, which maintains the humidity module temperature ~5K above air temperature (by default). References heating improvement, which maintains the temperature more stabily and using 3 different power levels for power saving and efficiency. Improved calibration function based on variable heating power, speeding up the process. Pressure estimation (like in RS41-SG models?, here based on altitude, temperature and RH) sent via Horus and APRS WX packets. APRS coordinates conversion script adjustment using the standard APRS coordinate encoding. 
* `v40` - now the `referenceHeating` option works like in the Vaisala firmware, maintaing temperature around 18*C.
* `v39` - performance improvements, minor changes
* `v38` - bugfix for delay variable initialization, which could lead to overflow if set at 65 seconds or higher
* `v37` - fox hunting mode, which can transmit a melody over NFM, CW pip, CW morse with additional message contents of location below voltage warning and battery voltage reporting, this mode operates in as low power consumption as possible (measurement circuits disabled, heaters disabled, GPS disabled, radio sleeping between transmissions). The gpsSpeed value in Horus v2 payload is now reported in km/h (instead of m/s as before). Small changes in startup and calibration procedure.
* `v36` - changes in button operation algorithm - user can select between completely disabled button functions, sonde shutdown on button press or extended mode, which allows to change some parameters of the sonde. The button operation is available now throughout the whole operation of the sonde, in some limited areas (like calibrartion) the button can shutdown the sonde now.
* `v35` - fixed boom calibration issue, which could lead to worse humidity compensation. Enhanced defrosting algorithm, that doesn't impact the readings.
* `v34` - support for onboard humidity sensor reading (not the most accurate method, but gives reasonable readings with easy use). Humidity module calibration modes and auto-compensation (some parts of it known as zero-humidity check). Defrosting features. Reference resistors warming to maintain their temperature. Automatic temperature compensation for humidity module sensor readings. Depreciated oscillator heating capabilities - RTTY isn't widely used, especiallu at 75-baud and the option was very power hungry - now the resistors are used like from factory, to slightly warm up the reference resistors and capacitor.
* `v33` - added option to disable the button operation. New dataRecorder feature, that saves most important statistics from flight and transmits them in APRS comments once for a specified time (by default every 10 minutes). Flight computing abilities, that measure flight parameters (min/max values; flight, burst and landing phase detection, etc.). New ultraPowerSaveAfterLanding feature, that lowers the power consumption as much as possible 30 minutes after landing (GPS is fully OFF, sensors and peripherals get disabled) and transmits the last coordinates every 10 minutes via Horus and APRS (+ dataRecorder statistics). Added a watchdog that resets the CPU after specified time (2 weeks by default) to protect from overflowing.
* `v32` - added APRS 2 reporting modes - normal HAB tracking format and WX report format for weather station use. GPS operation modes - disabled, max performance, power saving; utilizing automatic powersaving switching to ensure best power consumption with reliable tracking. New feature, which transmits Horus packets as fast as possible (6s) at low altitudes (< 1km) for specified time when descending, to ensure that the lowest frame is captured. RTTY and Morse TX format now compliant with UKHAS formatting.
* `v31` - added APRS support (not copied), GPS no-fix timeout watchdog (resets the chip if it can't get a fix for long enough), GPS performance improvement in position gathering, 2nd Horus TX frequency (with alternating mode and repeating packest), code clean-up, other small fixes and preparations for next releases
* `v30` - added vertical velocity calculation and reporting via Horus v2. New and more accurate synchronization of delays between TX modes, fixnig issue were the delay was doubled in certain conditions.
* `v29` - final fix for GPS dynamic model setting - both old and new boards tested (new tested in-flight, old checked through u-center and will be tested in-flight soon). GPS tracking should be now trustworthy (still no verification mechanism, but shouldn't be for now a big concern).
* `v28` - full compatibility of default Horus v2 payload format with RS41ng default format. Detection of external power supply (for example via programmer) disabling button functionality to prevent unpredictable device operation.
* `v27` - support for sensor boom - accurate readings of external temperature and humidity module temperature (humidity measurement not supported **yet**), Horus v2 format corrections (default payload uses the same format as RS41ng).
* `v26` - added missing feature on older RS41 (`RSM4x1`, `RSM4x2`) sondes - reference heating, which is activated by Si4032 GPIO pin.
* `v25` - powerSave mode, featuring automaticaly-adjustable TX power and transmission intervals, based on the altitude. Changed default values of the firmware.
* `v24` - some improvements in the GPS Dynamic Model setting, support for both old and new sondes, simple VALSET & VALGET validation mechanism for the new sondes. The Airborne 1G mode is still experimental!
* `v231` - fix issues of the previous *release v2.3*, thanks to [(still) this issue #3](https://github.com/Nevvman18/rs41-nfw/issues/3). Changed OIF411 data interpretation according to the operation manual (raw data division).
* `v23` - added experimental uBlox GPS Airborne 1G Dynamic Model selection via UART of the module, thanks to [this issue #3](https://github.com/Nevvman18/rs41-nfw/issues/3)
* `v22` - support for OIF411 ozone sounding system (including decoding the ozone info and transmision to ground), XDATA port mode selection (disabled, debug UART, XDATA UART), easy method of changing the payload-ID in Horus v2 mode, height activated oscillator heater
* `v21` - added support for old RS41 models (`RSM412`)
* `v20` - initial public release, releases before this were never published

</details>

## Radiosondes?

<details>
<summary><b>What radiosondes are, and how to hunt them</b></summary>

These small electronic devices are used by weather instututes to perform atmospheric sounding and high altitude measurements, up to the stratosphere (HAB - high altitude ballooning). After the flight, usually they are *meaningless* for the launch company, so they can be collected by people (verify this according to the certain launch site). This acvitivty is called *radiosonde hunting*

The most simple and costless way of collecting radiosondes is to track them on sites like [radiosondy.info](https://radiosondy.info/) or [SondeHub](https://sondehub.org/) (previously HabHub). <br>
Another, more advanced way is to hunt them with radio receivers. Most of them transmit on the EU 400-406 MHz radiosonde band, near an amateur 70cm band. You can do that by a simple direction finding with a directional (for example Yagi) antenna and a handheld receiver.

But, currently the best way is to utilize a Software-Defined Radio (SDR, for example an RTL-SDR v3 / v4, Nooelec SDR, RSP1 or HackRF) together with a 70cm band antenna (dipole should work for sondes in air as far as 100km, the best is a high gain Yagi, with this setup you could easily hear a radiosonde hundreds kilometers away) and a specialized software for a computer, laptop or a Raspberry Pi. On the internet you will find lots of tutorials for receiver setup, tracking and hunting of them. Also, mobile tracking devices gain popularity, such as Lilygo TTGO boards flashed with RDZsonde (suggested) or MySondy (alternative to rdz) firmwares.

**Kind note:** After each hunt, either successful or not, please change the radiosonde status on the previously mentioned trakcing sites. This will not only let many people save on fuel and patience, but also allow everyone to take a look on sounding statistics and other things. On the most simple site for tracking (SondeHub) you don't even need to create an account to change the sonde status, which only takes a minute. <br>
*It's an unpleasant feeling, when after driving dozens of kilometers in search for radiosonde you come across an empty field without any balloon traces.*

For more details about HAB and sonde hunting, please look on google and social media, there is a ton of valuable content.

</details>

## Terms of Use

<details>
<summary><b>GPL-3.0, some modules source-available, not for commercial use</b></summary>

**RS41-NFW** project (author - Franek *nevvman SP5FRA*) is released under the **GNU GPL-3.0 license**, with two clarifications new in this release (full details in [`LICENSING.md`](LICENSING.md)):

* Most of the firmware and the whole Sounding Software stay **GPL-3.0**, now with an explicit **linking exception** so the GPL code and the source-available modules below can legally share one compiled binary.
* The **sensor boom** acquisition/calibration and the **GPS readout** code are carved out as **Source-Available Modules** under the [RS41-NFW Source-Available License](LICENSE.source-available). You can read, build and use them for personal/non-commercial purposes, but not sell them or ship modified closed versions. Every covered function is marked in-source with an `// [RS41-NFW-SA]` banner.

This software is **open source** and **free to use for amateur projects**, **which cannot lead to profit** in any kind. This excludes usage of this firmware as a commercial product. **For commercial use, please contact me**. Bundled third-party code (Horus/Golay, STM32 variant files) keeps its own upstream license.
The creator of this project isn't at all responsible for any kind of harm made by devices operated with these instructions. Follow your local law about radio transmissions and balloon flights. Altough the firmware **tested successfully** on several dozen of flights, keep in mind that it is still a *hobbyst project*.

</details>

## People responsible for this project

<details>
<summary><b>Author, contributors and thanks</b></summary>

* Authors
  * **Franek SP5FRA 'nevvman'**
* Contributors - speical thanks to:
  * My dad, for his help in catching the radiosondes and suggestions
  * Erik PA0ESH - helped with lots of issues
  * Mark VK5QI - for help with GPS settings, Horus and sensors. New Horus v3 decoder.
  * zanco PE2BZ - for a test flight and other notes
  * Ludwik SP6MPL - for a few flights and big help in development
  * Mateusz SP3WRO - for test flights, kind words and help in development, and also his team
  * [radioszynka blog](https://radioszynka.pl/) team - for article about this project
  * Mark PC9DB - TX formats etc.
  * KB8RCO - big thread about APRS (also code to fix coordinate issue), WX use and others
  * whallman DF7PN - much help in discussions, frameCounter fix
  * Damian SQ2DEF and his team - SQ6KXY, Paweł, Lechu, McXander, wprzyb, Michał, Hubert...
  * obi7zik - thread about GPS power mode issue
  * OM3BC - big help in getting the RTTY to finally have a proper format and timings
  * maxkup14 - suggested accuracy of sensor measurements is affected by GPS (to be investigated) and successfully tested the RS41-NFW with 2025 `RSM425` revision!
  * People from *Radiosondy Polska* group - Jarosław, Wojtek... - kind words in a local group argument
  * People from horus_flights group - I can't remember all of you!
  * If I have missed anyone - sorry, please contact me

</details>

<details>
<summary><b>References and related projects</b></summary>

* [*RS41ng* - an inspiration for this project](https://github.com/mikaelnousiainen/RS41ng). RS41-NFW is **not** a fork and does **not** reuse code that originates from RS41ng - the two projects took inspiration from each other's ideas, but the RS41-NFW hardware sequences (radio, GPS, sensor boom) are implemented independently from the manufacturers' datasheets and reference material. Where formats are described as "compatible with RS41ng" it means on-air/wire-format interoperability, not shared source code.<br>
* [**RS41ng - issues discussion about new models and supporting them**](https://github.com/mikaelnousiainen/RS41ng/issues/92)
* [*RS41HUP* - also inspiration](https://github.com/darksidelemm/RS41HUP)<br>
* [*radiosonde_hardware* - made reversing the new version easier](https://github.com/bazjo/radiosonde_hardware)<br>
* [*RS* - decoders of radiosondes by Zilog80. The frame layout of the factory RS41 comes from there](https://github.com/rs1729/RS)<br>
* [*Horus Binary* - awesome HAB radio protocol](https://github.com/projecthorus/horusdemodlib)

</details>

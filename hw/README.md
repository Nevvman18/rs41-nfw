# RSM425 and RSM414 hardware

> This page describes the electronics of the sonde. To build, flash and configure the firmware, go to **[nfw.flada.ovh](https://nfw.flada.ovh)**: it has step-by-step instructions and shows where each connector and part is on the board.

* [References](#references)
* [Older vs newer](#older-vs-newer---how-do-i-know-which-one-im-holding-now)
* [Key components](#key-components)
  * [Power supply](#power-supply)
    * [Boost converter](#boost-converter)
    * [LDOs](#ldos)
    * [Hard wired logic](#hard-wired-logic)
  * [Microcontroller](#microcontroller)
  * [Frontend](#frontend)
  * [GPS](#gps)
  * [Radio](#radio)
  * [Interfaces](#interfaces)
    * [SPI Flash](#spi-flash)
    * [XDATA Port](#xdata-port)
    * [Internal expansion connector](#internal-expansion-connector)
    * [NFC interface](#nfc-interface)
* [Final hardware words](#final-hardware-words)

## References!
This guide has references to the [radiosonde_hardware repo](https://github.com/bazjo/radiosonde_hardware/tree/master/Vaisala_RS41), and is partially based on it. **Huge thanks** to the author for providing the description.<br>
This page mainly mentions **differences** between old and new revisions, details can be found on the page above.<br>
The component naming also refers to this document, as well as some pin definitions.

## Older vs newer - how do I know which one I'm holding now?
Open the enclosure and take out the PCB. On the back side of it (the one without battery holder), in the middle of the coil on the bottom, there should be a PCB model, that starts with `RSM...`<br>
* PCB model with a **last digit of '4' or '5'** (or simply **`RSM4x4`** or **`RSM4x5`**)- newer (**after ~2023**) version (for example `RSM414`, `RSM424`, `RSM425`)
* PCB model with a **last digit of '1' or '2'**, (or simply **`RSM4x1`** or **`RSM4x2`**) - *older* version (for example `RSM412`, `RSM421` etc.)

`RSM4x1` and `RSM4x2` seem to be really similar and share the same design, the same goes for `RSM4x4` and `RSM4x5`. The first ones get called the old ones, and the `x4 x5` revisions are the new ones. **RS41-NFW project is compatible with all of them.**



This guide describes the hardware of the newer sonde generation, the `RSM414` and `RSM425` revisions. They belong to the same new internal design (the `RSM4x4` / `RSM4x5` family) and share the same components and layout, so the description applies to both. The photos below show an `RSM414` board and, further down, an `RSM425` board.


# Key components
<table>
<tr>
<td width="50%" align="center"><b>RSM414 PCB - Front photo</b></td>
<td width="50%" align="center"><b>RSM414 PCB - Rear photo</b></td>
</tr>
<tr>
<td align="center"><img src="./photos/front.JPG" alt="RSM414 PCB - front photo" width="100%"/></td>
<td align="center"><img src="./photos/rear.JPG" alt="RSM414 PCB - rear photo" width="100%"/></td>
</tr>
</table>

<table>
<tr>
<td width="50%" align="center"><b>RSM425 PCB - Front photo</b></td>
<td width="50%" align="center"><b>RSM425 PCB - Rear photo</b> (without the RPM411 pressure board)</td>
</tr>
<tr>
<td align="center"><img src="./photos/rsm425_front.jpg" alt="RSM425 PCB - front photo" width="100%"/></td>
<td align="center"><img src="./photos/rsm425_back_withoutRPM411.jpg" alt="RSM425 PCB - rear photo, no RPM411" width="100%"/></td>
</tr>
</table>

**RSM425 PCB - Rear photo** (with the Vaisala RPM411 pressure board fitted to the internal expansion connector)
<p align="center">
<img src="./photos/rsm425_back_withRPM411.jpg" alt="RSM425 PCB - rear photo with RPM411" width="90%"/>
</p>

> [!NOTE]
> **Thanks for the RSM4x5 material:** big thanks to **Timo** for gathering the information about the `RSM4x5` revision, and to **Aki Salento** for taking the excellent `RSM4x5` photographs shown above.


## Power Supply
### Boost converter
The boost converter - probably `TPS61200` from Texas Instruments, is used in a standard circuit. It gets enabled via `Q501` P-MOSFET. `Q501` state can be changed via hardwired logic to switch the sonde power.

### LDOs
The same as previous revision.

### Hard wired logic
It is exactly the same, though an accurate description maybe useful for somebody.<br>
Previously mentioned `Q501` P-MOSFET is controlled via a smaller N-MOSFET `Q502`. The sonde is ON if the `Q502` has a HIGH state on the gate, and it powers off when the gate closes.

The sonde can be switched on via NFC 13.56MHz carrier signal on it's coil, which sends a rectified signal to the `Q502` gate.

The button `S501` on the bottom of the sonde can turn on the sonde via `R507` to bring the `Q502` gate to logic HIGH signal. The button status can also be checked with uC via `R509`/`R513`_`C524` voltage divider. The middle leg of the button voltage divider is connected to the uC IO `PA6`. The button voltage gets slightly higher when it's pressed.

The battery voltage can be measured by the MCU via `R508`/`R512`_`C523` voltage divider. The middle leg of this divider is connected to the `PA5` pin of the MCU.

Once the `Q502` gets a HIGH signal, it stays open via `R505`, which sends voltage from the battery to the MOSFET gate.

The sonde can be turned OFF by setting `PA9` MCU pin HIGH, which opens `Q503` N-MOSFET, that shorts the `Q502` gate directly to the ground. This closes the `Q501` and with that the boost converter EN and VIN pins don't receive power anymore.


## Microcontroller
<p align="center">
<img src="./photos/rs41-rsm414_uC.png" alt="pcb - front photo" width="40%"/>
</p>

As you can already know, it is a new STMicroelectronics [**STM32L412RBT6**](https://eu.mouser.com/datasheet/2/389/stm32l412c8-1851177.pdf) in a LQFP64 package. <br>
Like the previous revision, many of the IOs have RC (resistor-capacitor) low pass filters. <br>
**NOTE:** This description is a little bit outdated, all pin definitions of both revisions are available in the firmware file.

## Frontend
It is very similar to the previous version, please refer to the *radiosonde_hardware* repo.

## GPS
The GPS module in the new revision is the component that differs the most - this time it is a **uBlox M10050-KB** in a QFN28 package. The circuit around it seems like a standard implementation, with RF filters and probably an LNA chip, and standard coupling capacitors and RC low pass. <br>
The bad thing is that the only official document I could find about it was [this leaflet](https://content.u-blox.com/sites/default/files/UBX-M10050-KB_ProductSummary_UBX-20017986.pdf) which doesn't seem to be a complete datasheet. <br>
Luckily, the circuit implementation isn't hard to understand, so the UART pins were obvious to find. They are located on the right side of the chip, with RC filters before plated holes to the other side of the PCB, connected to pin 16 of the GPS as RX and 17 as a GPX TX. This GPS UART interface is then connected to the `PB6` and `PB7` pins of the uC.

## Radio
Nearly the same as in the previous rev.

It is a Silicon Labs **Si4032**. It uses the same 26MHz clock as the GPS module, so the RF frequency on the output is different then the one set in the registers. <br>
`desired_freq * 26/30 = output_freq`<br>
The register values can be calculated on [this site](https://www.makemehack.com/2020/12/how-to-change-the-tx-frequency-of-the-vaisala-rs41-radiosonde.html), altough the frequency calulation algorithm is already implemented in the firmware.

## Interfaces
### SPI Flash
The SOIC8 SPI flash memory footprint is also available here like in the previous version, probably to be used with a military RS41-SGM edition, that features a Radio Silence Mode. More about it in the *radiosonde_hardware* document.

### XDATA Port
The XDATA port is the same on all models, with the following pinout (schematic is a copy from the mentioned repo):
```
Pinout of XDATA connector                                    Pinout of connected ribbon cable
                 -------                                     
           GND  | o   o |  XDATA_RX(PB11)                    > 1  GND
                |       |                                      2  XDATA_RX(PB11)
XDATA_TX(PB10)  | o   o |  +3V_MCU                             3  XDATA_TX(PB10) 
               -        |                                      4  +3V_MCU
       V_Boost|   o   o |  VBAT                                5  V_Boost
               -        |                                      6  VBAT
       MCU_RST  | o   o |  SWCLK(PA14)                         7  MCU_RST
                |       |                                      8  SWCLK(PA14)
   SWDIO(PA13)  | o   o |  GND                                 9  SWDIO(PA13)
                 -------                                      10  GND
```

### Internal expansion connector
In the new revisions, connector pinout is left the same, description can be found in the *radiosonde_hardware*. The pressure sensor (`RPM411` module) is the only known one to use it, and has only one revision, without changes over time, so far.

The Vaisala **RPM411** is the original BARO-CAP pressure add-on board (as fitted to the RS41-SGP). It plugs into this internal connector on the rear of the sonde; RS41-NFW reads it when `pressureMode = 1`.

<table>
<tr>
<td width="50%" align="center"><b>RPM411 pressure board - Front photo</b></td>
<td width="50%" align="center"><b>RPM411 pressure board - Rear photo</b></td>
</tr>
<tr>
<td align="center"><img src="./photos/rpm411_front.jpg" alt="Vaisala RPM411 pressure board - front photo" width="100%"/></td>
<td align="center"><img src="./photos/rpm411_back.jpg" alt="Vaisala RPM411 pressure board - rear photo" width="100%"/></td>
</tr>
</table>

**How it works.** The big round can on the rear is the pressure sensor (BAROCAP): a capacitor that changes with the air pressure. Three analog switches connect it, a 15 pF reference capacitor (the smaller can) and an empty position in turn to a ring oscillator, the same idea as in the sensor boom. The microcontroller under the shield, an STM32F100C8, counts the oscillations, measures the temperature and sends everything over SPI. It also sends a pressure value that it has calculated itself, but this value is not accurate (see below). The schematic was drawn by TjarkG: [RPM411](https://github.com/TjarkG/RPM411).

**The clock comes from the sonde.** The module counts against a clock that the sonde puts out on `PA8` (MCO). The factory firmware supplies the external 24 MHz clock of the board, and so does RS41-NFW. With the internal RC oscillator of the sonde's MCU instead, the readings scatter by about 1 hPa and a measurement takes longer.

**Protocol**, worked out from logic-analyzer captures of a factory sonde. SPI2 (`PB13` SCK, `PB14` MISO, `PB15` MOSI), chip select `PB2`, pulsed for every byte. All numbers are little-endian, the checksum is CRC-16/CCITT-FALSE over everything before it.

```
request:  <command> <n> <n data bytes> <CRC-16> 00
answer:   <n> <n data bytes> <CRC-16>        (the factory firmware reads it 0.5 ms after the request)
```

| Command | Meaning | Answer |
| --- | --- | --- |
| `1` | start a measurement | none; the factory firmware asks for the result 167 ms later and repeats it all every second |
| `2` | read the result | 22 bytes: oscillation counts of the empty reference, the 15 pF reference and the sensor (`uint32` each), status (`uint16`), temperature in C and the module's own pressure in hPa (`float` each) |
| `3` | read the parameter with the given number (2 bytes) | `40` = serial number, `100`, `110` ... `270` = 18 coefficients of the pressure polynomial (`float` each), `10` = probably the version, `30` = probably the status. The factory firmware reads them once after power-on, one every 60 ms |

**From the counts to the pressure.** The factory firmware sends the counts to the ground station, which computes the pressure with the same 18 coefficients (they are also in the calibration data that every RS41-SGP transmits). With `c100` ... `c270` for the coefficients and `t` for the temperature of the module in C:

```
x = c160 * (count of 15 pF - count of empty) / (count of sensor - count of empty)

p =   c100 + c110*x + c120*x^2 + c130*x^3 + c140*x^4 + c150*x^5
  + ( c170 + c180*x + c190*x^2 + c200*x^3 + c210*x^4 + c220*x^5 ) * t
  + ( c230 + c240*x + c250*x^2 + c260*x^3 ) * t^2
  +   c270 * t^3                                                          [hPa]
```

This polynomial is known from the open-source decoders of the RS41 ([rs1729/RS](https://github.com/rs1729/RS)). Checked on 21 official soundings from the ground to 40 hPa (22 km): multiplied by the factor of the ground check, it gives the official pressure within 0.02 % (one of them: 0.07 %). One count of the sensor is worth 0.07 hPa near the ground, 0.012 hPa at 100 hPa and 0.009 hPa at 10 hPa.

**The module's own pressure is wrong.** It comes from the same coefficients, but the module groups them in another way: `c170`-`c200` go with `t`, `c210`-`c240` with `t^2` and `c250`-`c270` with `t^3` (powers of `x` from 0 up in each group). That reproduces its value within 0.0003 hPa in captures of three modules. The temperature is therefore compensated wrongly and the error grows with the distance from 0 C. With the coefficients of 250 modules, the module's own pressure compared with the formula above:

| Pressure | Module at | Typical error | Smallest to largest |
| --- | --- | --- | --- |
| 1000 hPa | 35 C | +5.3 hPa | +2.0 to +10.3 hPa |
| 1000 hPa | 25 C | +4.0 hPa | +1.6 to +7.5 hPa |
| 1000 hPa | 10 C | +1.7 hPa | +0.7 to +3.2 hPa |
| 1000 hPa | 0 C | 0 | 0 |
| 1000 hPa | -10 C | -1.8 hPa | -3.4 to -0.8 hPa |
| 300 hPa | -15 C | -0.3 hPa | -0.5 to -0.1 hPa |
| 100 hPa | -20 C | -0.15 hPa | -0.3 to 0 hPa |
| 10 hPa | -20 C | -0.07 hPa | -0.2 to 0 hPa |

RS41-NFW computes the pressure from the counts. It repeats the calculation of the module as well, to be sure that the coefficients have been read correctly.

**In flight the module reads a little too low.** The factor of the ground check is right near 1000 hPa. In thin air the official pressure of RS41-SGP sondes (module times factor) falls behind the one that follows from the GPS altitude and the measured temperature. This happened with every module in 23 flights. 17 sondes without the module, analysed in the same way, show no difference (0.002 hPa on average):

| Altitude | 5 km | 10 km | 15 km | 20 km | 24 km | 28 km | 32 km |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Too low by | 0.17 hPa | 0.29 hPa | 0.35 hPa | 0.36 hPa | 0.37 hPa | 0.38 hPa | 0.40 hPa |

It behaves like a zero error of the sensor, `c * (1 - p / 1000 hPa)`, and follows the factor: `c` is about 0.23 hPa for every 0.001 of the factor above 1 (correlation 0.75, 0.07 hPa left over). This is within the specification of the RS41-SGP, but at 10 hPa it is 4 % of the pressure. On the way down the module reads too high instead, because the airflow raises the pressure in the housing. The error is 0.72 of the dynamic pressure `rho * v^2 / 2`, which is 1 hPa at 80 m/s and 10 hPa. This factor was determined from one half of the flights and tested on the other half. There it reduced the difference between the ascent and the descent from 0.16-0.31 to 0.06-0.08 hPa (at pressures below 60 hPa). RS41-NFW corrects both.

### NFC interface
Besides the lack of the `C604` capacitor (but the footprint is still there?) the circuit looks the same as the one before. <br>
There is no NFC chip on the board. The coil at the lower edge is connected only to a few simple parts:
* the rectified field of the phone switches the sonde on, through the gate of `Q502`,
* a detector converts the signal of the phone, which sends data as short gaps in its field, into pulses on `PA11`,
* a transistor on `PA10` loads the coil. The phone notices that in its own field, and this is how the sonde answers.

The firmware does everything else. On RSM4x4 and RSM4x5 RS41-NFW works as a read-only NFC Forum Type 5 tag (ISO/IEC 15693) with a web address in it, see [NFC in the Operation Manual](../fw/OPERATION_MANUAL.md#nfc-rsm4x4--rsm4x5) and `nfc.h`:
* the phone sends 2 bits every 75.5 μs, encoded in the position of one 9.4 μs gap. An interrupt on `PA11` stores the time of each gap. The beginning of the pulse is delayed, and the delay grows with the strength of the field: with different phones the pulse was 3.8 to 9.1 μs long. The end of the pulse is exact, so the firmware uses the end,
* the answer has to begin 320.9 μs after the end of the last gap, give or take 2.3 μs. It switches the load at 423.75 kHz, 26.5 kbit/s. `TIM1` with two DMA channels generates it, so the rest of the firmware keeps running.

While a phone is near, `PA6` reads as if the button were pressed: the field and the button bring up the same gate.


## Final hardware words
If you didn't find an answer for your question about the sonde hardware in this text, please visit the previously mentioned *radiosonde_hardware*, which provides more detailed descriptions of some components.<br>
Feel free to ask in the issues here about any features :)

[def]: #power-supply

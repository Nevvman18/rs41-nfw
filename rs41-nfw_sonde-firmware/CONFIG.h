/*
 * ============================================================
 *  RS41-NFW  -  FIRMWARE CONFIGURATION FILE
 * ============================================================
 *
 *  All user-configurable settings for RS41-NFW are in this
 *  file. Edit the values below to configure the firmware.
 *  Do NOT edit settings inside the main .ino source file.
 *
 *  Please read every comment carefully before changing values.
 *  Up-to-date documentation:  https://github.com/Nevvman18/rs41-nfw
 *
 *  GPL-3.0 (see LICENSING.md)  |  Franek Łada (nevvman, SP5FRA)
 * ============================================================
 */

#ifndef NFW_CONFIG_H
#define NFW_CONFIG_H


/* ============================================================
   SECTION 1 - BOARD REVISION
   Uncomment exactly ONE line below to match your PCB.
   The PCB revision is printed at the bottom of the board.
   ============================================================ */

// #define RSM4x4   // RSM4x4 or RSM4x5  (STM32L412RBT6,  LQFP64) - newer boards
// #define RSM4x2   // RSM4x2 or RSM4x1  (STM32F100C8T6B, LQFP48) - older boards



/* ============================================================
   SECTION 2 - TX TIMING CONFIGURATION

   GPS-clock synchronised transmission intervals.

   [mode]TimeSyncSeconds
       5 s and above - GPS-clock synced: transmit every N seconds, aligned to
       the top of the hour. Example: 15 → :00, :15, :30, :45 of each minute.

       0-4 - SIMPLE FAST-TX: setting a data mode (Horus V3/V2, APRS, RTTY,
       Morse) below 5 s switches the whole sonde to a plain fast loop with NO
       GPS-clock sync and no offsets. Each cycle it refreshes the GPS and the
       sensor boom, transmits every enabled mode back-to-back, then waits this
       many seconds. 0 = no wait = as fast as possible. The real rate is still
       bounded by one packet's air-time plus a GPS/sensor read (~4-5 s for a
       Horus V3 packet). The GPS operation mode you chose is not changed. The
       sensor boom is refreshed every cycle, unless its power saving (Section
       15) is on, in which case only every sensorBoomPowerSavingInterval.

       In short: below 5 s the scheduler is oriented for data DENSITY, not
       clock synchronisation. Keep the interval at 5 s or above if you want the
       GPS-clock-synced slots and offsets back (e.g. to interleave several
       sondes on one frequency, or land packets on exact times).

       To DISABLE a mode use the Enable switch in its own section (4-9) - in fast
       mode a 0 interval means quickest, not off. (A short Pip interval alone does not trigger
       fast mode, as Pip is only a beacon; Pip=0 still disables Pip. Pip is
       still sent each cycle when fast mode is on for another mode.)

   [mode]TimeSyncOffsetSeconds
       Additional delay after each interval slot before transmitting.
       Example: period=15, offset=2  →  transmits at :02, :17, :32, :47.
       Useful for separating multiple sondes in the air simultaneously.

   NOTE: if you want tight synchronisation together with fast transmissions,
   consider disabling the Data Recorder (Section 24). One data-recorder packet
   takes a long time to send and can overrun its slot, briefly drifting onto the
   transmissions of other sondes nearby.
   ============================================================ */

// Pip (carrier pulse):
constexpr uint16_t pipTimeSyncSeconds        = 15;
constexpr uint16_t pipTimeSyncOffsetSeconds  = 0;

// Horus Binary V3:
constexpr uint16_t horusV3TimeSyncSeconds        = 15;
constexpr uint16_t horusV3TimeSyncOffsetSeconds  = 0;

// Horus Binary V2:
constexpr uint16_t horusTimeSyncSeconds        = 15;
constexpr uint16_t horusTimeSyncOffsetSeconds  = 0;

// APRS:
constexpr uint16_t aprsTimeSyncSeconds        = 30;
constexpr uint16_t aprsTimeSyncOffsetSeconds  = 0;

// RTTY:
constexpr uint16_t rttyTimeSyncSeconds        = 15;
constexpr uint16_t rttyTimeSyncOffsetSeconds  = 0;

// Morse (a telemetry message takes about 33 s with morseUnitTime = 40, so 60 or more is a sensible
// period; at 15 a message goes out every 45 s and the other modes wait for it):
constexpr uint16_t morseTimeSyncSeconds        = 15;
constexpr uint16_t morseTimeSyncOffsetSeconds  = 0;


/* ============================================================
   SECTION 3 - RADIO GENERAL
   ============================================================ */

bool radioEnablePA = true;   // Master enable for the radio power amplifier


/* ============================================================
   SECTION 4 - PIP MODE
   Simple unmodulated carrier burst - a beacon that marks the transmitter's
   presence (e.g. for direction finding).
   ============================================================ */

constexpr bool pipEnable       = false;  // Enable Pip TX
constexpr float  pipFrequencyMhz = 432.7; // TX frequency (MHz)
constexpr uint16_t pipLengthMs  = 100;    // Carrier pulse length (ms)
constexpr uint16_t pipRepeat    = 3;      // Pulses per TX window
constexpr int8_t   pipRadioPower = 7;
// TX power:  0=-1 dBm (~0.8 mW)  1=2 dBm (~1.6 mW)  2=5 dBm (~3 mW)
//            3=8 dBm (~6 mW)     4=11 dBm (~12 mW)   5=14 dBm (25 mW)
//            6=17 dBm (50 mW)    7=20 dBm (100 mW)


/* ============================================================
   SECTION 5 - HORUS BINARY V3 MODE
   3rd-generation 4FSK protocol from Project Horus.
   Encoder by Mark Jessop VK5QI.
   No external payload ID needed - callsign is in the packet.
   See: https://github.com/xssfox/horusbinaryv3

   horusV3ExtraSensorsEnable adds telemetry fields to each standard packet:
     temperatures.custom1     - temperature of the humidity module (extHeaterTemperatureValue)
     extraSensors p3, o3ppb   - ozone partial pressure (mPa) and mixing ratio (ppbv), only with
                                an OIF411 ozone sonde (xdataPortMode 3)
   GNSS, flight and heater diagnostics are not in the standard packet: the Data Recorder
   sends them (Section 24). Leaving this false gives the same payload fields as Horus V2.
   ============================================================ */

constexpr bool horusV3Enable = true;   // Enable Horus V3 TX

constexpr float horusV3FreqTable[] = {437.6};
// Frequency table (MHz). Sonde cycles through all entries each TX window.
// Multi-frequency example: {437.6, 434.714, 433.8}
// lowAltitudeFastTxMode and dataRecorder always use the first entry.

#define HORUS_V3_CALLSIGN "4FSKTEST-V3"
// Payload callsign: 1 to 15 characters, only letters, digits, - and /. Each one adds 6 bits to the packet.

constexpr int8_t   horusV3RadioPower  = 5;    // TX power (see Pip section for key)
constexpr bool     horusV3ExtraSensorsEnable = true; // Include extended telemetry fields (see above)

// Shared Horus V2/V3 settings:
constexpr uint16_t horusBdr          = 100;   // Symbol rate (baud), default 100. Two bits per symbol.
constexpr int8_t   horusPreambleLength = 8;   // Preamble length (bytes, 4 symbols each); default 8 = 0.32 s at 100 baud


/* ============================================================
   SECTION 6 - HORUS BINARY V2 MODE
   NOTE: Horus V3 is strongly preferred - V2 is included for
   compatibility with older receiver installations only.
   Obtain your payload ID:
   https://github.com/projecthorus/horusdemodlib/issues
   ============================================================ */

constexpr bool horusEnable = false;   // Enable Horus V2 TX

constexpr float horusFreqTable[] = {437.6};
// Same format as horusV3FreqTable.

constexpr uint16_t horusPayloadId  = 256;  // Horus V2 payload ID (get yours at link above)
constexpr int8_t   horusRadioPower = 5;    // TX power (see Pip section for key)


/* ============================================================
   SECTION 7 - APRS MODE
   ============================================================ */

constexpr bool aprsEnable = true;   // Enable APRS TX

constexpr float aprsFreqTable[] = {432.5};
// Same format as horusV3FreqTable.
// lowAltitudeFastTxMode uses the first entry only.

char aprsCall[]   = "N0CALL";       // Your amateur radio callsign - USE UPPERCASE LETTERS ONLY (lowercase may not be decoded correctly; the firmware does not convert case)
constexpr char aprsComment[] = " NFWv79";   // Comment appended to every APRS packet

constexpr char aprsSsid          = 11;       // Callsign SSID
constexpr char aprsDigi[]        = "WIDE2";  // Digipeater callsign
constexpr char aprsDigiSsid      = 1;        // Digipeater SSID
constexpr char aprsSymbolOverlay = 'O';      // 'O' = balloon icon, '_' = WX station
constexpr char aprsSymTable      = '/';      // Symbol table: '/' = primary (balloon, WX station and most others);
                                             // a digit or a capital letter = alternate table, with that character drawn on the icon

/* APRS operation mode:
   1 - Standard NFW HAB tracker format. Fields in the comment, all whole numbers:
         F = packet number                 S = satellites used
         V = battery (mV)                  C = climb rate (cm/s)
         I = temperature on the PCB (C)    T = air temperature (C)
         H = humidity (%RH)                P = pressure (0.1 hPa, so 10132 = 1013.2 hPa)
         J = GNSS integrity warning, 1 = the position may be false (Section 14)
         R = board: 4 = RSM4x4/4x5, 2 = RSM4x2/4x1
   2 - Weather report (APRS WX format): temperature, humidity and pressure; the battery
       voltage follows as text. A value that cannot be measured is left out. The pressure is
       the one at the sonde. A weather station (Section 10b) always uses this format, there
       with the pressure reduced to sea level.
   Before the first GPS fix there is no position to report. The sonde then sends a status
   report with the fields of mode 1 ("No GPS fix F1S0V3012...") and does not appear on maps. */
constexpr int8_t aprsOperationMode = 1;
constexpr int8_t aprsRadioPower    = 7;   // TX power (see Pip section for key)


/* ============================================================
   SECTION 8 - RTTY MODE
   UKHAS-compliant RTTY. Improvements by OM3BC - thank you!
   ============================================================ */

#define CALLSIGN "N0CALL"   // Callsign for RTTY and Morse

constexpr bool rttyEnable        = false;  // Enable RTTY TX
constexpr float  rttyFrequencyMhz  = 434.6; // TX frequency (MHz)
constexpr uint16_t rttyBitDelay   = 10000;  // Bit period (µs): 22000≈45 Bd, 13333≈75 Bd, 10000≈100 Bd
constexpr uint8_t  rttyBits       = 7;      // Character bit width (7 or 8)
constexpr float    rttyStopBits   = 2;      // Stop bits (1, 1.5, or 2)
#define RTTY_RADIO_MARK_OFFSET  0x03        // Radio register value for mark tone
#define RTTY_RADIO_SPACE_OFFSET 0x01        // Radio register value for space tone
constexpr int8_t   rttyRadioPower = 7;      // TX power (see Pip section for key)


/* ============================================================
   SECTION 9 - MORSE MODE
   Sends letters, digits and - . / = ? - any other character becomes a pause.
   ============================================================ */

constexpr bool morseEnable        = false;  // Enable Morse TX
constexpr float  morseFrequencyMhz = 434.6; // TX frequency (MHz)
constexpr uint16_t morseUnitTime  = 40;     // Unit time (ms); dot = 1 unit, dash = 3 units
constexpr int8_t   morseRadioPower = 7;     // TX power (see Pip section for key)

// Beacon mode: instead of live telemetry, transmit a fixed custom text.
constexpr bool morseBeaconMode    = false;  // false = telemetry Morse, true = fixed-text beacon
constexpr char morseBeaconText[]  = "N0CALL BEACON"; // Text sent each TX window in beacon mode (empty = CALLSIGN)
constexpr uint8_t morseBeaconRepeat = 1;    // Times the text is repeated per TX window (min 1)


/* ============================================================
   SECTION 9b - NFW SOUNDING PROTOCOL   (RSM4x4 / RSM4x5 only)

   For atmospheric soundings: a digital signal like in an
   original radiosonde, GFSK at 4800 bit/s with Reed-Solomon error
   correction. One frame per second with all measurements, their raw
   values, position, velocity and state of the sonde. It is received
   in the "Sounding Protocol" section of the Sounding Software with an RTL-SDR.

   It has no time slots. The frames are sent in the gaps between the
   other modes, which keep their slots. After landing the interval is
   10 s, to save the battery for the recovery. Like all modes it is
   silent while improvedGpsPerformance waits for the first GPS fix.

   It needs more energy than any other mode: the radio transmits 37 %
   of the time and takes about 75 mA meanwhile at 100 mW, 28 mA on
   average. A lower power saves some of it (50 mW: 23 mA).
   ============================================================ */

#ifdef RSM4x4
constexpr bool   soundingEnable       = false;
constexpr float  soundingFrequencyMhz = 437.7;     // TX frequency (MHz). The signal is 5.3 kHz wide (99 % of its power)
constexpr int8_t soundingRadioPower   = 7;         // TX power (see Pip section for key)
constexpr char   soundingCallsign[]   = "N0CALL";  // Your callsign or the name of the sonde, up to 10 characters
#endif


/* ============================================================
   SECTION 10 - FOX-HUNT MODE
   Separate from HAB operation. Transmits FM melody and/or a
   Morse marker on a fixed frequency. The GNSS receiver and the
   sensors stay off; foxHuntTransmissionDelay adds pauses that
   save the battery.

   LED behaviour in fox-hunt mode:
     Green blinking - OK
     Orange         - warning (e.g. low battery)

   NOTE: The Morse marker is transmitted in CW (not FM).
         Use a SSB/CW receiver to decode it.
   ============================================================ */

constexpr bool foxHuntMode                       = false; // Enable fox-hunt mode
constexpr bool foxHuntFmMelody                   = true;  // Transmit FM melody
constexpr bool foxHuntCwTone                     = false; // Transmit a 10 s CW tone, after the melody if that is on too
constexpr bool foxHuntMorseMarker                = true;  // Transmit Morse marker after melody (CW)
constexpr char foxMorseMsg[]                     = "N0CALL N0CALL FOX";
constexpr bool foxHuntLowVoltageAdditionalMarker = true;  // Send extra marker when battery is low
constexpr char foxMorseMsgVbat[]                 = "N0CALL N0CALL FOX 11.123456 12.456789";
constexpr float    foxHuntFrequency         = 434.5; // TX frequency (MHz)
constexpr uint16_t foxHuntTransmissionDelay = 0;     // Delay between TX cycles (ms)
constexpr int8_t   foxHuntRadioPower        = 7;     // TX power (see Pip section for key)


/* ============================================================
   SECTION 10b - WEATHER STATION MODE
   Separate from HAB operation, for a sonde that stays in one place. It measures the
   weather and sends an APRS weather report every stationReportInterval. The other radio
   modes and everything that belongs to a flight stay off. With aprsEnable = false the
   radio stays silent and the values are available on the cable only (Section 12).

   Position:  With the GNSS receiver on (gpsOperationMode 1 or 2) the station averages its
              altitude for two minutes and then switches the receiver off until the next
              start. With gpsOperationMode 0 it uses gpsLat, gpsLong and gpsAlt. As long as the
              position is not known, the readings go out as an APRS status report ("No GPS fix
              ..."), which does not appear on maps; the first one after one interval.
   Values:    Averages of the last minute before the report. With the cable port on
              (xdataPortMode 1 or 4) the station measures all the time, otherwise only for
              two minutes before each report, which saves the battery.
   Pressure:  Only from an RPM411 (pressureMode 1), reduced to sea level (altimeter setting,
              QNH), as weather networks expect it. 8 m of altitude error make 1 hPa, so for
              an exact pressure use gpsOperationMode 0 and take the altitude from a map.
   Humidity:  A sensor left outside collects water and dirt. The station cleans it like the
              start-up check does, 30 s at 138 °C: every stationReconditioningHours, and
              earlier if it stays wet (30 minutes above 102 %RH or 3 hours above 97 %RH;
              if that does not help, again after 2, 4 and then every 8 hours). The heat disturbs the
              readings, so the temperature is left out for the next 3 minutes and the
              humidity for 5.
   Calibration: use the factory one (Section 15b). With the NFW calibration run the automatic
              one once indoors, enter its three results by hand and switch it off (Sections 16
              and 17). Otherwise the station would calibrate again after every power cut and
              assume that the air has the temperature environmentStartupAirTemperature.

   Set your callsign and frequency in Section 7. The usual SSID of a weather station is 13.

   LED, a short flash every 30 seconds:
     Green  - OK
     Orange - the position is not known yet
     Red    - a fault: sensor boom, RPM411, start-up check or low battery
   ============================================================ */

constexpr bool     weatherStationMode         = false; // Enable weather station mode
constexpr uint16_t stationReportInterval      = 600;   // Time between reports (s), at least 60. More often than every 5 minutes only loads the channel
constexpr uint16_t stationReportSpread        = 30;    // Each interval is changed by a random time of up to this many seconds (+ or -), so that two stations do not keep colliding
constexpr uint16_t stationReconditioningHours = 24;    // Longest time between two cleanings of the humidity sensor (h); 0 = never clean it


/* ============================================================
   SECTION 11 - STATUS LEDs

   LED meanings during normal operation:
     Solid Green           - all OK, GPS fix held, no warnings. Ready / flying normally.
     Solid Orange          - running OK but no solid GPS fix yet (fewer than 5 satellites).
     Solid Red             - an error is active (sensor-boom fault, RPM411 fault,
                              calibration error or battery warning).
     Off                   - LEDs disabled, or above ledAutoDisableHeight.

   LED meanings during startup and calibration:
     Solid Red             - hardware initialisation right after power-on (stages 01-04).
     Blinking Orange       - calibration in progress (temperature / reconditioning /
                              zero-humidity). The module is hot (~140 C) - keep clear of the boom.
     Red blinks            - an error during start-up or calibration (e.g. sensor-boom
                              fault or calibration error).
     Green ×5              - boot complete, system started, entering normal operation.
   ============================================================ */

bool           ledStatusEnable      = true;   // Enable status LEDs
constexpr int16_t ledAutoDisableHeight = 1000; // Altitude (m) above which LEDs turn off; 0 = never


/* ============================================================
   SECTION 12 - XDATA PORT / INSTRUMENTS

   Mode 0 - disabled
   Mode 1 - combined log + telemetry (recommended): human-readable [info]/[warn]/[err] lines
            AND periodic compact $NFW telemetry frames readable by Ground Control Software at nfw.flada.ovh
   Mode 3 - OIF411 ozone sonde (9600 bps) - see Section 12b for OIF411 settings
   Mode 4 - simple list of values (115200 bps) for data loggers and your own projects: one line
            about every xdataListInterval in a weather station, every few seconds in flight
              Tair=20.1C; Trh=25.2C; RH=45.3%; Prpm=1003.25hPa; ... Ubat=3.02V; ... state=ok
            A value that is not available is left out. All the names are explained in the
            Operation Manual.
   (Mode 2, the old raw-NMEA GPS bridge, was removed in v68: the GPS now runs
    the binary UBX protocol, so there is no NMEA stream to echo.)
   ============================================================ */

constexpr uint8_t  xdataPortMode     = 1;    // XDATA port mode (see above)
constexpr uint16_t xdataListInterval = 1000; // Mode 4: time between two lines (ms), at least 100. A measurement takes 0.4 s, with an RPM411 0.6 s


/* ============================================================
   SECTION 12b - OIF411 OZONE SONDE SETTINGS  (active when xdataPortMode = 3)

   The OIF411 measures atmospheric ozone by electro-chemical cell (ECC).
   The firmware decodes the cell current and computes ozone partial pressure
   and ppbv internally.

   For accurate results:
   • Use the RPM411 for pressure (pressureMode 1): the pump efficiency and the background
     current are corrected with it.
   • Prepare the solutions as the manual of your ozone sensor says. The usual ones (WMO/ASOPOS)
     are 1 % KI with full buffer for the SPC-6A and 0.5 % KI with half buffer for the EN-SCI.
     The anode solution is the same cathode solution saturated with KI.
   • Fill the cathode with exactly 3.0 cm³ of its solution first, wait 2 minutes, then the
     anode with 1.5 cm³ of the anode solution.
   • Measure the pump time (T100) of your sensor before launch and set ozonePumpTime.
   • Let the background current settle while the sensor draws air through the ozone-destruction
     filter and enter it as ozoneBackgroundCurrent. WMO/ASOPOS recommends below 0.05 μA.
   • The Data Recorder is very strongly recommended to log full OIF411 telemetry.
   ============================================================ */

constexpr float ozonePumpTime          = 28.5f;   // Pump time for 100 ml of air [s]; measure it with a bubble flow meter before launch
constexpr float ozoneBackgroundCurrent = 0.015f;  // Background current I0 [μA]; measure it through the ozone-destruction filter


/* ============================================================
   SECTION 13 - POWER MANAGEMENT
   ============================================================ */

float vBatWarnValue        = 0;     // Battery warning voltage (V); 0 = disabled
float batteryCutOffVoltage = 0;
// Auto power-off after 10 s below this voltage (V); 0 = disabled.
// Useful for NiMH (damage below 0.8 V/cell). Set 0 for Li or maximum runtime.

constexpr bool ultraPowerSaveAfterLanding = false;
// RSM4x4/4x5 only. 20 min after landing: GPS, sensors and heaters off, TX every 3 min (Horus+APRS only).
// Useful for maximising battery life before recovery. It ends only at power-off, so it waits while the GPS position
// is doubtful (Section 14) or the air is colder than -40 C: the sonde may still be in the air then.


/* ============================================================
   SECTION 14 - GNSS CONFIGURATION

   uBlox receiver operation mode (gpsOperationMode):
     0 - GNSS fully OFF (stationary WX station; set coordinates below)
     1 - Always ON / max performance (highest power, fastest updates)
     2 - NFW Intelligent GNSS Algorithms (default, recommended). On RSM4x4 (M10)
         this is the full adaptive constellation + power-tier manager; on RSM4x2
         (G6010, which has only a power-save nav mode) it switches to power-save
         once satellites are comfortably above ~9, and back to max when scarce.
   ============================================================ */

uint8_t gpsOperationMode = 2;

/* NFW Intelligent GNSS options (RSM4x4 / M10, active in operation mode 2). The
   power figures are rough, relative to continuous max-performance tracking:
   m10ConstellationOptimization - auto-shed constellations by fix strength: drops only
                                  Galileo at a strong fix (keeps GPS + BeiDou/GLONASS + SBAS),
                                  a modest ~5% GNSS-power saving. Off by default.
   m10AggressiveOpt             - save more: with the option above, drops Galileo and the secondary
                                  GNSS already at a moderate fix (11-15 satellites), and cyclic
                                  tracking starts there too. May reduce tracking quality.
   m10CyclicTracking            - cyclic power-save tracking once the fix is strong: the
                                  receiver sleeps between fixes (~40-70% less GNSS power,
                                  scaling with the cyclic period).
                                  IMPORTANT - the M10 power-save modes will NOT run with the
                                  BeiDou B1C signal or with SBAS (u-blox M10 integration
                                  manual). So cyclic tracking REQUIRES gpsSecondaryGnss = 1
                                  (BeiDou B1I only) or 2 (GLONASS only) AND gpsSbasEnable =
                                  false. If B1C (gpsSecondaryGnss = 0) or SBAS is on, cyclic
                                  tracking is ignored and the receiver stays continuous - the
                                  firmware checks this (m10CyclicTrackingUsable) so a bad combo
                                  never sends a command the M10 would reject. The Firmware
                                  Builder enforces the same interlock with a warning.
   m10CyclicPeriodSec           - cyclic on/off period in seconds (longer = more saving,
                                  slower position updates)
   m10SuperS                    - u-blox Super-S adaptive power management (extra fine-grained
                                  saving on top of the above) */
constexpr bool     m10ConstellationOptimization = false;
constexpr bool     m10AggressiveOpt             = false;
constexpr bool     m10CyclicTracking            = false;  // OFF by default: the accuracy-focused default
                                                          // GNSS set (B1C + GLONASS + SBAS) is not PSM-legal.
                                                          // To use it, set gpsSecondaryGnss to 1 or 2 and gpsSbasEnable false.
constexpr uint8_t  m10CyclicPeriodSec           = 10;   // cyclic-tracking period (s)
constexpr bool     m10SuperS                    = true;

/* Set the dynamic model chosen below (gpsDynamicModel). Required above 12 km: that is the
   altitude limit of the receiver's own default model (Portable). Set false only for
   stationary use on the ground. */
constexpr bool ubloxGpsAirborneMode = true;

/* ---- Native UBX data path (v68: the GPS is driven entirely in binary UBX,
   NMEA is disabled). These control the UBX solution stream. ---- */

/* GPS solution / output rate in Hz (1, 2 or 4). The firmware reads the newest
   streamed fix the instant it arrives (no fixed ~1 s wait like the old NMEA
   path). 2 Hz is a good responsiveness/power balance; 4 Hz is heaviest and is
   near the u-blox 6 limit. */
constexpr uint8_t gpsUpdateRateHz = 2;

/* Dynamic model, applied when ubloxGpsAirborneMode is true (that switch is just
   the master "set a custom dynamic model" enable; this picks which one):
     0 = Portable      2 = Stationary    3 = Pedestrian   4 = Automotive
     5 = Sea           6 = Airborne <1g  7 = Airborne <2g 8 = Airborne <4g
   6 (Airborne <1g) is the default and the right choice for a high-altitude
   balloon; 8 (<4g) tolerates higher accelerations; 2 (Stationary) suits a fixed
   WX station. */
constexpr uint8_t gpsDynamicModel = 6;

/* Secondary GNSS (RSM4x4 / M10 only). Besides GPS, Galileo and SBAS (gpsSbasEnable), this
   picks what else the single-band M10 tracks. gpsSecondaryGnss:
     0 - BeiDou (B1C) + GLONASS. BeiDou's modern B1C signal shares the 1575.42 MHz L1
         centre with GPS/Galileo, so the single-band receiver CAN process it together with
         GLONASS - the most satellites (GPS + Galileo + BeiDou-3 + GLONASS). Default.
     1 - BeiDou (B1I) only. The older B1I signal is on its own frequency (1561.098 MHz),
         away from the crowded 1575 MHz L1 band, so it is more resilient to interference or
         jamming centred on L1 - but it cannot run alongside GLONASS on this receiver, and
         it tracks fewer constellations overall.
     2 - GLONASS only.
   Note: B1I (mode 1) cannot coexist with GLONASS because it needs a separate RF path at
   1561 MHz; using BeiDou's B1C signal instead is what makes mode 0 possible.
   Power-save note: BeiDou B1C is NOT allowed in the M10 power-save modes, so mode 0 is
   incompatible with m10CyclicTracking - use mode 1 (B1I) or 2 (GLONASS) for cyclic tracking
   (and turn gpsSbasEnable off).
   QZSS is a separate regional system whose satellites are only visible over Japan, East/
   South-East Asia, Australia and the west Pacific - off by default, turn it on only if you
   launch inside that region. The older u-blox 6 boards ignore all of this. */
constexpr uint8_t gpsSecondaryGnss = 0;  // 0 = BeiDou B1C + GLONASS, 1 = BeiDou B1I only, 2 = GLONASS only
constexpr bool gpsQzssEnable = false;  // regional (Asia-Pacific only); no effect elsewhere

/* Extra u-blox options (v68). Each is checked against the receiver's ACK; a
   rejected one is logged (gpsCfgNakCount) but never blocks operation. */
constexpr bool gpsSbasEnable             = true;  // SBAS (EGNOS/WAAS/MSAS): differential corrections plus an extra ranging source.
                                                  // Must be false to use m10CyclicTracking (the M10 cannot process SBAS in power-save mode).
constexpr bool gpsAssistNowAutonomous    = true;  // predict orbits on-board -> much faster re-acquisition after signal loss
constexpr bool gpsSpoofingDetection      = true;  // RSM4x4/4x5: ask the receiver if it sees signs of spoofing (UBX-NAV-STATUS). They
                                                  // raise the integrity warning, see below
constexpr bool gpsHardwareJammingMonitor = true;  // RSM4x4/4x5: read the interference level, 0..255 (UBX-MON-RF). It is only
                                                  // reported, a high level does not raise the warning

/* GPS interference. A jammed receiver has no fix. A deceived receiver (spoofing) has a wrong fix, usually
   on the ground. On all boards the firmware compares each fix with the previous ones and treats it as
   doubtful after a jump that is impossible for a sonde: over 3 km plus 50 m/s up or 250 m/s down since the last good
   altitude, or over 20 km plus 200 m/s to the side. The first fix has to agree roughly with an RPM411, if there is one.
   The position is transmitted as it is, but with the integrity warning (J1 in APRS). Until the track is
   back where the sonde can be, or moves like one, it does not count for launch, burst, landing, the
   highest altitude and the pressure. An RPM411 follows the flight in the meantime. */

/* Satellites engine profile - satellite acceptance vs power. Sets the receiver's
   minimum-elevation and C/N0 (signal-strength) masks. More sensitive settings
   keep weaker and lower satellites for better availability/accuracy at the cost
   of a little more power.
     0 = Max sensitivity     (0 deg elevation, low C/N0 - fight for every satellite) - default
     1 = Balanced            (4 deg elevation, moderate C/N0)
     2 = Ultra power saving  (8 deg elevation, high C/N0) */
constexpr uint8_t gpsTrackingProfile = 0;

/* GPS timeout watchdog - resets the GPS module only after it stays unhealthy (no fix, or
   solutions stopped refreshing) for this many ms without interruption. A brief dip to a few
   or zero satellites does not count - the countdown is cancelled the moment the fix recovers.
   0 = disabled. Recommended: 900000 ms (15 min). */
unsigned long gpsTimeoutWatchdog = 900000;

/* Improved GPS fix performance:
   While GPS has fewer than 4 satellites, the Si4032 radio is silenced for
   radioSilenceDuration ms. Si4032 produces wideband spurious emissions that
   desensitise the GPS receiver; silencing it dramatically speeds up cold starts.
   Still no fix after that time: the sonde transmits for just as long, then it is
   silent again, and so on, so it can be heard even if the GPS does not work at all.
   disableGpsImprovementInFlight stops the silence during flight (avoids 2 min
   data gaps). If flying in high-interference areas, set this false instead. */
constexpr bool improvedGpsPerformance        = true;
constexpr bool disableGpsImprovementInFlight = true;
unsigned long radioSilenceDuration          = 120000; // Radio-silence window (ms)
// After a fix is acquired in radio-quiet mode, stay quiet this much longer before letting
// the radio resume, so the fix can settle and gather more satellites before a transmission
// (which briefly desensitises the receiver) hits it. Reset if the fix is lost again; still
// capped by radioSilenceDuration. 0 = leave immediately on fix (old behaviour).
unsigned long improvedGpsHoldAfterFix        = 20000; // Extra quiet hold after a fix (ms)

/* Simultaneous GNSS setup:
   Controls WHEN the GPS is powered up and configured during boot, independently of the
   radio-quiet improvement above.
     true  (default) - the GPS is brought up at the very start, so it searches for
                       satellites in parallel with the hardware setup and the sensor-boom
                       calibration. With the boom fitted, calibration takes a while and
                       the receiver uses that time to get a head start on its first fix,
                       so the sonde reaches a valid position much sooner.
     false           - the GPS is held on reset through setup and calibration and only
                       powered up afterwards. Its RF then cannot disturb the sensitive
                       ring-oscillator temperature/humidity measurements, at the cost of a
                       slower first fix.
   This is the only thing that decides GPS start timing; improvedGpsPerformance no longer
   affects it. */
constexpr bool simultaneousGnssSetup         = true;

/* Static coordinates - used when gpsOperationMode = 0, overwritten once GPS active. */
float gpsLat  = 0;   // Latitude  (decimal degrees)
float gpsLong = 0;   // Longitude (decimal degrees)
float gpsAlt  = 0;   // Altitude  (m)

constexpr uint8_t gpsSatsWarnValue     = 4;      // Satellite count below which a warning is shown
unsigned long     gpsPowerSaveDebounce = 60000;  // Min interval before climbing to a lighter GPS tier (ms). Downgrades to a harder-tracking tier ignore this and apply at once.


/* ============================================================
   SECTION 15 - SENSOR BOOM
   ============================================================ */

bool sensorBoomEnable      = true;   // Enable sensor boom measurements and diagnostics
constexpr bool sensorBoomPowerSaving = false;  // Power saving: read the boom right before every transmission, and in between only when
                                               // the data is older than the interval below. If you set it to your transmission interval or
                                               // longer, there is one reading per packet: with a packet every 10 s, 6 instead of 36
                                               // readings per minute, and the packets are just as accurate.
unsigned long sensorBoomPowerSavingInterval = 10000; // Longest time between readings in power-saving mode (ms), default 10 s. While the
                                                     // humidity module is heated it is at most 30 s, its heater is regulated by them.


/* ============================================================
   SECTION 15b - SENSOR CALIBRATION MODE

   Selects where the calibration values of your sonde come from. The calculation is the
   same in both modes, and both work on all boards.

     2 - Factory (Vaisala) calibration (default, RECOMMENDED, the most accurate). Uses the
         coefficients that Vaisala measured for this sonde and stored in its memory. The Sounding
         Software fetches them from SondeHub by the serial number and fills them in below.

     1 - NFW calibration (fallback, less accurate). Only for a sonde whose factory data cannot
         be found. The curves of the sensors are the same in every RS41 (checked on 434 sondes
         made from 2016 to 2026). Sondes differ mainly in three numbers: the scale of each of the
         two temperature sensors and the capacitance of the dry humidity sensor. The firmware
         measures them at the start-up (Sections 16 and 17).

   NOTE: The zeros below mean "not loaded" and give a sensor error in mode 2. Mode 1 needs
   nothing here.
   ============================================================ */
#if defined(RSM4x4) || defined(RSM4x2)
constexpr uint8_t sensorCalibrationMode = 2;   // 2 = factory (Vaisala, recommended), 1 = NFW (fallback)

// --- Factory calibration coefficients (filled per-serial from SondeHub) ---
// Reference resistors (Ohm) / capacitors (pF):
float factoryRefResistorLow   = 750;    // refResistorLow  (low ref, getSensorBoomFreq(1))
float factoryRefResistorHigh  = 1100;   // refResistorHigh (high ref, getSensorBoomFreq(2))
float factoryRefCapLow        = 0;      // refCapLow  (0 pF, getSensorBoomFreq(7))
float factoryRefCapHigh       = 47;     // refCapHigh (47 pF, getSensorBoomFreq(6))
// Main temperature polynomial: taylorT[0..2] (the same in every RS41), calT, polyT[0..1]
float factoryTaylorT0 = -243.9108;
float factoryTaylorT1 = 0.187654;
float factoryTaylorT2 = 0.0000082;
float factoryCalT     = 0;
float factoryPolyT0   = 0;
float factoryPolyT1   = 0;
// Heater / RH-sensor temperature polynomial: taylorTU[0..2] (the same in every RS41), calTU, polyTrh[0..1]
float factoryTaylorTU0 = -243.9108;
float factoryTaylorTU1 = 0.187654;
float factoryTaylorTU2 = 0.0000082;
float factoryCalTU     = 0;
float factoryPolyTrh0  = 0;
float factoryPolyTrh1  = 0;
// Humidity calibration: calibU[0..1] (capacitance normalisation)
float factoryCalibU0 = 0;
float factoryCalibU1 = 0;
// Humidity calibration matrix matrixU (7 rows x 6 cols, row-major), the same in every RS41.
const float factoryMatrixU[42] = {-0.002586, -2.243672, 9.922942, -3.619126, 54.35538, -93.30117, 51.70562, 38.87086, 209.4374, -378.437, 9.173256, 19.53007, 150.2575, -150.9066, -280.3146, 182.2931, 3247.394, 4083.652, -233.5685, 345.3745, 200.217, -388.2459, -3617.658, 0, 225.8411, -233.0506, 0, 0, 0, 0, -93.06355, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

// Pressure dependence of the humidity sensor: corHp[3] and corHt (3 rows x 4 cols, row-major).
// Matters most below ~200 hPa and -40 °C. Identical in every RS41 checked
// (SG, SGP, NG), so they are filled in already. The Sounding Software still
// overwrites them with the values of the loaded serial.
const float factoryCorHp[3]  = {0.080465, 0.000219, 0.000155};
const float factoryCorHt[12] = {-0.02246, 0.448416, -0.6039, 0.427445, -14.5324, 53.8334, -21.3466, -24.9524, 11.92114, -51.0216, 17.46508, 30.52477};

/* --- Factory-mode startup self-checks (mode 2 only) ---
   These replace the start-up calibrations of mode 1 (the Vaisala coefficients need no tuning).
   They do NOT alter any reading - they are only for diagnostics and to ensure the best accuracy and repeatability. Each is simply on/off; the procedure itself is fixed (no tuning).

   factoryTemperatureCheck (runs first):
       One sensor-boom measurement; verifies the main temperature and the heater
       temperature agree within 3 °C. A larger gap flags a temperature-check error.

   factoryHumidityCheck (runs after the temperature check):
       Reconditions the humidity sensor (30 s at ~138 °C) and then reads it while holding
       ~135 °C. So hot, it must read below 3 %RH; a higher reading, or failure to exceed
       115 °C within one minute of heating, flags an error. */
bool factoryTemperatureCheck = true;
bool factoryHumidityCheck    = true;
#endif  // factory-calibration block (Section 15b)

/* --- Correction for sunlight and airflow (both calibration modes) ---
   Sunlight warms the temperature sensor above the air temperature: by about 0.1 °C near
   the ground, 0.2-0.3 °C at the tropopause and 0.8-1.1 °C at 35 km, and nothing at night.
   With this on, the excess is computed from the sun's elevation (GPS date, time and
   position), pressure and vertical speed, and subtracted. The Vaisala ground station does
   the same with a factory sonde. The humidity calculation benefits too.
   A fast fall warms the sensor as well, by the air that comes to a stop on it: 0.6 °C at
   40 m/s, 2 °C at 70 m/s right after the burst, nothing at the speed of the climb. This is
   subtracted together with the effect of the sun.
     - Works only in flight and needs a GPS fix. On the ground the readings stay untouched.
     - The subtracted value is sent in the $NFW telemetry, so the raw reading is never lost.
   Sources: Lee et al. 2022 (doi 10.5194/amt-15-1107-2022), von Rohden et al. 2022
   (GRUAN, doi 10.5194/amt-15-383-2022); for the airflow the way down of 40 factory sondes.
   Remaining error: about 0.2 °C at 35 km. */
constexpr bool solarRadiationCorrection = true;

/* --- Humidity lag correction (both calibration modes) ---
   In the cold the humidity sensor needs time to follow the air: about 10 s at -40 °C and 45 s at
   -60 °C (sensor temperature), so a climbing sonde shows the humidity of the layers below. With
   this on, the true value is worked out from how fast the reading changes, using the time
   constant stored in every RS41. The Vaisala ground station does the same. In warm air the
   sensor is fast and the correction disappears by itself.
   Compared with the official profiles of 39 flights, the rms difference fell from 4.8 to
   2.8 %RH below -60 °C and from 2.6 to 1.6 %RH between -50 and -60 °C.
   The uncorrected value is sent in the $NFW telemetry as well. */
constexpr bool humidityLagCorrection = true;


/* ============================================================
   SECTION 16 - TEMPERATURE CALIBRATION

   Only for the NFW calibration (sensorCalibrationMode 1). The resistance of the platinum
   sensors differs from sonde to sonde, by up to 25 % from the average, so every sensor boom needs
   its own two numbers. Both are measured at every start-up:

   mainTemperatureScale
       For the air temperature sensor (silver hook). Found from the known temperature of the
       air at power-on.   Flag: autoTemperatureCalibration
   extHeaterTemperatureScale
       For the sensor inside the humidity module. Found by comparison with the first one.
                          Flag: autoHumidityModuleTemperatureCorrection

   To skip the calibration at the next starts, read both numbers from the serial port or the
   Sounding Software, enter them here and switch the flags off. The defaults are the averages of
   434 sondes, with them alone the temperature is typically 20 °C off.

   Expect about 0.3 °C (rms) at -60 °C and 0.4 °C at -80 °C if the temperature at the start-up was
   exact. An error made there stays: 1 °C at the start is 0.7 °C at -60 °C.
   ============================================================ */

float mainTemperatureScale                    = 1.1754;
float extHeaterTemperatureScale               = 1.2974;
constexpr bool autoHumidityModuleTemperatureCorrection = true;
constexpr bool autoTemperatureCalibration              = true;

/* autoTemperatureCalibrationMethod:
   1 - Use a known ambient temperature (environmentStartupAirTemperature).
       Most accurate. You MUST power on the sonde in that exact environment, and it must
       have had time to take on its temperature: about 15 minutes after coming in from outside.
   2 - Use average PCB temperature. Less accurate; works best 5-32 °C. */
constexpr uint8_t autoTemperatureCalibrationMethod = 1;
float environmentStartupAirTemperature = 24;  // Known ambient temperature (°C) for method 1


/* ============================================================
   SECTION 17 - HUMIDITY CALIBRATION
   ============================================================ */

constexpr bool humidityModuleEnable = true;   // Enable humidity module

/* Sensor reconditioning:
   Heats the sensor to reconditioningTemperature for ~1 min to remove impurities.
   Recommended together with zero-humidity calibration. Vaisala does the same
   during their ground check. */
constexpr bool reconditioningEnabled      = false;
constexpr uint8_t reconditioningTemperature = 140; // °C

/* The rest of this section is only for the NFW calibration (sensorCalibrationMode 1).

   Zero-humidity calibration:
   Heats the sensor well above 100 °C, where it reads almost no humidity, and measures its
   capacitance. This is the zero of the humidity calculation. Vaisala does the same during
   the ground check.

   Methods (choose one):
     1. Enable zeroHumidityCalibration - automatic at each start-up.
        If the sonde will be powered on outdoors in winter, use method 2 instead.
     2. Read drySensorCapacitance from the Sounding Software or the serial port after the
        calibration, enter it here and disable zeroHumidityCalibration.
   If it is 0 and the calibration is off, the average of all sondes is used (typically 10 %RH off).

   Environment: indoors, 5-40 °C, 0-60 %RH, still air. */
bool  zeroHumidityCalibration = true;
float drySensorCapacitance    = 0;   // pF, about 42 to 47 (leave 0 for the automatic calibration)
constexpr unsigned long humidityCalibrationTimeout                = 300000; // Longest time of the measurement (ms); default 5 min
constexpr uint8_t       humidityCalibrationMeasurementTemperature = 128;    // °C, as in the Vaisala ground check. Do not go higher: from
                                                                            // 140 °C on the capacitance rises quickly

/* humidityRangeScale - corrects the readings at high humidity.
   1.0 is right for nearly all sensors: among 434 sondes the range differed by 0.8 %. Change it
   only if your sensor clearly shows something else than 100 %RH in saturated air:
     Enable humidityCalibrationDebug, let the sensor cool down in ~100 %RH (above hot water,
     pointing upward, clear of condensation) and note the humidityRangeScale it reports.
     Enter it below and disable humidityCalibrationDebug. */
float humidityRangeScale             = 1.0;
bool  humidityCalibrationDebug       = false;


/* ============================================================
   SECTION 18 - PRESSURE

   pressureMode:
     0 - Pressure disabled (the field is left out of Horus v3 frames entirely)
     1 - Vaisala RPM411 BARO-CAP sensor (RS41-SGP required; highly recommended)
         Plug the RPM411 into the rear connector. No calibration needed. If the module
         fails in flight, the pressure is carried on as in mode 2.
     2 - Pressure computed from GPS altitude. Works on both boards.
         Starts from seaLevelPressure (set it to the current MSL pressure, QNH, of your
         region) and then follows the climb using the air temperature measured by the
         sensor boom. If the boom fails in flight, the last known difference from the
         standard atmosphere is kept. With the boom switched off only the standard
         atmosphere is left, which can be off by several percent. The pressure at every
         full km is remembered on the way up, and on the way down the calculation starts
         from it again. Mode 1 (RPM411) is still the better choice.

   rpm411PressureFactor, rpm411FactorModule:
     Before launch every RS41-SGP is compared with a station barometer, and the weather
     service multiplies its RPM411 readings by the result for the whole flight. The Sounding
     Software fills in both values when you load the calibration of your sonde. The factor
     belongs to one module, so it is ignored if a module with another serial number is
     plugged in, and rpm411TypicalFactor is used instead: the average of 267 sondes, which
     read 1.4 hPa low (90 % of them 0.7 to 2.0 hPa).
     Higher up the module reads too low even with the factor, by 0.36 hPa on average at
     10 hPa (23 flights, compared with the GPS altitude). The firmware adds 0.23 hPa per
     0.001 of the factor there, fading to nothing at 1000 hPa. On the way down it removes
     the pressure of the airflow in the housing.
     Own calibration: divide a barometer reading by the raw RPM411 pressure shown in Ground
     Control, enter the result and leave rpm411FactorModule empty (used for any module).
   ============================================================ */

constexpr uint8_t pressureMode     = 1;
constexpr float   seaLevelPressure = 1013.25;  // MSL pressure (hPa) - used only in mode 2
constexpr float   rpm411TypicalFactor  = 1.0014;
float             rpm411PressureFactor = 1.0014;
constexpr char    rpm411FactorModule[] = "";   // serial number of the module the factor belongs to


/* ============================================================
   SECTION 19 - HEATING

   Reference area heating:
     Keeps the PCB cutout with the reference resistors at referenceAreaTargetTemperature.
     The power is regulated twice a second, also during transmissions. The stronger resistors
     are used only when the weaker ones are not enough. The heater is off while the sensor boom
     is measured, because it uses the same switches.
     Improves temperature reading accuracy at the cost of additional current.
     Recommended for flights ≤18 h with 2×AA batteries.
     Disable with 1×AA batteries or when the sensor boom is not installed.

     referenceAreaTargetTemperature guidelines:
       18 °C - with the original Vaisala styrofoam housing
        8 °C - with improvised wind cover (tape / foil)
        0 °C - bare PCB (very power-hungry - not recommended)

   Humidity module heating:
     Keeps the sensor defrostingOffset K above the air temperature to prevent frosting and
     condensation, as the factory firmware does. More heating would only magnify the sensor's
     zero error (a sensor at -40 °C in air of -60 °C sees only a tenth of the humidity).
     Recommended for all flights with the sensor boom installed (≤18 h).

   Heaters power optimisation:
     Acts only during descent, after burst. Falling fast through thin air the
     airflow strips heat away faster than the heaters can supply it, so holding
     the full targets there only wastes battery:
       descent above 18 m/s - reference target lowered by 6 °C, humidity module heater off
       descent above 14 m/s - reference target lowered by 3 °C
     At slower descent rates heating is not altered at all, and normal heating
     resumes automatically as the fall slows down. Never changes anything on ascent.

   Both heaters switch off when the sonde has landed (Section 21).
   ============================================================ */

bool          referenceHeating                          = true;
constexpr int8_t referenceAreaTargetTemperature         = 18;  // Target temperature (°C)

bool          humidityModuleHeating                     = true; // Works only with sensorBoomEnable and humidityModuleEnable: it needs the temperature of the module
constexpr int8_t defrostingOffset                       = 5;   // K above air temp to prevent frost
constexpr int8_t humidityModuleHeatingTemperatureThreshold = 45; // Heating activates below this °C (upper cap on module heating)

bool          heatersPowerOptimisation                  = true; // Lower heating targets during the fast fall after burst (see above)


/* ============================================================
   SECTION 20 - LOW-ALTITUDE FAST-TX MODE   (RSM4x4 / RSM4x5 only)

   After burst detection, once the sonde descends below
   lowAltitudeFastTxThreshold, it switches to maximum-rate
   Horus + APRS transmissions for lowAltitudeFastTxDuration ms
   to maximise the number of position fixes available for recovery.
   The threshold is a height above sea level, not above the ground.

   The sensors, the serial port and the flight computing keep working meanwhile.
   Set lowAltitudeFastTxThreshold = 0 to disable this mode.
   ============================================================ */

constexpr uint16_t      lowAltitudeFastTxThreshold = 1000;    // Altitude threshold (m above sea level)
constexpr unsigned long lowAltitudeFastTxDuration  = 480000;  // Active duration (ms); default 8 min
constexpr uint16_t      lowAltitudeFastTxInterval  = 1;       // Inter-TX delay (ms); 1 = as fast as possible


/* ============================================================
   SECTION 20b - PRIVATE LANDING MODE   (RSM4x4 / RSM4x5 only)

   NOT RECOMMENDED - please read before enabling.

   This hides the landing spot from public tracking maps by moving every
   enabled mode onto a separate, private frequency once the sonde is coming
   down near the ground. Trackers following the public frequencies simply
   lose the payload after it drops below the threshold.

   A far better approach for almost everyone: clearly label the payload as
   harmless research equipment with a short "reward if returned" note and
   your contact details. Finders then return it to you, which is easier and
   friendlier than hiding. Reserve private landing for the rare, marginal
   situations where that genuinely is not enough.

   How it works: after the sonde has been above privateLandingAltitudeThreshold
   in flight, has burst and comes down below it, every enabled mode stops using
   its normal frequency (or frequency table) and transmits only on its single
   private frequency below. It stays that way until power-off, unless the sonde
   climbs on: then the burst was an error of the GPS.

   Each mode has exactly ONE private frequency here (no frequency tables).
   ============================================================ */

#ifdef RSM4x4
constexpr bool     privateLandingModeEnable        = false;  // Master enable (NOT recommended - read above); default off
constexpr uint16_t privateLandingAltitudeThreshold = 3500;   // Switch to private freqs after descending below this altitude (m)

constexpr float pipPrivateFreq     = 432.7;  // Pip private frequency (MHz)
constexpr float horusV3PrivateFreq = 437.6;  // Horus Binary V3 private frequency (MHz)
constexpr float horusPrivateFreq   = 437.6;  // Horus Binary V2 private frequency (MHz)
constexpr float aprsPrivateFreq    = 432.5;  // APRS private frequency (MHz)
constexpr float rttyPrivateFreq    = 434.6;  // RTTY private frequency (MHz)
constexpr float morsePrivateFreq   = 434.6;  // Morse private frequency (MHz)
#endif


/* ============================================================
   SECTION 21 - FLIGHT COMPUTING

   Launch    the sonde is flightStartClimbThreshold above the launch site for 5 fixes in a row.
             The altitude of the site is taken flightBaselineSettleTime after the first fix, and
             again whenever the sonde has not moved up or down for 5 minutes, so it can be switched
             on at home. If it then stays below burstDetectionThreshold for 10 minutes at one
             altitude, it was not a launch but a hill on the way or a GPS error, and is called off.
             A sonde that starts up above 6000 m was restarted in flight.
   Burst     burstDetectionThreshold below the highest point. Called off if the sonde climbs above it again.
   Landing   at one altitude for 2 minutes after the burst, wherever that is, or no fix for so long
             that it must be on the ground. The heaters switch off. A climb by
             burstDetectionThreshold starts the next flight.
   Altitude  from the GPS. While it has no fix, or a doubtful one (Section 14), from the pressure of
             an RPM411. Without an RPM411 the last good one counts.
   ============================================================ */

constexpr uint16_t flightStartClimbThreshold = 300; // Climb (m) above the launch site that marks the start of the flight. Works at any
                                                    // elevation and ascent rate, also for slow solar / zero-pressure balloons.
constexpr uint16_t flightBaselineSettleTime = 15000; // Time (ms) from the first GPS fix to taking the altitude of the launch site,
                                                     // because the first altitudes after a cold start can be 100-200 m off.
constexpr uint16_t burstDetectionThreshold = 800; // Fall (m) below the highest point that confirms the burst


/* ============================================================
   SECTION 22 - SYSTEM SETTINGS
   ============================================================ */

bool autoResetEnable = true;
// Automatically reset the MCU after SYSTEM_RESET_PERIOD.
// Recommended for long/continuous stationary deployments.

#define SYSTEM_RESET_PERIOD (7UL * 24UL * 60UL * 60UL * 1000UL)
// Auto-reset period - default 7 days in milliseconds.

bool aprsToneCalibrationMode = false;
// Sends the 2400 Hz and then the 1200 Hz tone after an APRS packet, to tune the delays of the modem.
// DO NOT enable for actual flights - development/calibration use only.

constexpr char aprsDest[] = "APRNFW";
// APRS AX.25 destination address / tocall. APRNFW is the OFFICIAL registered tocall for
// this firmware - it is recognised by the APRS network and identifies the device as
// running RS41-NFW. This is a system value: do not change it (which is why it is not
// exposed).

#define THERMISTOR_R25 10000   // Onboard thermistor resistance at 25 °C (Ω)
#define THERMISTOR_B   3900    // Onboard thermistor Beta coefficient

/* MCU internal temperature sensor (both RSM4x2 and RSM4x4).
   cpuTempSensorVoltageAt25degC is the temperature-sensor output voltage at 25 °C.
   It is fairly repeatable across units, so the default 1.424 V is fine to leave as-is.
   It can optionally be loaded per-serial from the factory subframe
   (cpuTempSensorVoltageAt25deg) for a touch more accuracy, but this is not required. */
float cpuTempSensorVoltageAt25degC = 1.424;

// Measurement-boom serial number. The Sounding Software fills this with the serial you
// enter for factory (Vaisala) mode; it is reported in the $NFW telemetry so Ground
// Control can show which boom's calibration the firmware was built with. Leave empty
// otherwise (NFW mode does not need it).
constexpr char boomSerialNumber[] = "";


/* ============================================================
   SECTION 23 - BUTTON

   buttonMode:
     0 - Button disabled
     1 - Brief hold = power off  (recommended for most use cases)
     2 - Cycling menu:
           1 blink  = cancel improvedGpsPerformance
           2 blinks = turn the radio PA off, or on again
           Long hold = power off
         (Release at the desired option - tricky to use in the field)

   NOTE: When flying on solar or 1×AA supply, consider disabling
         the button (mode 0) and shorting its pads to keep it
         always in the pressed state.
         Hold time may vary ~1.5-3 s depending on CPU load.
   ============================================================ */

constexpr int8_t buttonMode = 0;


/* ============================================================
   SECTION 23b - NFC   (RSM4x4 / RSM4x5 only)

   A phone held against the lower end of the sonde opens a page with
   its state, position, measurements and settings, without any app and
   without a cable. The finder of a sonde gets there the same way.

   In flight the NFC is off.

   The Firmware Builder puts the number of the build into nfwBuildId.
   With it the page finds what the server has kept: the date, the
   settings, the .bin and your message for the finder. Leave it empty
   when you compile on your own.
   ============================================================ */

#ifdef RSM4x4
constexpr bool nfcEnable    = true;
constexpr char nfwBuildId[] = "";
#endif


/* ============================================================
   SECTION 24 - DATA RECORDER

   Every dataRecorderInterval sends a series of Horus V3 packets, one per page below. Each
   also carries the usual position and sensor data, refreshed between the pages. A packet
   holds at most 4 named fields (limit of the Horus V3 format).
     RSM4x4 / RSM4x5: pages A-E,        with an OIF411 (xdataPortMode 3) also F and G
     RSM4x2 / RSM4x1: pages A, D and E, with an OIF411 also F and G

   --- Page A - GNSS diagnostics ---
   gpspwr     GNSS power state.
              RSM4x4/4x5 (gpsOperationMode 2): 1 = weak fix, up to 10 satellites, continuous
                tracking; 2 = 11-15 satellites; 3 = strong fix, 16 or more, cyclic tracking
                if m10CyclicTracking allows it. In mode 1 it stays 1.
              RSM4x2/4x1: 0 = not set yet, 1 = maximum performance, 2 = power save.
   pdop       Position dilution of precision, rounded. 1-2 = good, 3-5 = moderate, more = poor.
   resets     GNSS module resets since power-on. A rising value means GNSS problems.
   ubxerrs    Settings that the GNSS receiver rejected.

   --- Page B - GNSS integrity (RSM4x4 / RSM4x5) ---
   jamlvl     Interference level reported by the receiver, 0-255 (0 = none).
   spoofing   0 = unknown, 1 = none seen, 2 = spoofing indicated, 3 = several indications.
   integrity  1 = warning, the position may be false: the receiver sees signs of spoofing, the sonde
              cannot have got there (Section 14), or in flight the pdop is above 15.

   --- Page C - satellites used, per system (RSM4x4 / RSM4x5) ---
   gpscount, galcount, beicount, glocount     GPS, Galileo, BeiDou, GLONASS.

   --- Page D - flight ---
   flying     1 = liftoff detected (flightStartClimbThreshold above the launch place).
   burst      1 = fell more than burstDetectionThreshold below the highest point.
   hmax       Highest altitude (m).
   vmax       Highest ground speed (km/h).

   --- Page E - temperatures and heaters ---
   radiotemp  Radio chip (Si4032) temperature (C). Its PLL can lose lock below about -40 C.
   rpmtemp    RPM411 temperature (C), valid with a working RPM411.
   extpwr     Humidity module heater power, 0-500 (500 = full).
   refpwr     Reference area heater: 0 = off, 1-3 = low to high power.

   --- Page F - ozone pump (OIF411) ---
   pumpt      Pump temperature (C).
   o3c        Cell current (uA).
   pumpu      Pump battery voltage (V).
   pumpc      Pump current (mA).

   --- Page G - OIF411 ---
   oifu       External voltage (V).
   oiferr     1 = the OIF411 reports a fault.
   oifver     OIF411 firmware version.
   o3ppb      Ozone mixing ratio (ppbv).
   ============================================================ */

constexpr bool     dataRecorderEnable              = true;
constexpr unsigned int dataRecorderInterval        = 300000; // Interval between bursts (ms); default 5 min
constexpr bool     dataRecorderFlightNoiseFiltering = true;
// dataRecorderFlightNoiseFiltering: true = the maxima (height, speed, climb and fall rate) are
// collected only after liftoff; false = also before it, so a GPS error on the ground can get in.


/* ============================================================
   SECTION 25 - KALMAN FILTER & HEATER PID CONSTANTS
   Carefully tuned defaults. Modify only if you know what you
   are doing. Even slight changes of these can easily destabilise
   sensor readings or heater control loops.
   ============================================================ */

// Kalman filter - RPM411 pressure. Between readings the estimate follows the GPS altitude, so
// the filter does not lag behind a climbing or falling sonde. Both values are variances in hPa^2:
float pressureKalmanError    = 0.01;   // noise of one reading (0.1 hPa). The least it is taken for: a noisier
                                       // module is recognised on the ground and filtered more (up to 0.5 hPa)
float pressureKalmanQ        = 0.002;  // what the GPS altitude leaves unexplained between readings
float pressureKalmanErrorEst = 0.01;   // Initialised to pressureKalmanError

// PID controller - humidity module heater:
float extHeaterProportionalK = 2.48;   // Proportional gain
float extHeaterIntegralK     = 0.6;  // Integral gain
float extHeaterDerivativeK   = 0.49;  // Derivative gain

// You do not edit this.
/* Helper used across the sketch: true when the factory (Vaisala) chain is active.
   The start-up calibrations of the NFW mode are skipped then, the factory data needs none. */
#define FACTORY_CAL_ACTIVE (sensorCalibrationMode == 2)


#endif  // NFW_CONFIG_H

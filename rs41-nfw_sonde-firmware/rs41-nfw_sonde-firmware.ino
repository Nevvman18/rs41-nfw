/*
RS41-NFW - versatile, feature-rich and user-friendly custom firmware for ALL revisions of Vaisala RS41 radiosondes
Authors: Franek Łada (nevvman, SP5FRA)

The version number is in NFW_VERSION, a few lines below.

All code and dependencies used or modified here that don't origin from me are described in code comments and repo details.
https://github.com/Nevvman18/rs41-nfw

-------------------------------------------------------------------------------
 LICENSING (see LICENSING.md for the full text and the authoritative file list)

 The firmware is licensed GNU GPL-3.0, WITH one addition by the author:
 a linking / combination exception (GPL-3.0 sec. 7) that permits combining the
 GPL code with the Source-Available Modules described below and distributing the
 resulting firmware binary.

 Source-Available Modules - NOT licensed under the GPL. These cover the sensor
 boom acquisition/calibration, the sensor-boom / humidity-module heating control,
 and the GPS readout / NFW intelligent-GPS code. They are marked in-source with an
 "[RS41-NFW-SA]" banner directly above each function, and are released under the
 RS41-NFW Source-Available License (LICENSE.source-available): you may read, build
 and use them for personal/non-commercial purposes, but not sell them or
 redistribute modified closed versions.

 RS41-NFW is inspired by the RS41ng project but does not reuse code originating
 from it; the hardware sequences are implemented from the manufacturer datasheets.
 gps.h/gps.cpp is a native u-blox UBX driver written for RS41-NFW (it replaced
 the former TinyGPS++ NMEA parser). Bundled third-party code keeps its own
 license: horus_l2.* contains Golay code (R. Morelos-Zaragoza).
-------------------------------------------------------------------------------
*/

/*
Thanks for choosing RS41-NFW.
If You have any questions, don't hesitate to leave an issue in GitHub repo, I will respond to every message and try to help.

Please carefully read all the comments in this configuration, as they are currently the most up-to-date documentation of all the firmware features.

I hope You find this project exciting, helpful and straightforward to use.
I wish You high, successful flights with a lot of data gathered with this firmware.

Franek,
Author of RS41-NFW
*/
#define NFW_VERSION "RS41-NFW v79, GPL-3.0 Franek Lada (nevvman, SP5FRA)"  //This is the firmware version You are running

//===== Libraries and lib-dependant definitions (nothing to modify)
/* No libraries are required to be installed, all dependencies are shipped within the project folder. */
#include "horus_l2.h"
//#include "horus_l2.cpp"
#include <SPI.h>
#include "gps.h"
#include "atmosphere.h"
#include "HorusBinaryV3.h"

UbxGnss gps;

#include <HardwareTimer.h>
#include <new>   // placement new - build the big Horus V3 ASN.1 struct directly into g_txScratch

// Shared transmit scratch RAM. On the tight 8 KB F100 there is not room for all of these at
// once, but they are never live at the same time - each belongs to a different, non-overlapping
// step: the $NFW telemetry frame (interfaceHandler), the two APRS message buffers (aprsTx, and
// only one APRS mode is built per packet), and the >1 KB Horus V3 ASN.1 packet (buildHorusV3Packet
// / the data recorder). Overlapping them in a union keeps the big Horus struct OFF the stack -
// on the stack it overflowed into the heap and corrupted the humidity-heater PWM timer handle,
// hard-faulting the sonde after the first transmission - without needing RAM the F100 lacks.
union NfwTxScratch {
  char           nfwFrame[1280];   // $NFW telemetry frame (interfaceHandler). Headroom over 1 KB for the
                                   // v68 GPS-diagnostics fields; interfaceHandler truncates a longer one.
  char           aprsOthers[256];  // APRS HAB comment (aprsTx, mode 1)
  char           aprsWx[256];      // APRS WX report  (aprsTx, mode 2)
  char           text[256];        // RTTY and Morse messages
  char           dbgHex[256];      // Horus debug hex dump (written only after the packet is encoded)
  horusTelemetry horusMsg;         // Horus V3 ASN.1 packet (buildHorusV3Packet / data recorder)
};
NfwTxScratch g_txScratch;

/*
 * ============================================================
 *  RS41-NFW - CONFIGURATION
 * ============================================================
 *  ALL user-configurable settings are located in CONFIG.h.
 *  Open CONFIG.h to configure the firmware:
 *    • Board revision selection (RSM4x4 or RSM4x2)
 *    • TX timing and protocol settings (Horus, APRS, RTTY, …)
 *    • GPS mode, sensor boom, heating, power management
 *    • System, button, data-recorder, and calibration options
 *
 *  DO NOT edit configuration values in this .ino file.
 *  The hardware pin and interface definitions that follow are
 *  fixed per board revision and are resolved automatically
 *  from the revision selected in CONFIG.h.
 * ============================================================
 */
// Horus V3 carries only these characters. Its encoder refuses a packet with any other callsign: the sonde would stay silent
constexpr bool horusV3CallsignOk(const char* s, uint8_t length = 0) {
  return !*s ? length > 0
             : length < 15 && ((*s >= '0' && *s <= '9') || (*s >= 'A' && *s <= 'Z') || (*s >= 'a' && *s <= 'z') || *s == '-' || *s == '/')
               && horusV3CallsignOk(s + 1, length + 1);
}

namespace compiled {
#include "CONFIG.h"

static_assert(!(weatherStationMode && foxHuntMode), "Choose one: weatherStationMode or foxHuntMode");
static_assert(stationReportInterval >= 60 && stationReportSpread <= stationReportInterval / 2, "stationReportInterval is at least 60 s, stationReportSpread at most half of it");
static_assert(!weatherStationMode || xdataPortMode != 3, "A weather station does not read an ozone sonde: xdataPortMode 0, 1 or 4");
static_assert(xdataListInterval >= 100, "xdataListInterval is at least 100 ms");
static_assert(!foxHuntMode || foxHuntFmMelody || foxHuntCwTone || foxHuntMorseMarker, "Fox-hunt mode has nothing to transmit: enable the melody, the CW tone or the Morse marker");
static_assert(!horusV3Enable || horusV3CallsignOk(HORUS_V3_CALLSIGN), "HORUS_V3_CALLSIGN: 1 to 15 characters, only letters, digits, - and /");
}

#ifdef RSM4x4
#include "settings.h"                    // Ground Control can change them, they are variables
static bool settingsDamaged() { return settingsState == SETTINGS_DAMAGED; }
#include "nfc.h"                         // a phone can read the sonde, see nfcHandler()
#else
using namespace compiled;                // constants: the memory of the older boards is too small for more
static constexpr bool settingsDamaged() { return false; }
#endif

// Number to text, rounded to the given number of decimals (at most 6). String(float) and
// dtostrf() do the same with the double-precision library, which takes 2 KB of flash on the F100.
// buf: at least 20 characters. Returns buf.
static char* floatToText(char* buf, float v, uint8_t decimals) {
  const bool negative = v < 0;
  v = fabsf(v);
  if (!(v < 4.29e9f)) v = 0;                                      // not a number, or too big for the integer
  uint32_t scale = 1;
  for (uint8_t i = 0; i < decimals; i++) scale *= 10;
  uint32_t whole = (uint32_t)v;
  uint32_t rest  = (uint32_t)((v - (float)whole) * scale + 0.5f);   // the subtraction is exact
  if (rest >= scale) { rest -= scale; whole++; }
  const char* sign = negative && (whole || rest) ? "-" : "";      // no "-0.0"
  if (decimals) sprintf(buf, "%s%lu.%0*lu", sign, (unsigned long)whole, (int)decimals, (unsigned long)rest);
  else          sprintf(buf, "%s%lu", sign, (unsigned long)whole);
  return buf;
}

static inline int32_t roundToInt(float v) { return (int32_t)(v + (v < 0 ? -0.5f : 0.5f)); }

// Entries of a frequency table. On the RSM4x4 it has room for more, with a zero after the last one (settings.h)
static constexpr int frequencyCount(const float* table, int size) {
  int count = 0;
  while (count < size && table[count] > 0) count++;
  return count;
}

//==== Firmware-internal definitions:
#ifdef RSM4x4
bool rsm4x2 = false;
bool rsm4x4 = true;
//===== Pin definitions
#define RED_LED_PIN PC8    //red led - reversed operation, pin HIGH=led_off, pin LOW=led_on!
#define GREEN_LED_PIN PC7  //green led - reversed operation, pin HIGH=led_off, pin LOW=led_on!

#define PSU_SHUTDOWN_PIN PA9  //battery mosfet disable pin
#define VBAT_PIN PA5          //battery voltage divider
#define VBTN_PIN PA6          //button state voltage divider, CHECK VALUES AT LOWER SUPPLY VOLTAGES

#define MOSI_RADIO_SPI PB15
#define MISO_RADIO_SPI PB14
#define SCK_RADIO_SPI PB13
#define CS_RADIO_SPI PC13
#define HEAT_REF PC6  //reference heating resistors - LOW=disabled, HIGH=enabled - draw about 180mA of current and after a while may burn skin
bool heaterPinControlAvail = true;
#define REF_THERM PB1   //reference heating thermistor
#define PULLUP_TM PB12  //ring oscillator activation mosfet for temperature reading
#define PULLUP_HYG PA2  //ring oscillator activation mosfet for wxHumidity reading
#define SPST1 PB3       //idk spst1
#define SPST2 PA3       //idk spst2
#define SPST3 PC14      //boom hygro heater temperature
#define SPST4 PC15      //boom main temperature
#define SPDT1 PC10
#define SPDT2 PC11
#define SPDT3 PC12
#define MEAS_OUT PA1  //ring oscillator measurement output
#define HEAT_HUM1 PA7
#define HEAT_HUM2 PB8
#define GPS_RESET_PIN PB9
#define CS_SPI PB2

#define SI4032_CLOCK 26.0f

#define aprsSpaceTime 201
#define aprsMarkTime 400

//===== Interfaces
//SPI_2 interface class (radio communication etc.)
SPIClass SPI_2(PB15, PB14, PB13);  // MOSI, MISO, SCK for SPI2
// ublox gps              rx    tx
HardwareSerial gpsSerial(PB7, PB6);
int gpsBaudRate = 38400;

#elif defined(RSM4x2)
bool rsm4x2 = true;
bool rsm4x4 = false;
//===== Pin definitions
#define RED_LED_PIN PB8    //red led - reversed operation, pin HIGH=led_off, pin LOW=led_on!
#define GREEN_LED_PIN PB7  //green led - reversed operation, pin HIGH=led_off, pin LOW=led_on!

#define PSU_SHUTDOWN_PIN PA12  //battery mosfet disable pin
#define VBAT_PIN PA5           //battery voltage
#define VBTN_PIN PA6           //button state voltage divider, CHECK VALUES AT LOWER SUPPLY VOLTAGES

#define MOSI_RADIO_SPI PB15
#define MISO_RADIO_SPI PB14
#define SCK_RADIO_SPI PB13
#define CS_RADIO_SPI PC13
#define HEAT_REF 0      //not available on older versions, switched only by si4032 gpio
bool heaterPinControlAvail = false;
#define REF_THERM PB1   //reference heating thermistor
#define PULLUP_TM PB12  //ring oscillator activation mosfet for temperature reading
#define PULLUP_HYG PA2  //ring oscillator activation mosfet for wxHumidity reading
#define SPST1 PB6       //calibration resistors - 90kHz
#define SPST2 PA3       //cal. res. - 62kHz
#define SPST3 PC14      //boom hygro heater temperature
#define SPST4 PC15      //boom main temperature
#define SPDT1 PB3
#define SPDT2 PB4
#define SPDT3 PB5
#define MEAS_OUT PA1  //ring oscillator measurement output
#define HEAT_HUM1 PA7
#define HEAT_HUM2 PB9
#define GPS_RESET_PIN PA15
#define CS_SPI PB2

#define SI4032_CLOCK 26.0f

#define aprsSpaceTime 190
#define aprsMarkTime 394

//===== Interfaces
//SPI_2 interface class (radio communication etc.)
SPIClass SPI_2(PB15, PB14, PB13);  // MOSI, MISO, SCK for SPI2
// ublox gps              rx    tx
HardwareSerial gpsSerial(PA10, PA9);
int gpsBaudRate = 9600;

#else
#error "Please define the PCB model!"
#endif

// XDATA (2,3)          rx    tx
HardwareSerial xdataSerial(PB11, PB10);

// Prints a number with decimals. xdataSerial.print() can do it too, but takes 250 bytes more for that.
static void xdataPrint(float v, uint8_t decimals = 2) {
  char text[20];
  xdataSerial.print(floatToText(text, v, decimals));
}

// A line of the log with one value
static void xdataLine(const char* text, float v, const char* unit = "", uint8_t decimals = 2) {
  if (xdataPortMode != 1) return;
  xdataSerial.print(text);
  xdataPrint(v, decimals);
  xdataSerial.println(unit);
}


//===== System internal variables, shouldn't be changed here
uint8_t btnCounter = 0;
uint8_t bufPacketLength = 64;
uint16_t txRepeatCounter = 0;
float batVFactor = 1.0;
bool ledsEnable = ledStatusEnable;  //internal boolean used for height disable etc.
unsigned long gpsTime;
uint8_t gpsHours;
uint8_t gpsMinutes;
uint8_t gpsSeconds;
float gpsSpeed;
float gpsSpeedKph = 0;
uint8_t gpsSats;  //system wide variables, for use in functions that dont read the gps on their own
float gpsHdop;
bool err = false;   //red light, error status state
bool ok = true;     //green light, ok status state
bool vBatWarn = false;
bool gpsFixWarn = false;
int horusPacketCount;
int horusV3PacketCount;
uint8_t xdataInstrumentType = 0;
int xdataInstrumentNumber = 0;
float xdataOzonePumpTemperature = 0;  // [°C]
float xdataOzoneCurrent = 0;           // [μA]
float xdataOzoneBatteryVoltage = 0;    // [V]
float xdataOzonePumpCurrent = 0;       // [mA]
float xdataOzoneExtVoltage = 0;        // external voltage [V]
char  xdataOzoneSerial[9] = {0};       // 8-char instrument serial
uint16_t xdataOzoneDiagnostics = 0xFFFF; // 0x0000=OK, 0x0004=pump T cold, 0x0400=batt off
uint8_t  xdataOzoneFwVersion = 0;      // firmware version integer (e.g. 10 = v0.10)
float xdataOzonePartialPressure = 0;   // P3 partial pressure of ozone [mPa]
float xdataOzonePpb = 0;              // O3 volume mixing ratio [ppbv]
float ozone_P0 = 0;                   // ground-level pressure at first GPS fix [hPa]
bool  ozone_P0Set = false;
uint8_t ozone_P0SampleCount = 0;
float ozone_P0Accumulator = 0;
unsigned long ozoneLastFrameMs = 0;   // millis() of last valid OIF411 parsed frame
bool ozoneConnectionError = false;    // true when no valid frame for > 3 s (after first frame)
char    ozoneDbgRaw[64] = "";         // last raw xdata= frame content (for debug)
uint8_t ozoneDbgLen     = 0;          // length of last received raw frame
uint32_t ozoneRxByteTotal = 0;        // total bytes received on xdata RX port
uint16_t ozoneFrameTotal = 0;         // count of successfully parsed OIF411 frames
float lastGpsAlt;
unsigned long lastGpsAltMillisTime = 1;
float vVCalc;
bool gpsAltFresh = false;             // true for the one cycle a new fixed altitude was parsed
bool gpsTimeoutCounterActive = false;
unsigned long gpsConfiguredAt = 0;                         // end of initGPS()
constexpr unsigned long GPS_SILENCE_LIMIT = 300000UL;      // longer than a pause of the receiver between two cyclic fixes
unsigned long gpsTimerBegin = 0;
int currentGPSPowerMode = 0;  // RSM4x2/4x1 GPS power state (sent as Horus "gpspwr"): 0 not set, 1 max-performance/continuous, 2 power-save
unsigned long lastPowerSaveChange = 0;   // millis() of the last GPS power-mode/tier change (debounce, see gpsPowerSaveDebounce)
bool gpsPowerModeInitialized = false;    // false until the first power-mode/tier decision has been applied
unsigned int rttyFrameCounter = 0;
unsigned int gpsResetCounter = 0;
uint16_t gpsCfgNakCount = 0;   // GPS config messages that failed to ACK (used by the data recorder + diagnostics)
unsigned long lastDataRecorderTransmission = 0;
uint32_t landingTimeMillis = 0;   // realMillis() of the last landing, 0 = none yet
bool cancelGpsImprovement = false;
bool gpsJamWarning = false;
static bool     gpsDeceived    = false;   // the GPS reports a place that the sonde cannot have reached
static uint32_t gpsTrustedTime = 0;       // millis() of the last fix that is not, 0 = none yet
static int      trackAltitude  = 0;       // m, for following the flight: from the GPS or, while it fails, from the pressure
static uint32_t trackTime      = 0;       // millis() of that altitude, 0 = none yet
int8_t currentRadioPwrSetting = 0;
int8_t currentM10IntelligentMode = 1;  // RSM4x4/4x5 M10 intelligent tier (sent as Horus "gpspwr", GNSS mode 2): 1 weak fix (<=10 sats) continuous, 2 moderate (11-15) cyclic/continuous, 3 strong (>=16) cyclic power-save
int8_t gpsStatus = 1;  // value sent as Horus V3 extra-sensor "gpspwr": = currentM10IntelligentMode on RSM4x4/4x5, = currentGPSPowerMode on RSM4x2/4x1

uint16_t maxAlt = 0;
int16_t maxSpeed = 0;
char nfwCurrentStage[4] = "00";
int maxAscentRate = 0;
int maxDescentRate = 0;
int8_t maxMainTemperature = 0;
int8_t minMainTemperature = 0;
int8_t maxInternalTemp = 0;
int8_t minInternalTemp = 0;
bool beganFlying = false;
bool burstDetected = false;
bool recorderInitialized = false;  //not init by default
bool hasLanded = false;
bool lowAltitudeFastTxModeEnd = false;
#ifdef RSM4x4
// Private landing mode (RSM4x4/4x5 only): latches true once the sonde has flown,
// climbed above privateLandingAltitudeThreshold and then descended back below it.
// While set, every enabled mode transmits only on its private frequency. It never clears
// until power-off, unless the burst turns out to be a GPS error. privateLandingArmed records
// that the sonde has been above the threshold in flight (independent of maxAlt / noise filtering).
bool privateLandingActive = false;
bool privateLandingArmed  = false;
#endif

// Sensor boom
float mainTemperatureFrequency;
float mainTemperatureValue;
float extHeaterTemperatureFrequency;
float extHeaterTemperatureValue;
float humidityFrequency;
float refCapHighFrequency;
float refCapLowFrequency;
float humidityCapacitance;
float humidityRangePeak = 0;     // %RH, the highest reading of the range calibration, 0 when it has not run
float humidityValue;             // %RH, 0-100
float humidityRawValue;          // %RH without the lag correction and limits, above 100 means a wet sensor
float humidityAtSensor;          // %RH at the temperature of the heated humidity sensor
float solarCorrection = 0;       // K, already subtracted from mainTemperatureValue
float pressureValue;
bool pressureStarted = false;          // pressureValue holds a real value to continue from
uint32_t boomBlindMs = 0;              // time millis() missed while the boom was measured with interrupts off
static inline uint32_t realMillis() { return millis() + boomBlindMs; }   // a clock without those gaps
bool sensorBoomMainTempError = false;
bool sensorBoomHumidityModuleError = false;
bool sensorBoomFault = false;
bool _hrdStopRequested = false;
bool calibrationError = false;
int extHeaterPwmStatus = 0;
int referenceHeaterStatus = 0;
float referenceHeaterTarget = NAN;     // C, NAN = off, see referenceHeaterControl()

// Weather station mode: averages of the last minute before a report, NAN without any sample
struct StationMean {
  float    sum = 0;
  uint16_t n   = 0;
  void  add(float v) { sum += v; n++; }
  float get() const  { return n ? sum / n : NAN; }
};
struct { StationMean temperature, humidity, rawHumidity, pressure; } stationMinute;
bool     stationCooling  = false;      // the humidity sensor was cleaned by heating and has not settled yet
uint32_t stationHeatedAt = 0;          // realMillis() of the last heating
uint32_t stationCleanedAt = 0;         // realMillis() of the last complete cleaning

// APRS - misc.
bool aprsTone = 0;
char statusMessage[320];  // Status message
char aprsLocationMsg[40];
char* const aprsOthersMsg = g_txScratch.aprsOthers;   // shares g_txScratch (not live during Horus TX)
char* const aprsWxMsg     = g_txScratch.aprsWx;
const int8_t aprsFormat = weatherStationMode ? 2 : aprsOperationMode;   // 1 = HAB, 2 = weather report
char aprsBitStuffingCounter = 0;  // Bit stuffing counter
unsigned short aprsCrc = 0xffff;  // CRC for error checking
unsigned int aprsPacketNum = 0;

// ===== SCHEDULER STATE =====
// Managed by schedulerInit() / schedulerLoop(). Do not access directly from other code.

unsigned long sch_sysMs    = 0;   // UTC time-of-day in ms (GPS-synced when available)
uint32_t      sch_lastMillis = 0; // Previous realMillis() snapshot used for time tracking
bool          sch_gpsSynced  = false; // True when GPS time is valid and locked
bool          sch_everSeeded = false; // True once the clock has been seeded from GPS at least once (stays set across GPS losses)

// Next scheduled TX times in sch_sysMs units (ms since UTC midnight).
// Value 0 = uninitialized → compute first slot on the next scheduler pass.
unsigned long sch_nextPipMs     = 0;
unsigned long sch_nextHorusV3Ms = 0;
unsigned long sch_nextHorusMs   = 0;
unsigned long sch_nextAprsMs    = 0;
unsigned long sch_nextRttyMs    = 0;
unsigned long sch_nextMorseMs   = 0;

// Time (millis(), NOT sch_sysMs) each mode last actually transmitted, indexed
// 0=pip 1=horusV3 2=horus 3=aprs 4=rtty 5=morse. millis() is used on purpose: it never
// jumps, so it stays valid across a GPS clock re-alignment, which is exactly the case
// that could otherwise reschedule a mode onto a slot just after it already transmitted
// and make it fire twice within a few seconds. 0 = has not transmitted yet.
unsigned long sch_lastTxHw[6] = {0, 0, 0, 0, 0, 0};
uint8_t sch_skipped[6] = {0, 0, 0, 0, 0, 0};   // slots in a row given up by each mode

// Sensor-update freshness - millis()-based (immune to GPS clock corrections)
unsigned long sch_lastSensorBoom = 0;
unsigned long sch_lastPressure   = 0;
unsigned long sch_lastInterface  = 0;
unsigned long sch_lastGps        = 0;
unsigned long sch_lastOzone      = 0;

// Simple fast-TX mode. When any enabled DATA mode (Horus V3/V2, APRS, RTTY, Morse) has its
// interval set below FAST_TX_MIN_SYNC_SECONDS, the sonde drops GPS-clock scheduling for a
// plain loop: refresh GPS + sensor boom, transmit every enabled mode back-to-back, then
// wait fastTxDelayMs (0 = no wait = quickest). No slot alignment or per-mode offsets apply.
// The sensor boom is refreshed every cycle unless its own power saving is on (then only
// every sensorBoomPowerSavingInterval). Computed once in schedulerInit(); when no interval
// is that short the flag is false and the normal GPS-clock scheduler runs unchanged.
#define FAST_TX_MIN_SYNC_SECONDS 5   // intervals below this (0-4) select fast mode
bool          fastTxMode    = false;
unsigned long fastTxDelayMs = 0;

#ifdef RSM4x4
//Based on https://github.com/cturvey/RandomNinjaChef/blob/main/uBloxHABceiling.c , and  https://github.com/Nevvman18/rs41-nfw/issues/3
uint8_t ubxCfgValSet_dynmodel6[] = {                     // Series 9 and 10
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00,                    // Header/Command/Size  UBX-CFG-VALSET (RAM)
  0x00, 0x01, 0x00, 0x00, 0x21, 0x00, 0x11, 0x20, 0x06,  // Payload data (0x20110021 CFG-NAVSPG-DYNMODEL = 6)
  0xF2, 0x4F
};  //hardcoded checksum

uint8_t ubxCfgValGet_dynmodel6[] = {
  0xB5, 0x62, 0x06, 0x8B, 0x08, 0x00,  // Header for UBX-CFG-VALGET
  0x00, 0x00, 0x00, 0x00,              // Reserved
  0x21, 0x00, 0x11, 0x20,              // Key for CFG-NAVSPG-DYNMODEL
  0xEB, 0x57                           //hardcoded checksum
};

// More new messages for M10:

uint8_t ubxCfgValSet_msgRate4Hz[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x0A, 0x00,                    // Header
  0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xFA, 0x00, // 250ms (0x00FA)
  0xE7, 0xE5                                             // Checksum
};

uint8_t ubxCfgValSet_enableGns[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0xB6, 0x00, 0x91, 0x20, 0x01, 0x02, 0xB3
};

uint8_t ubxCfgValSet_disableGga[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0xBB, 0x00, 0x91, 0x20, 0x00, 0x06, 0xCB
};

uint8_t ubxCfgValSet_navRate2500[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x0A, 0x00 ,0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x21, 0x30, 0xC4, 0x09, 0xBA, 0x82                                            // Checksum
};

uint8_t ubxCfgValSet_enableSuperS[] = { // Super-S power saving mode
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0xD6, 0x00, 0x11, 0x20, 0xFF, 0xA0, 0xD1
};
/*uint8_t ubxCfgValSet_disableSuperS[] = { // Super-S power saving mode
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00, 0xD6, 0x00, 0x11, 0x20, 0x00, 0xA1, 0xD2
};*/

// CFG-PM power modes are now built on the fly (see m10SetContinuous / m10SetPsmct), which is
// why the old pre-baked PSMCT/continuous VALSET frames were removed.

uint8_t ubxEnableGal[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 
  0x00, 0x01, 0x00, 0x00, 
  0x21, 0x00, 0x31, 0x10, 0x01, 
  0xFD, 0x8A
};
uint8_t ubxEnableGlo[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 
  0x00, 0x01, 0x00, 0x00, 
  0x25, 0x00, 0x31, 0x10, 0x01, 
  0x01, 0x9E
};
uint8_t ubxDisableGal[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 
  0x00, 0x01, 0x00, 0x00, 
  0x21, 0x00, 0x31, 0x10, 0x00, 
  0xFC, 0x89
};
uint8_t ubxDisableGlo[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 
  0x00, 0x01, 0x00, 0x00, 
  0x25, 0x00, 0x31, 0x10, 0x00, 
  0x00, 0x9D
};
uint8_t ubxEnableGps[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 
  0x00, 0x01, 0x00, 0x00, 
  0x1F, 0x00, 0x31, 0x10, 0x01, 
  0xFB, 0x80
};
uint8_t ubxEnableBds[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 
  0x00, 0x01, 0x00, 0x00, 
  0x22, 0x00, 0x31, 0x10, 0x01, 
  0xFE, 0x8F
};

// CFG-NAVSPG-MAX_SVS set to 64 (0x40)
uint8_t ubxCfgValSet_maxSvs64[] = {
  0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00,          // Header
  0x00, 0x01, 0x00, 0x00,                      // Layer: RAM
  0x21, 0x00, 0x11, 0x20, 0x40,                // Key ID for MAX_SVS, Value: 64
  0x1A, 0x02                                   // Checksum
};

#endif

// 6 series

uint8_t ubxCfgNav5_dynmodel6[] = {
  0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF,
  0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x10, 0x27,
  0x00, 0x00, 0x05, 0x00, 0xFA, 0x00, 0xFA, 0x00,
  0x64, 0x00, 0x2C, 0x01, 0x00, 0x00, 0x00, 0x00,
  0x10, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x4D, 0xDB
};

uint8_t ubxCfgNav5_maxPerformance[] = {
  //ublox 6-series max performance mode
  0xB5, 0x62, 0x06, 0x11, 0x02, 0x00,  // Header/Command/Size
  0x08, 0x00,                          // Payload
  0x21, 0x91                           // Checksum
};

uint8_t ubxCfgNav5_powerSave[] = {
  // ublox 6-series powersave mode
  0xB5, 0x62, 0x06, 0x11, 0x02, 0x00,  // Header/Command/Size
  0x08, 0x01,                          // Payload
  0x22, 0x92                           // Checksum
};

//===== Horus mode deifinitions
#ifdef RSM4x4
// Horus v2 Mode 1 (32-byte) Binary Packet
struct HorusBinaryPacketV2 {
  uint16_t PayloadID;
  uint16_t Counter;
  uint8_t Hours;
  uint8_t Minutes;
  uint8_t Seconds;
  float Latitude;
  float Longitude;
  uint16_t Altitude;
  uint8_t Speed;  // Speed in km/h (0-255)
  uint8_t Sats;
  int8_t Temp;          // Twos Complement Temp value.
  uint8_t BattVoltage;  // 0 = 0.5v, 255 = 2.0V, linear steps in-between.
  int16_t dummy1;
  int16_t dummy2;
  uint8_t dummy3;
  uint16_t dummy4;
  uint16_t dummy5;
  uint16_t Checksum;  // CRC16-CCITT Checksum.
} __attribute__((packed));
#endif

// Buffers and counters.
// QI - Horus v2 - 32 bytes uncoded -> 65 bytes coded.
// QI - Horus v3 48 bytes -> 94 bytes coded
#define HORUS_UNCODED_BUFFER_SIZE 128
#define HORUS_CODED_BUFFER_SIZE 256
char rawbuffer[HORUS_UNCODED_BUFFER_SIZE];    // Buffer to temporarily store a raw binary packet.
// QI - Expanded to 256 bytes to fit the big 128 byte (Coded) v3 packet
char codedbuffer[HORUS_CODED_BUFFER_SIZE];  // Buffer to store an encoded binary packet
char* const debugbuffer = g_txScratch.dbgHex;  // shares g_txScratch (written only after packet encode)

uint32_t fsk4_base = 0, fsk4_baseHz = 0;
uint32_t fsk4_shift = 0, fsk4_shiftHz = 0;
uint32_t fsk4_bitDuration;
uint32_t fsk4_tones[4];
uint32_t fsk4_tonesHz[4];

//===== Morse mode definitions
// Morse code mapping for letters A-Z, digits 0-9 and the characters of morseSigns, in their order
const char morseSigns[] = "-./=?";
const char* MorseTable[41] = {
  ".-",     // A
  "-...",   // B
  "-.-.",   // C
  "-..",    // D
  ".",      // E
  "..-.",   // F
  "--.",    // G
  "....",   // H
  "..",     // I
  ".---",   // J
  "-.-",    // K
  ".-..",   // L
  "--",     // M
  "-.",     // N
  "---",    // O
  ".--.",   // P
  "--.-",   // Q
  ".-.",    // R
  "...",    // S
  "-",      // T
  "..-",    // U
  "...-",   // V
  ".--",    // W
  "-..-",   // X
  "-.--",   // Y
  "--..",   // Z
  "-----",  // 0
  ".----",  // 1
  "..---",  // 2
  "...--",  // 3
  "....-",  // 4
  ".....",  // 5
  "-....",  // 6
  "--...",  // 7
  "---..",  // 8
  "----.",  // 9
  "-....-", // -
  ".-.-.-", // .
  "-..-.",  // /
  "-...-",  // =
  "..--.."  // ?
};

char RPM411SerialNumber[9];
bool rpm411Error = false;
bool rpm411FrameValid = false;      // the last readout passed its checksum and holds sane values
bool rpm411ExternalClock = false;   // the module is clocked from the external oscillator (else from the RC one)
float rpm411Pressure = 0.0;         // from the counts of the module, before the ground-check factor and the filter
float rpm411InternalTemperature = 0.0;

//===== Radio config functions

void initSi4032(void) {                  //initial radio config, it is dynamic in code but this is the entry configuration for cw to work
  writeRegister(0x06, 0x00);             // Disable all interrupts
  writeRegister(0x07, 0x01);             // Set READY mode
  writeRegister(0x09, 0x7F);             // Cap = 12.5pF
  writeRegister(0x0A, 0x05);             // Clk output is 2MHz
  writeRegister(0x0B, 0xF4);             // GPIO0 is for RX data output
  writeRegister(0x0C, 0xEF);             // GPIO1 is TX/RX data CLK output
  writeRegister(0x0D, 0x00);             // GPIO2 for MCLK output
  writeRegister(0x0E, 0x00);             // GPIO port use default value
  writeRegister(0x0F, 0x80);             // adc config
  writeRegister(0x10, 0x00);             // offset or smth idk
  writeRegister(0x12, 0x20);             // temp sensor calibration
  writeRegister(0x13, 0x00);             // temp offset
  writeRegister(0x70, 0x20);             // No manchester code, no data whitening, data rate < 30Kbps
  writeRegister(0x1C, 0x1D);             // IF filter bandwidth
  writeRegister(0x1D, 0x40);             // AFC Loop
  writeRegister(0x20, 0xA1);             // Clock recovery
  writeRegister(0x21, 0x20);             // Clock recovery
  writeRegister(0x22, 0x4E);             // Clock recovery
  writeRegister(0x23, 0xA5);             // Clock recovery
  writeRegister(0x24, 0x00);             // Clock recovery timing
  writeRegister(0x25, 0x0A);             // Clock recovery timing
  writeRegister(0x2C, 0x00);             // Unused register
  writeRegister(0x2D, 0x00);             // Unused register
  writeRegister(0x2E, 0x00);             // Unused register
  writeRegister(0x6E, 0x27);             // TX data rate 1
  writeRegister(0x6F, 0x52);             // TX data rate 0
  writeRegister(0x30, 0x8C);             // Data access control
  writeRegister(0x32, 0xFF);             // Header control
  writeRegister(0x33, 0x42);             // Header control
  writeRegister(0x34, 64);               // 64 nibble = 32 byte preamble
  writeRegister(0x35, 0x20);             // Preamble detection
  writeRegister(0x36, 0x2D);             // Synchronize word
  writeRegister(0x37, 0xD4);             // Synchronize word
  writeRegister(0x3A, 's');              // Set TX header 3
  writeRegister(0x3B, 'o');              // Set TX header 2
  writeRegister(0x3C, 'n');              // Set TX header 1
  writeRegister(0x3D, 'g');              // Set TX header 0
  writeRegister(0x3E, bufPacketLength);  // Set packet length to 16 bytes
  writeRegister(0x3F, 's');              // Set RX header
  writeRegister(0x40, 'o');              // Set RX header
  writeRegister(0x41, 'n');              // Set RX header
  writeRegister(0x42, 'g');              // Set RX header
  writeRegister(0x43, 0xFF);             // Check all bits
  writeRegister(0x44, 0xFF);             // Check all bits
  writeRegister(0x45, 0xFF);             // Check all bits
  writeRegister(0x46, 0xFF);             // Check all bits
  writeRegister(0x56, 0x01);             // Unused register
  writeRegister(0x6D, 0x07);             // TX power to min (max = 0x07)
  writeRegister(0x79, 0x00);             // No frequency hopping
  writeRegister(0x7A, 0x00);             // No frequency hopping
  writeRegister(0x72, 0x08);
  writeRegister(0x73, 0x00);  // No frequency offset
  writeRegister(0x74, 0x00);  // No frequency offset
  writeRegister(0x75, 0x21);  // Frequency set to 435MHz 36/40
  writeRegister(0x76, 0x18);  // Frequency set to 435MHz
  writeRegister(0x77, 0x0A);  // Frequency set to 435Mhz
  writeRegister(0x5A, 0x7F);  // Unused register
  writeRegister(0x59, 0x40);  // Unused register
  writeRegister(0x58, 0x80);  // Unused register
  writeRegister(0x6A, 0x0B);  // Unused register
  writeRegister(0x68, 0x04);  // Unused register
  writeRegister(0x1F, 0x03);  // Unused register
}

void radioSoftReset() {
  writeRegister(0x07, 0x80);
}

// The watchdog stands still while a programmer holds the processor (RSM4x4: another register, see setup())
#ifdef RSM4x4
#define DEBUG_ALWAYS 0
#else
#define DEBUG_ALWAYS DBGMCU_CR_DBG_IWDG_STOP
#endif

bool radioTransmitting = false;          // the carrier is on, see yield()

#ifdef RSM4x4
#include "sounding.h"                    // the frames of the NFW Sounding Protocol, see soundingHandler()

extern "C" void osSystickHandler() { soundingFeed(); }   // the core calls it every millisecond
#endif

void radioEnableTx() {
  radioTransmitting = true;
  // Modified to set the PLL and Crystal enable bits to high. Not sure if this makes much difference.
  writeRegister(0x07, 0x4B);
}

void radioInhibitTx() {
  // Sleep mode, but with PLL idle mode enabled, in an attempt to reduce drift on key-up.
  writeRegister(0x07, 0x43);
  radioTransmitting = false;
}

void radioDisableTx() {
  writeRegister(0x07, 0x40);
  radioTransmitting = false;
}

static void referenceHeaterControl();

// The watchdog restarts a sonde that hangs, in the air as well: it transmits again within two
// minutes. Started in setup(), it runs until the next reset and has to be fed at least every
// 17 s, however fast its oscillator (30-60 kHz) happens to be. That is done below in yield(), so by
// everything that waits, and for every symbol of the long transmissions, which do not call it.
static void startWatchdog() {
  IWDG->KR  = 0xCCCC;        // start, this also turns its oscillator on
  IWDG->KR  = 0x5555;        // unlock
  IWDG->PR  = 6;             // clock / 256
  IWDG->RLR = 0xFFF;         // the longest period
  for (uint8_t i = 0; IWDG->SR && i < 10; i++) delay(1);
  IWDG->KR  = 0xAAAA;        // feed
}

// The weather station has its own, stricter rule, see weatherStationLoop()
static inline void feedWatchdog() {
  if (!weatherStationMode) IWDG->KR = 0xAAAA;
  referenceHeaterControl();
}

// Called by every loop that waits, also by the one inside delay(). The processor sleeps until the
// next interrupt, the millisecond tick or a received byte, instead of running in circles, which
// saves about 5.5 mA on both boards (datasheets: 7.3 -> 1.65 mA on the L412, 12.8 -> 7.3 mA on the
// F100). Not during a transmission: the supply would pulse with every tick and the carrier with it.
extern "C" void yield(void) {
  feedWatchdog();
#ifdef RSM4x4
  soundingHandler();
#endif
  if (radioTransmitting) return;
  __WFI();
  __NOP(); __NOP(); __NOP();             // for the programmer, see setup() (STM32L412 errata ES0456, 2.2.12)
}

//===== Low-Level SPI Communication for Si4032

// The registers belong to a frame of the sounding protocol until it is out
static inline void waitForRadio() {
#ifdef RSM4x4
  soundingFinish();
#endif
}

void writeRegister(uint8_t address, uint8_t data) {
  waitForRadio();
  digitalWrite(CS_RADIO_SPI, LOW);
  SPI_2.transfer(address | 0x80);  // Write mode using SPI2
  SPI_2.transfer(data);
  digitalWrite(CS_RADIO_SPI, HIGH);
}

uint8_t readRegister(uint8_t address) {
  uint8_t result;
  waitForRadio();
  digitalWrite(CS_RADIO_SPI, LOW);
  SPI_2.transfer(address & 0x7F);  // Read mode using SPI2
  result = SPI_2.transfer(0x00);
  digitalWrite(CS_RADIO_SPI, HIGH);
  return result;
}

void setRadioFrequency(const float frequency_mhz) {  // Si4032 PLL setup per the manufacturer datasheet (approach inspired by RS41ng, no code reused)
  uint8_t hbsel = (uint8_t)((frequency_mhz * (30.0f / SI4032_CLOCK)) >= 480.0f ? 1 : 0);

  uint8_t fb = (uint8_t)((((uint8_t)((frequency_mhz * (30.0f / SI4032_CLOCK)) / 10) - 24) - (24 * hbsel)) / (1 + hbsel));
  uint8_t gen_div = 3;  // constant - not possible to change!
  uint16_t fc = (uint16_t)(((frequency_mhz / ((SI4032_CLOCK / gen_div) * (hbsel + 1))) - fb - 24) * 64000 + 0.5f);   // to the nearest step (271 Hz)
  writeRegister(0x75, (uint8_t)(0b01000000 | (fb & 0b11111) | ((hbsel & 0b1) << 5)));
  writeRegister(0x76, (uint8_t)(((uint16_t)fc >> 8U) & 0xffU));
  writeRegister(0x77, (uint8_t)((uint16_t)fc & 0xff));
}

void setRadioPower(uint8_t power) {
  writeRegister(0x6D, power & 0x7U);
  currentRadioPwrSetting = power;
}

void setRadioOffset(uint16_t offset) {
  writeRegister(0x73, offset);
  writeRegister(0x74, 0);
}

void setRadioSmallOffset(uint8_t offset) {
  writeRegister(0x73, offset);
}

void setRadioDeviation(uint8_t deviation) {
  // The frequency deviation can be calculated: Fd = 625 Hz x fd[8:0].
  // Zero disables deviation between 0/1 bits
  writeRegister(0x72, deviation);
}

void setRadioModulation(int modulationNumber) {
  /* modulationNumber:
    = 0 = no modulation (CW)
    = 1 = OOK
    = 2 = FSK
    = 3 = GFSK
    */

  if (modulationNumber == 0) {
    writeRegister(0x71, 0x00);  //cw
  } else if (modulationNumber == 1) {
    writeRegister(0x71, 0b00010001);  //OOK
  } else if (modulationNumber == 2) {
    writeRegister(0x71, 0b00010010);  //FSK, FIFO source mode
  } else if (modulationNumber == 3) {
    writeRegister(0x71, 0x22);  //GFSK
  } else {
    writeRegister(0x71, 0x00);  //error handling
  }
}

//===== Radio modes functions

//rtty
void sendRTTYPacket(const char* message) {
  rttySendBit(1);
  delay(100);
  while (*message) {
    rttySendCharacter(*message++);
  }
}

void rttySendBit(bool bitValue) {
  if (bitValue) {
    setRadioSmallOffset(RTTY_RADIO_MARK_OFFSET);
  } else {
    setRadioSmallOffset(RTTY_RADIO_SPACE_OFFSET);
  }
  delayMicroseconds(rttyBitDelay);  // Fixed delay according to baud rate
  feedWatchdog();
}

void rttySendStopBits() {
  // Send stop bits
  setRadioSmallOffset(RTTY_RADIO_MARK_OFFSET);
  delayMicroseconds(int(rttyStopBits * rttyBitDelay));  // Delay of stop bits
}

void rttySendCharacter(char character) {
  // Encode character to RTTY format (assuming default encoding and no special encoding needed for . and -)
  // Send start bits
  rttySendBit(0);

  // Character encoding (use default encoding, 7-bit or 8-bit)
  uint8_t encoding = (uint8_t)character;  // Assuming ASCII encoding for characters
  for (int i = 0; i < rttyBits; i++) {
    rttySendBit((encoding >> i) & 0x01);
  }

  rttySendStopBits();
}

//morse
void transmitMorseChar(const char* morseChar, int unitTime) {
  while (*morseChar) {
    if (*morseChar == '.') {
      // Dot: 1 unit time on
      radioEnableTx();
      delay(unitTime);
      radioDisableTx();
    } else if (*morseChar == '-') {
      // Dash: 3 unit times on
      radioEnableTx();
      delay(3 * unitTime);
      radioDisableTx();
    }
    // Space between elements: 1 unit time off
    delay(unitTime);

    morseChar++;

    buttonHandler();
  }
}

void transmitMorseString(const char* str, int unitTime) {
  while (*str) {
    char c = *str++;
    if (c >= 'a' && c <= 'z') c -= 'a' - 'A';

    const char* sign = strchr(morseSigns, c);
    int code = -1;
    if (c >= 'A' && c <= 'Z') code = c - 'A';
    else if (c >= '0' && c <= '9') code = c - '0' + 26;
    else if (sign) code = sign - morseSigns + 36;

    if (code >= 0) {
      transmitMorseChar(MorseTable[code], unitTime);   // ends with 1 unit off
      delay(2 * unitTime);   // space between characters: 3 units
    } else {
      delay(4 * unitTime);   // space between words: 7 units. A comma, a colon etc. is a pause, too
    }
  }
}

//4fsk implementation for horus
void fsk4_tone(int t) {
  switch (t) {
    case 0:
      setRadioSmallOffset(0x01);
      break;
    case 1:
      setRadioSmallOffset(0x02);
      break;
    case 2:
      setRadioSmallOffset(0x03);
      break;
    case 3:
      setRadioSmallOffset(0x04);
      break;
    default:
      setRadioSmallOffset(0x01);
  }

  delayMicroseconds(fsk4_bitDuration);
  feedWatchdog();
}

void fsk4_idle() {
  fsk4_tone(0);
}

void fsk4_preamble(uint8_t len) {
  int k;
  for (k = 0; k < len; k++) {
    fsk4_writebyte(0x1B);
  }
}

size_t fsk4_writebyte(uint8_t b) {
  int k;
  // Send symbols MSB first.
  for (k = 0; k < 4; k++) {
    // Extract 4FSK symbol (2 bits)
    uint8_t symbol = (b & 0xC0) >> 6;
    // Modulate
    fsk4_tone(symbol);
    // Shift to next symbol.
    b = b << 2;
  }

  return (1);
}

size_t fsk4_write(char* buff, size_t len) {
  size_t n = 0;
  for (size_t i = 0; i < len; i++) {
    n += fsk4_writebyte(buff[i]);
  }
  return (n);
}

//===== Radio payload creation
// UKHAS format: $$$$CALLSIGN,counter,HH:MM:SS,latitude,longitude,altitude,satellites,battery (V),temperature*CRC16
const char* createRttyMorsePayload() {
  char* line = g_txScratch.text;
  char latitude[20], longitude[20], battery[20];
  const int temperature = (sensorBoomFault || !sensorBoomEnable) ? (int)readAvgIntTemp() : (int)roundToInt(mainTemperatureValue);

  rttyFrameCounter++;
  snprintf(line, sizeof(g_txScratch.text) - 8, "$$$$%s,%u,%02d:%02d:%02d,%s,%s,%d,%d,%s,%d", CALLSIGN, rttyFrameCounter, gpsHours, gpsMinutes, gpsSeconds,
           floatToText(latitude, gpsLat, 5), floatToText(longitude, gpsLong, 5), (int)gpsAlt, gpsSats, floatToText(battery, readBatteryVoltage(), 2), temperature);

  char* payload = line + 4;   // the checksum covers what follows the dollar signs
  for (char* c = payload; *c; c++) if (*c >= 'a' && *c <= 'z') *c -= 'a' - 'A';
  const unsigned int length = strlen(payload);
  sprintf(payload + length, "*%04X\n", rttyCrc16Checksum((unsigned char*)payload, length));

  return line;
}

// Horus V3 mode - protocol and code provided by Mark VK5QI - big thanks for awesome work on code and the protocol!!!
int buildHorusV3Packet(char* uncoded_buffer){
  // Horus v3 packets are encoded using ASN1, and are encapsulated in packets
  // of sizes 32, 48, 64, 96 or 128 bytes (before coding)
  // The CRC16 for these packets is located at the *start* of the packet, still little-endian encoded

  // Erase the uncoded buffer
  // This has the effect of padding out the unused bytes in the packet with zeros
  memset(uncoded_buffer, 0, HORUS_UNCODED_BUFFER_SIZE);

  // Increment packet count
  horusV3PacketCount++;

  // Should check how this is allocated in memory.

  // Hardcoded dummy test packet. 
  // Need to check how this is allocated in memory. how much it uses.
  // .. also does it get cleared?

  // Clamp all fields to their ASN.1-schema limits before encoding.
  // Exceeding any limit causes the encoder to return an error and drop the packet.
  const uint8_t  asn_sats      = constrain(gpsSats,                                  0,      31);
  const int32_t  asn_alt       = constrain((int32_t)gpsAlt,                      -1000,   50000);
  const uint16_t asn_speed     = constrain((int32_t)gpsSpeedKph,                     0,     512);
  const uint16_t asn_pressure  = constrain(roundToInt(pressureValue*10),              0,   12000);
  const int16_t  asn_tempExt   = constrain(roundToInt(mainTemperatureValue*10),    -1023,    1023);
  const int16_t  asn_tempCust1 = constrain(roundToInt(extHeaterTemperatureValue*10), -1023,  1023);
  const uint8_t  asn_humidity  = constrain(roundToInt(humidityValue),                   0,     100);
  const int16_t  asn_tempInt   = constrain((int32_t)(readAvgIntTemp()*10),          -1023,    1023);
  const int16_t  asn_ascent    = constrain((int32_t)(vVCalc*100),                  -32767,   32767);

  horusTelemetry& asnMessage = g_txScratch.horusMsg;   // shared off-stack instance (see g_txScratch)
  new (&asnMessage) horusTelemetry{
#ifndef RSM4x4
        .payloadCallsign  = HORUS_V3_CALLSIGN,
#endif
        .sequenceNumber = horusV3PacketCount,
        .timeOfDaySeconds  = gpsHours*3600 + gpsMinutes*60 + gpsSeconds,
        .latitude = (int)(gpsLat*100000),
        .longitude = (int)(gpsLong*100000),
        .altitudeMeters = asn_alt,
        // Standard-packet extra sensors: only the ozone fields (p3, o3ppb), and
        // only in ozone mode. gpspwr and the other GPS diagnostics now live in the
        // data recorder, not here. extraSensors is omitted entirely otherwise
        // (its exist flag is set from xdataPortMode below).
        .extraSensors = {
          .nCount = 2,
          .arr = {
            { .name = "p3",     .values = { .kind = horusReal_PRESENT, .u = { .horusReal = { .nCount = 1, .arr = { xdataOzonePartialPressure } } } }, .exist = { .name = true, .values = true } },
            { .name = "o3ppb",  .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)xdataOzonePpb } } } },        .exist = { .name = true, .values = true } },
          },
        },
        .velocityHorizontalKilometersPerHour = asn_speed,
        .gnssSatellitesVisible = asn_sats,
        .ascentRateCentimetersPerSecond = asn_ascent,
        .pressurehPa_x10 = asn_pressure,
        .temperatureCelsius_x10 = {
            .internal = asn_tempInt,
            .external = asn_tempExt,
            .custom1 = asn_tempCust1,
            .custom2 = 0,
            .exist = {
                .internal = true,
                .external = true,
                .custom1 = true,
                .custom2 = false
            }
        },
        .humidityPercentage = asn_humidity,
        .milliVolts = {
            .battery = (int)(readBatteryVoltage()*1000),
            // I'm not sure we need to explicitly indicate which of these fields exist, but just to be safe...
            .exist = {
                .battery = true,
                .solar = false,
                .custom1 = false,
                .custom2 = false
            }
        },
        // We need to explicitly specify which optional fields we want to include in the packet
        .exist = {
            .extraSensors = (xdataPortMode == 3),   // ozone fields only; omitted in normal mode
            .velocityHorizontalKilometersPerHour = true,
            .gnssSatellitesVisible = true,
            .ascentRateCentimetersPerSecond = true,
            .pressurehPa_x10 = true,
            .temperatureCelsius_x10 = true,
            .humidityPercentage = true,
            .milliVolts = true
        }
    };

#ifdef RSM4x4
    strcpy(asnMessage.payloadCallsign, HORUS_V3_CALLSIGN);   // a variable there, of the same size
#endif

    if (!horusV3ExtraSensorsEnable) {
      asnMessage.exist.extraSensors = false;
      asnMessage.temperatureCelsius_x10.exist.custom1 = false;
    }

    if (sensorBoomEnable == false) {
      asnMessage.temperatureCelsius_x10.exist.external = false;
      asnMessage.exist.humidityPercentage = false;
      if (horusV3ExtraSensorsEnable) {
        asnMessage.temperatureCelsius_x10.exist.custom1 = false;
      }
    }

    // Drop the pressure field entirely when pressure is off, rather than sending a present
    // field reading 0.0 hPa (which a receiver cannot tell from a real sea-level-ish reading).
    // Only mode 0 is "off": the pressure of mode 2 is computed from the GPS altitude, so it is data too.
    if (pressureMode == 0 || !pressureStarted) {
      asnMessage.exist.pressurehPa_x10 = false;
    }

    // The encoder needs a data structure for the serialization
    // Again - how much memory is allocated here?
    BitStream encodedMessage;

    // The Encoder may fail and update an error code
    int errCode;

    // Initialization associates the buffer to the bit stream
    // We want to write the uncoded message starting at 2 bytes into the message.

    BitStream_Init (&encodedMessage,
                    (unsigned char*)(uncoded_buffer+2),
                    HORUS_UNCODED_BUFFER_SIZE-2  // buffer starts at +2, so only 126 bytes are available
    );
    // Originally this function call used a MUCH larger value for count
    //horusTelemetry_REQUIRED_BYTES_FOR_ENCODING);
    
    // Encode the message using uPER encoding rule

    // We patch in assert functionality in assert_override.h
    // Before running encode we set assert_value = 0
    // Then check the value in assert_value
    assert_value = 0;

    if (!horusTelemetry_Encode(&asnMessage,
                        &encodedMessage,
                        &errCode,
                        true) || assert_value != 0)
    {  
        // Not at this error helps that much in a flight, but it helps
        // us when debugging!   
        if (xdataPortMode == 1) {
          if(errCode > 0){
            xdataSerial.print("[err]: HORUS v3 Encoding Failed: ");
            xdataSerial.println(errCode);
          }
          if(assert_value != 0){
            xdataSerial.println("[err]: HORUS v3 Assert Failure, maybe hit buffer size limit");
          }
        }
        // Need to check what happens here.
        return 0;
    }
    else 
    {
        // Encoding was successful!
        // Now we need to figure out the required frame size, and add the CRC.
        int encodedSize = BitStream_GetLength(&encodedMessage);

        // Determine the required frame size.
        // Probably should do this from a list of valid sizes in a neater manner
        int frameSize = 128;
        if (encodedSize <= 30){
          frameSize = 32;
        } else if (encodedSize <= 46){
          frameSize = 48;
        } else if (encodedSize <= 62){
          frameSize = 64;
        } else if (encodedSize <= 94){
          frameSize = 96;
        } else if (encodedSize <= 126){
          frameSize = 128;
        }

        // Calculate CRC16 over the frame, starting at byte 2
        uint16_t packetCrc = (uint16_t)crc16((unsigned char *)(uncoded_buffer + 2),
                                     frameSize - 2);
        // Write CRC into bytes 0-1 of the packet
        memcpy(uncoded_buffer, &packetCrc, sizeof(packetCrc));  // little‑endian on STM32

        if (xdataPortMode == 1) {
          xdataSerial.print("[info]: HORUS v3 ASN1: ");
          xdataSerial.print(encodedSize);
          xdataSerial.print(" Frame: ");
          xdataSerial.println(frameSize);
        }

        return frameSize;
    }

    return 0;
}

#if defined(RSM4x4) || defined(RSM4x2)   // dataRecorder runs on both boards
int buildHorusV3PacketDataRecorder(char* uncoded_buffer, uint8_t page){
  // Horus v3 packets are encoded using ASN1, and are encapsulated in packets
  // of sizes 32, 48, 64, 96 or 128 bytes (before coding)
  // The CRC16 for these packets is located at the *start* of the packet, still little-endian encoded

  // Erase the uncoded buffer
  // This has the effect of padding out the unused bytes in the packet with zeros
  memset(uncoded_buffer, 0, HORUS_UNCODED_BUFFER_SIZE);

  // Increment packet count
  horusV3PacketCount++;

  // Clamp all ASN.1-constrained fields
  const uint8_t  dr_sats      = constrain(gpsSats,                                  0,     31);
  const int32_t  dr_alt       = constrain((int32_t)gpsAlt,                      -1000,  50000);
  const uint16_t dr_speed     = constrain((int32_t)gpsSpeedKph,                     0,    512);
  const uint16_t dr_pressure  = constrain(roundToInt(pressureValue*10),              0,  12000);
  const int16_t  dr_tempInt   = constrain((int32_t)(readAvgIntTemp()*10),        -1023,   1023);
  const int16_t  dr_tempExt   = constrain(roundToInt(mainTemperatureValue*10),    -1023,   1023);
  const int16_t  dr_tempCust1 = constrain(roundToInt(extHeaterTemperatureValue*10), -1023, 1023);
  const uint8_t  dr_humidity  = constrain(roundToInt(humidityValue),                   0,    100);
  const int16_t  dr_ascent    = constrain((int32_t)(vVCalc*100),                  -32767,  32767);

  horusTelemetry& asnMessage = g_txScratch.horusMsg;   // shared off-stack instance (see g_txScratch)
  new (&asnMessage) horusTelemetry{
#ifndef RSM4x4
      .payloadCallsign = HORUS_V3_CALLSIGN,
#endif
      .sequenceNumber = horusV3PacketCount,
      .timeOfDaySeconds = gpsHours * 3600 + gpsMinutes * 60 + gpsSeconds,
      .latitude = (int)(gpsLat * 100000),
      .longitude = (int)(gpsLong * 100000),
      .altitudeMeters = dr_alt,

      // 4 individually named sensors per packet (ASN.1 hard limit: max 4 per packet).
      // Pages: 0=A GNSS diagnostics, 1=B GNSS integrity, 2=C satellite counts,
      // 3=D flight stats, 4=E thermal/heater, 5=F ozone pump, 6=G OIF411.
      .extraSensors = [&]() -> horusAdditionalSensors {
        if (page == 0) {                          // A: GNSS diagnostics
          // Only count rejected config messages (NAKs). Frame checksum errors are not
          // counted: on the slower RSM4x2 they are mostly harmless UART-overrun noise and
          // climbed fast enough to swamp the meaningful config-NAK signal.
          const int ubxErrs = (int)gpsCfgNakCount;
          return { .nCount = 4, .arr = {
            { .name = "gpspwr", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gpsStatus        } } } }, .exist = { .name = true, .values = true } },
            { .name = "pdop",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)roundToInt(gpsHdop) } } } }, .exist = { .name = true, .values = true } },
            { .name = "resets", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gpsResetCounter  } } } }, .exist = { .name = true, .values = true } },
            { .name = "ubxerrs",.values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { ubxErrs              } } } }, .exist = { .name = true, .values = true } },
          }};
        } else if (page == 1) {                   // B: GNSS integrity (RSM4x4/M10 only; skipped on RSM4x2)
          // The 0..255 CW jam indicator, the spoofing state (NAV-STATUS) and the combined
          // integrity warning.
          return { .nCount = 3, .arr = {
            { .name = "jamlvl",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gps.jamIndicator } } } }, .exist = { .name = true, .values = true } },
            { .name = "spoofing", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gps.spoofState   } } } }, .exist = { .name = true, .values = true } },
            { .name = "integrity",.values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gpsJamWarning    } } } }, .exist = { .name = true, .values = true } },
          }};
        } else if (page == 3) {                   // D: flight statistics
          return { .nCount = 4, .arr = {
            { .name = "flying", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)beganFlying      } } } }, .exist = { .name = true, .values = true } },
            { .name = "burst",  .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)burstDetected    } } } }, .exist = { .name = true, .values = true } },
            { .name = "hmax",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)maxAlt           } } } }, .exist = { .name = true, .values = true } },
            { .name = "vmax",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)maxSpeed         } } } }, .exist = { .name = true, .values = true } },
          }};
        } else if (page == 2) {                   // C: satellites used per constellation
          // The four ranging constellations the M10 tracks: GPS, Galileo, BeiDou, GLONASS
          // (an inactive one just reads 0). SBAS is an augmentation, not counted here.
          return { .nCount = 4, .arr = {
            { .name = "gpscount", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gps.satGps } } } }, .exist = { .name = true, .values = true } },
            { .name = "galcount", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gps.satGal } } } }, .exist = { .name = true, .values = true } },
            { .name = "beicount", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gps.satBds } } } }, .exist = { .name = true, .values = true } },
            { .name = "glocount", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)gps.satGlo } } } }, .exist = { .name = true, .values = true } },
          }};
        } else if (page == 5) {                   // F: ozone pump
          // Physical measurements go out as floats (horusReal) so a decoder shows the
          // real value (17.1 C), not a scaled integer (171). Only flags/versions stay int.
          return { .nCount = 4, .arr = {
            { .name = "pumpt",  .values = { .kind = horusReal_PRESENT, .u = { .horusReal = { .nCount = 1, .arr = { xdataOzonePumpTemperature } } } }, .exist = { .name = true, .values = true } },
            { .name = "o3c",    .values = { .kind = horusReal_PRESENT, .u = { .horusReal = { .nCount = 1, .arr = { xdataOzoneCurrent         } } } }, .exist = { .name = true, .values = true } },
            { .name = "pumpu",  .values = { .kind = horusReal_PRESENT, .u = { .horusReal = { .nCount = 1, .arr = { xdataOzoneBatteryVoltage  } } } }, .exist = { .name = true, .values = true } },
            { .name = "pumpc",  .values = { .kind = horusReal_PRESENT, .u = { .horusReal = { .nCount = 1, .arr = { xdataOzonePumpCurrent     } } } }, .exist = { .name = true, .values = true } },
          }};
        } else if (page == 6) {                   // G: OIF411
          return { .nCount = 4, .arr = {
            { .name = "oifu",    .values = { .kind = horusReal_PRESENT, .u = { .horusReal = { .nCount = 1, .arr = { xdataOzoneExtVoltage                 } } } }, .exist = { .name = true, .values = true } },
            { .name = "oiferr",  .values = { .kind = horusInt_PRESENT,  .u = { .horusInt  = { .nCount = 1, .arr = { (xdataOzoneDiagnostics != 0) ? 1 : 0 } } } }, .exist = { .name = true, .values = true } },
            { .name = "oifver",  .values = { .kind = horusInt_PRESENT,  .u = { .horusInt  = { .nCount = 1, .arr = { (int)xdataOzoneFwVersion             } } } }, .exist = { .name = true, .values = true } },
            { .name = "o3ppb",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)xdataOzonePpb                   } } } }, .exist = { .name = true, .values = true } },
          }};
        } else {                                  // E (page 4): thermal / heater
          return { .nCount = 4, .arr = {
            { .name = "radiotemp", .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)readRadioTemp()           } } } }, .exist = { .name = true, .values = true } },
            { .name = "rpmtemp",  .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)rpm411InternalTemperature  } } } }, .exist = { .name = true, .values = true } },
            { .name = "extpwr",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)extHeaterPwmStatus         } } } }, .exist = { .name = true, .values = true } },
            { .name = "refpwr",   .values = { .kind = horusInt_PRESENT, .u = { .horusInt = { .nCount = 1, .arr = { (int)referenceHeaterStatus      } } } }, .exist = { .name = true, .values = true } },
          }};
        }
      }(),

      .velocityHorizontalKilometersPerHour = dr_speed,
      .gnssSatellitesVisible = dr_sats,
      .ascentRateCentimetersPerSecond = dr_ascent,
      .pressurehPa_x10 = dr_pressure,

      .temperatureCelsius_x10 = {
          .internal = dr_tempInt,
          .external = dr_tempExt,
          .custom1  = dr_tempCust1,
          .custom2  = 0,
          .exist = { .internal = true, .external = true, .custom1 = true, .custom2 = false }
      },

      .humidityPercentage = dr_humidity,

      .milliVolts = {
          .battery = (int)(readBatteryVoltage() * 1000),
          .exist = { .battery = true, .solar = false, .custom1 = false, .custom2 = false }
      },

      .exist = {
          .extraSensors = true,
          .velocityHorizontalKilometersPerHour = true,
          .gnssSatellitesVisible = true,
          .ascentRateCentimetersPerSecond = true,
          .pressurehPa_x10 = true,
          .temperatureCelsius_x10 = true,
          .humidityPercentage = true,
          .milliVolts = true
      }
  };

#ifdef RSM4x4
    strcpy(asnMessage.payloadCallsign, HORUS_V3_CALLSIGN);   // a variable there, of the same size
#endif

    // Same field trimming as the standard packet (buildHorusV3Packet): a disabled sensor is
    // omitted, not sent as a present zero. This matters more here than in the standard packet,
    // since these frames already carry 4 named sensors against the 128-byte limit.
    // extraSensors is NOT touched: the named pages are the whole point of the recorder, and it
    // is gated by dataRecorderEnable, independently of horusV3ExtraSensorsEnable.
    if (sensorBoomEnable == false) {
      asnMessage.temperatureCelsius_x10.exist.external = false;   // boom air temperature
      asnMessage.temperatureCelsius_x10.exist.custom1  = false;   // humidity heater sensor, also on the boom
      asnMessage.exist.humidityPercentage = false;
    }

    if (pressureMode == 0 || !pressureStarted) {
      asnMessage.exist.pressurehPa_x10 = false;
    }

    // The encoder needs a data structure for the serialization
    // Again - how much memory is allocated here?
    BitStream encodedMessage;

    // The Encoder may fail and update an error code
    int errCode;

    // Initialization associates the buffer to the bit stream
    // We want to write the uncoded message starting at 2 bytes into the message.

    BitStream_Init (&encodedMessage,
                    (unsigned char*)(uncoded_buffer+2),
                    HORUS_UNCODED_BUFFER_SIZE-2  // buffer starts at +2, so only 126 bytes are available
    );
    // Originally this function call used a MUCH larger value for count
    //horusTelemetry_REQUIRED_BYTES_FOR_ENCODING);
    
    // Encode the message using uPER encoding rule

    // We patch in assert functionality in assert_override.h
    // Before running encode we set assert_value = 0
    // Then check the value in assert_value
    assert_value = 0;

    if (!horusTelemetry_Encode(&asnMessage,
                        &encodedMessage,
                        &errCode,
                        true) || assert_value != 0)
    {  
        // Not at this error helps that much in a flight, but it helps
        // us when debugging!   
        if (xdataPortMode == 1) {
          if(errCode > 0){
            xdataSerial.print("[err]: HORUS v3 Encoding Failed: ");
            xdataSerial.println(errCode);
          }
          if(assert_value != 0){
            xdataSerial.println("[err]: HORUS v3 Assert Failure, maybe hit buffer size limit");
          }
        }
        // Need to check what happens here.
        return 0;
    }
    else 
    {
        // Encoding was successful!
        // Now we need to figure out the required frame size, and add the CRC.
        int encodedSize = BitStream_GetLength(&encodedMessage);

        // Determine the required frame size.
        // Probably should do this from a list of valid sizes in a neater manner
        int frameSize = 128;
        if (encodedSize <= 30){
          frameSize = 32;
        } else if (encodedSize <= 46){
          frameSize = 48;
        } else if (encodedSize <= 62){
          frameSize = 64;
        } else if (encodedSize <= 94){
          frameSize = 96;
        } else if (encodedSize <= 126){
          frameSize = 128;
        }

        // Calculate CRC16 over the frame, starting at byte 2
        uint16_t packetCrc = (uint16_t)crc16((unsigned char *)(uncoded_buffer + 2),
                                     frameSize - 2);
        // Write CRC into bytes 0-1 of the packet
        memcpy(uncoded_buffer, &packetCrc, sizeof(packetCrc));  // little‑endian on STM32

        if (xdataPortMode == 1) {
          xdataSerial.print("[info]: HORUS v3 ASN1: ");
          xdataSerial.print(encodedSize);
          xdataSerial.print(" Frame: ");
          xdataSerial.println(frameSize);
        }

        return frameSize;
    }

    return 0;
}
#endif  // dataRecorder (buildHorusV3PacketDataRecorder) - both boards

#ifdef RSM4x4
int build_horus_binary_packet_v2(char* buffer) {
  horusPacketCount++;

  struct HorusBinaryPacketV2 BinaryPacketV2;

  BinaryPacketV2.PayloadID = horusPayloadId;
  BinaryPacketV2.Counter = horusPacketCount;
  BinaryPacketV2.Hours = gpsHours;
  BinaryPacketV2.Minutes = gpsMinutes;
  BinaryPacketV2.Seconds = gpsSeconds;
  BinaryPacketV2.Latitude = gpsLat;
  BinaryPacketV2.Longitude = gpsLong;
  BinaryPacketV2.Altitude = constrain(gpsAlt, 0.0f, 65535.0f);
  BinaryPacketV2.Speed = constrain(gpsSpeedKph, 0.0f, 255.0f);
  BinaryPacketV2.BattVoltage = map(readBatteryVoltage() * 100, 0, 5 * 100, 0, 255);
  BinaryPacketV2.Sats = gpsSats;
  BinaryPacketV2.Temp = readAvgIntTemp();

  BinaryPacketV2.dummy1 = vVCalc * 100;
  BinaryPacketV2.dummy2 = roundToInt(mainTemperatureValue * 10);
  BinaryPacketV2.dummy3 = roundToInt(humidityValue);
  BinaryPacketV2.dummy4 = roundToInt(pressureValue * 10);
  BinaryPacketV2.dummy5 = 0;

  BinaryPacketV2.Checksum = (uint16_t)crc16((unsigned char*)&BinaryPacketV2, sizeof(BinaryPacketV2) - 2);

  memcpy(buffer, &BinaryPacketV2, sizeof(BinaryPacketV2));

  return sizeof(struct HorusBinaryPacketV2);
}
#endif

//===== Function-only algorythms (for horus modem etc.)

unsigned int _crc_xmodem_update(unsigned int crc, uint8_t data) {
  crc ^= data << 8;
  for (int i = 0; i < 8; i++) {
    if (crc & 0x8000) {
      crc = (crc << 1) ^ 0x1021;
    } else {
      crc <<= 1;
    }
  }
  return crc;
}

// CRC16 Calculation
unsigned int crc16(unsigned char* string, unsigned int len) {
  unsigned int crc = 0xFFFF;  // Initial seed
  for (unsigned int i = 0; i < len; i++) {
    crc = _crc_xmodem_update(crc, string[i]);
  }
  return crc;
}

uint16_t rttyCrc16Checksum(unsigned char* string, unsigned int len) {
  return crc16(string, len);
}

void PrintHex(char* data, uint8_t length, char* tmp) {
  // Print char data as hex
  byte first;
  int j = 0;
  for (uint8_t i = 0; i < length; i++) {
    first = ((uint8_t)data[i] >> 4) | 48;
    if (first > 57) tmp[j] = first + (byte)39;
    else tmp[j] = first;
    j++;

    first = ((uint8_t)data[i] & 0x0F) | 48;
    if (first > 57) tmp[j] = first + (byte)39;
    else tmp[j] = first;
    j++;
  }
  tmp[length * 2] = 0;
}

//===== System operation handlers

void hardwarePowerShutdown() {
  radioDisableTx();

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: SHUTDOWN - powering off");
  }

  for (int i = 0; i < 3; i++) {
    redLed();
    delay(200);
    bothLedOff();
    delay(200);
  }
  forgetCalibration();
  digitalWrite(PSU_SHUTDOWN_PIN, HIGH);
}

// Pressed: the button pin is as high as the battery, and the sonde runs on batteries (so it won't go
// crazy when plugged for example into a programmer). Three times in a row, because a press can switch
// the sonde off and a single bad conversion must not.
static bool buttonPressed() {
#ifdef RSM4x4
  const uint8_t times = nfcOn ? 40 : 3;     // the field of a phone looks the same. A phone soon makes gaps in it, a finger does not
#else
  constexpr uint8_t times = 3;
#endif
  for (uint8_t i = 0; i < times; i++) {
    if (i) delay(10);
    const int battery = analogRead(VBAT_PIN);
    if (battery <= 80 || analogRead(VBTN_PIN) + 50 <= battery) return false;
#ifdef RSM4x4
    if (nfcNear()) return false;
#endif
  }
  return true;
}

void buttonHandlerSimplified() {  //no special effects compared to normal button handler
  if (weatherStationMode) IWDG->KR = 0xAAAA;   // all procedures that take long look at the button here: feed the watchdog, see weatherStationLoop()
#ifdef RSM4x4
  nfcHandler();
#endif
  if (buttonPressed()) {
    if (buttonMode > 0) {
      hardwarePowerShutdown();
    }
  }
}

void buttonHandler() {
  if (buttonPressed()) {
    if (buttonMode == 0) {

    } else if (buttonMode == 1) {
      hardwarePowerShutdown();
    } else if (buttonMode == 2) {
      while (btnCounter < 3 && analogRead(VBTN_PIN) + 50 > analogRead(VBAT_PIN)) {
        greenLed();
        delay(400);
        redLed();
        delay(400);
        bothLedOff();
        if (xdataPortMode == 1) {
          xdataSerial.print("*");
        }
        btnCounter++;
      }

      if (btnCounter == 1) {
        //empty, except canceling some functions:

        if (improvedGpsPerformance && gpsSats < 4 && gpsOperationMode != 0 && !cancelGpsImprovement) {  //disable improvedGpsPerformance wait
          cancelGpsImprovement = true;
          redLed();
          delay(200);
          bothLedOff();
        }

      } else if (btnCounter == 2) {
        if (radioEnablePA == true) {
          radioEnablePA = false;

          for (int i = 0; i < btnCounter; i++) {
            redLed();
            delay(50);
            bothLedOff();
            delay(50);
          }

          if (xdataPortMode == 1) {
            xdataSerial.println("Radio PA disabled");
          }

        } else {
          radioEnablePA = true;

          for (int i = 0; i < btnCounter; i++) {
            greenLed();
            delay(50);
            bothLedOff();
            delay(50);
          }

          if (xdataPortMode == 1) {
            xdataSerial.println("Radio PA enabled");
          }
        }

      } else if (btnCounter == 3) {
        hardwarePowerShutdown();
      }

      btnCounter = 0;
    }
  }
}

void deviceStatusHandler() {
  if (millis() > 900000UL) DBGMCU->CR = DEBUG_ALWAYS;      // see setup()

  // Status model is intentionally simple: only OK or ERR (no 'warn' state).
  vBatWarn = false;
  gpsFixWarn = false;

  err = false;
  ok = true;  // Default to ok until proven otherwise

  float vBat = readBatteryVoltage();
  if (vBat < vBatWarnValue) {
    vBatWarn = true;
  }

  if (gpsSats < gpsSatsWarnValue) {
    if (gpsOperationMode == 0) {
      gpsFixWarn = false;

    } else {
      gpsFixWarn = true;

      if (!weatherStationMode) setStage("50");
    }
  } else if (!weatherStationMode) {
    setStage("59");
  }

  // OIF411 error: only internal diagnostics faults (0x0004, 0x0400) light the red LED.
  // Connection timeout is informational only - not an LED error (timeouts are normal at boot).
  bool oif411Err = (xdataPortMode == 3) &&
                   (xdataOzoneDiagnostics != 0 && xdataOzoneDiagnostics != 0xFFFF);
  if (sensorBoomFault || calibrationError || rpm411Error || vBatWarn || oif411Err || settingsDamaged()) {
    err = true;
    ok = false;
  } else {
    err = false;
    ok = true;
  }

  ledsEnable = ledStatusEnable && (ledAutoDisableHeight == 0 || trackAltitude <= ledAutoDisableHeight);
  if (ledsEnable && !weatherStationMode) {     // the station flashes it, see weatherStationLoop()
    bool noGpsFix = (gpsOperationMode != 0 && gpsSats < 5);

    if (err) {
      redLed();
    } else if (noGpsFix) {
      orangeLed();
    } else {
      greenLed();
    }
  } else {
    bothLedOff();
  }
#ifdef RSM4x4
  nfcHandler();
#endif
}

void serialStatusHandler() {
  if (xdataPortMode != 1) return;

  if (sensorBoomFault)  xdataSerial.println(F("[err]: sensorBoom - sensor boom fault"));
  if (calibrationError) xdataSerial.println(F("[err]: calibration - calibration error"));
  if (rpm411Error)      xdataSerial.println(F("[err]: rpm411 - RPM411 connection error"));
  if (settingsDamaged()) xdataSerial.println(F("[err]: settings - the saved settings are damaged, those from the build are in use"));
  if (vBatWarn)         xdataSerial.println(F("[warn]: vBat - low battery voltage"));
  if (gpsFixWarn)       xdataSerial.println(F("[warn]: gpsFix - no GPS fix, waiting..."));
  if (ok)               xdataSerial.println(F("[ok]: all systems nominal"));
}

float readBatteryVoltage() {
  float batV;

  if (rsm4x4) {  //12bit adc
    batV = ((float)analogRead(VBAT_PIN) / 4095) * 3 * 2 * batVFactor;
  } else {  //10bit adc
    batV = ((float)analogRead(VBAT_PIN) / 1024) * 3 * 2 * batVFactor;
  }

  return batV;
}

float readThermistorTemp() {
  int adcValue = analogRead(REF_THERM);

  float voltage;

  // Convert ADC value to voltage
  if (rsm4x4) {
    voltage = adcValue * (3.0f / 4095);  // 3.0V reference, 12-bit ADC
  } else {
    voltage = adcValue * (3.0f / 1023);  //10bit adc
  }

  // Convert voltage to thermistor resistance
  float resistance = (3.0f / voltage - 1) * THERMISTOR_R25;

  // Convert resistance to temperature using the Beta equation
  // Note: The Beta equation is T = 1 / ( (1 / T0) + (1 / B) * ln(R/R0) ) - 273.15
  // Adjust for correct temperature calculation

  // logf (not log): single precision keeps the double-precision libm out of the
  // flash-tight F100 build; the Beta-equation result is unchanged at sensor accuracy.
  float temperatureK = 1.0f / (1.0f / (25.0f + 273.15f) + (1.0f / THERMISTOR_B) * logf(THERMISTOR_R25 / resistance));
  float temperatureC = temperatureK - 273.15f;

  return temperatureC;
}

float readRadioTemp() {  // Si4032 internal temperature ADC per the datasheet (approach inspired by RS41ng, no code reused)
  static float temperature = 200;   // not measured yet, see readAvgIntTemp()
#ifdef RSM4x4
  if (soundingOnAir) return temperature;                // it would have to wait for the end of the frame
#endif
  // Configure ADC for temperature sensor and internal reference
  writeRegister(0x0F, 0b00000000);  // ADCSEL = 0 (temperature sensor), ADCREF = 0 (internal ref)
  writeRegister(0x12, 0b00100000);  // TSRANGE = -64°C to +64°C, slope 8mV/°C, offset enabled

  // Trigger ADC reading
  writeRegister(0x0F, 0b10000000);  // ADCSTART = 1

  // Read the raw ADC value (wait for conversion if needed)
  uint8_t raw_value = readRegister(0x11);

  // Convert raw ADC value to temperature in degrees Celsius
  temperature = -64.0f + (raw_value * 0.5f);

  return temperature;  // Temperature in degrees Celsius
}

// Wait for a UBX ACK/NAK. When ackCls != 0 the ACK must reference that exact
// message (its class/id sit at bytes 6-7 of the ACK-ACK/ACK-NAK payload), so a
// stray ACK for a different message is not mistaken for success.
//   returns  1 = ACK-ACK (accepted), 0 = ACK-NAK (rejected), -1 = timeout / none
int8_t ackWaitFor(uint8_t ackCls, uint8_t ackId, uint16_t timeoutMs)
{
  uint8_t buf[10];
  uint8_t idx = 0;
  unsigned long start = millis();

  while (millis() - start < timeoutMs) {
    while (gpsSerial.available()) {
      uint8_t b = gpsSerial.read();

      if (idx == 0 && b != 0xB5) continue;          // sync char 1
      if (idx == 1 && b != 0x62) { idx = 0; continue; }  // sync char 2

      buf[idx++] = b;

      if (idx == 10) {                              // ACK/NAK packets are 10 bytes
        if (buf[2] == 0x05 && (buf[3] == 0x00 || buf[3] == 0x01)) {
          bool matches = (ackCls == 0) || (buf[6] == ackCls && buf[7] == ackId);
          if (matches) return (buf[3] == 0x01) ? 1 : 0;   // ACK-ACK : ACK-NAK
        }
        idx = 0;                                    // not our ACK - keep scanning
      }
    }
    yield();
  }
  return -1;                                        // timed out
}

// Backward-compatible helper (matches any ACK).
bool ackWait(uint16_t timeoutMs = 100) { return ackWaitFor(0, 0, timeoutMs) == 1; }

// key = the CFG-VALSET config key (M10), or 0 when not applicable. Since every
// M10 config message is a CFG-VALSET (cls 0x06 / id 0x8A), the key is what tells
// you which specific setting the receiver rejected.
void gpsCfgWarn(uint8_t cls, uint8_t id, uint32_t key) {
  gpsCfgNakCount++;
  if (xdataPortMode == 1) {
    xdataSerial.print(F("[warn]: GPS config not ACKed - cls=0x"));
    xdataSerial.print(cls, HEX); xdataSerial.print(F(" id=0x")); xdataSerial.print(id, HEX);
    if (key) { xdataSerial.print(F(" key=0x")); xdataSerial.print(key, HEX); }
    xdataSerial.println();
  }
}

// Extract the CFG-VALSET config key from a UBX payload, or 0 if it is not one.
uint32_t ubxValsetKey(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  if (cls == 0x06 && id == 0x8A && len >= 8)
    return (uint32_t)payload[4] | ((uint32_t)payload[5] << 8) |
           ((uint32_t)payload[6] << 16) | ((uint32_t)payload[7] << 24);
  return 0;
}

// Send a pre-built UBX frame (header + payload + checksum already in Buffer) and
// validate the receiver's ACK, retrying a couple of times. All these frames are
// CFG (class 0x06) messages, which the GPS always acknowledges.
void sendUblox(int Size, uint8_t* Buffer) {
  uint8_t cls = Buffer[2], id = Buffer[3];
  uint32_t key = (Size >= 8) ? ubxValsetKey(cls, id, Buffer + 6, Size - 8) : 0;
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    gpsSerial.write(Buffer, Size);
    int8_t r = ackWaitFor(cls, id, 120);   // ACKs normally arrive <50 ms; keep worst-case blocking low
    if (r == 1) return;                 // accepted
    if (attempt == 2) { gpsCfgWarn(cls, id, key); return; }
    delay(20);
  }
}

// ---------------------------------------------------------------------------
// Native UBX config helpers (v68). Build a UBX frame with a runtime-computed
// Fletcher checksum, so new config messages never need a hand-typed checksum.
// On the M10 (RSM4x4) a CFG message is followed by an ACK wait; polls are not.
// ---------------------------------------------------------------------------
void writeUbxFrame(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len) {
  uint8_t ckA = 0, ckB = 0;
  #define _UBX_CK(b) do { ckA += (uint8_t)(b); ckB += ckA; } while (0)
  _UBX_CK(cls); _UBX_CK(id); _UBX_CK(len & 0xFF); _UBX_CK(len >> 8);
  for (uint16_t i = 0; i < len; i++) _UBX_CK(payload[i]);
  #undef _UBX_CK

  gpsSerial.write((uint8_t)0xB5); gpsSerial.write((uint8_t)0x62);
  gpsSerial.write(cls); gpsSerial.write(id);
  gpsSerial.write((uint8_t)(len & 0xFF)); gpsSerial.write((uint8_t)(len >> 8));
  for (uint16_t i = 0; i < len; i++) gpsSerial.write(payload[i]);
  gpsSerial.write(ckA); gpsSerial.write(ckB);
}

// Build + send a UBX frame. When expectAck, validate the ACK and retry a couple
// of times, logging a warning if the receiver never acknowledges it (which is
// exactly what happens if a config key/id is wrong - so a bad key is caught at
// runtime instead of silently doing nothing). Polls pass expectAck = false; the
// receiver's reply to a poll is a data message read by the parser, not an ACK.
void sendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t len, bool expectAck) {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    writeUbxFrame(cls, id, payload, len);
    if (!expectAck) return;
    int8_t r = ackWaitFor(cls, id, 120);   // ACKs normally arrive <50 ms; keep worst-case blocking low
    if (r == 1) return;                 // accepted
    if (attempt == 2) { gpsCfgWarn(cls, id, ubxValsetKey(cls, id, payload, len)); return; }
    delay(20);
  }
}

// Poll a UBX message (zero-length request); the receiver replies with the
// current message, which the parser then decodes in gpsHandler().
void sendUbxPoll(uint8_t cls, uint8_t id) {
  sendUbx(cls, id, nullptr, 0, false);
}

#ifdef RSM4x4
// M10 UBX-CFG-VALSET (key/value into the RAM layer) helpers.
void m10ValSet(uint32_t key, const uint8_t* val, uint8_t valLen) {
  uint8_t p[16];
  p[0] = 0x00; p[1] = 0x01; p[2] = 0x00; p[3] = 0x00;   // version, layer=RAM, reserved
  p[4] = key & 0xFF; p[5] = (key >> 8) & 0xFF; p[6] = (key >> 16) & 0xFF; p[7] = (key >> 24) & 0xFF;
  for (uint8_t i = 0; i < valLen && i < 8; i++) p[8 + i] = val[i];
  sendUbx(0x06, 0x8A, p, 8 + valLen, true);
}
void m10ValSetU1(uint32_t key, uint8_t v)  { m10ValSet(key, &v, 1); }
void m10ValSetI1(uint32_t key, int8_t v)   { uint8_t b = (uint8_t)v; m10ValSet(key, &b, 1); }
void m10ValSetU2(uint32_t key, uint16_t v) { uint8_t b[2] = { (uint8_t)(v & 0xFF), (uint8_t)(v >> 8) }; m10ValSet(key, b, 2); }
void m10ValSetU4(uint32_t key, uint32_t v) { uint8_t b[4] = { (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) }; m10ValSet(key, b, 4); }

// Secondary-GNSS mode (gpsSecondaryGnss) decoders. 0 = BeiDou B1C + GLONASS, 1 = BeiDou
// B1I only, 2 = GLONASS only.
static inline bool gpsUseBeidou()  { return gpsSecondaryGnss != 2; }  // BeiDou on in modes 0,1
static inline bool gpsUseGlonass() { return gpsSecondaryGnss != 1; }  // GLONASS on in modes 0,2
static inline bool gpsBeidouB1c()  { return gpsSecondaryGnss == 0; }  // B1C signal only when paired with GLONASS

// Signature of the constellation/signal config last applied (-1 = unknown, forces a
// resend). m10ResetConstellationCache() invalidates it after a GPS power-up / reset.
static int s_conSig = -1;
void m10ResetConstellationCache() { s_conSig = -1; }

// Apply the constellation + BeiDou-signal set in ONE atomic CFG-VALSET. This matters:
//  - the M10 validates the whole GNSS configuration together, so a valid combination
//    (e.g. GPS + Galileo + BeiDou B1C + GLONASS + SBAS) is accepted as a set, whereas
//    enabling the same keys one at a time passes through an invalid intermediate state
//    (BeiDou on its default B1I signal WHILE GLONASS is on - which the single-band
//    receiver refuses) and made the GLONASS enable NAK;
//  - it resets the GNSS subsystem only ONCE, not once per key.
// BeiDou's signal (B1C 0x1031000f, shares the 1575.42 MHz L1 centre so it can pair with
// GLONASS; vs B1I 0x1031000d at 1561 MHz, more interference-resilient but no GLONASS) is
// set in the same message so BeiDou never comes up on the wrong signal. Cached so it is
// only re-sent when the config actually changes (a resend would reset the receiver).
void m10SetConstellations(bool gps, bool glo, bool gal, bool bds, bool qzss, bool sbas, bool bdsB1c) {
  int sig = gps | (glo << 1) | (gal << 2) | (bds << 3) | (qzss << 4) | (sbas << 5) | (bdsB1c << 6);
  if (sig == s_conSig) return;                       // already applied - do not reset the receiver again

  uint8_t p[64];
  uint8_t n = 0;
  p[n++] = 0x00; p[n++] = 0x01; p[n++] = 0x00; p[n++] = 0x00;   // version, layer = RAM, reserved
  auto addKey = [&](uint32_t key, uint8_t val) {
    p[n++] = key & 0xFF; p[n++] = (key >> 8) & 0xFF; p[n++] = (key >> 16) & 0xFF; p[n++] = (key >> 24) & 0xFF;
    p[n++] = val;
  };
  addKey(0x1031001FUL, gps  ? 1 : 0);                // CFG-SIGNAL-GPS_ENA
  addKey(0x10310021UL, gal  ? 1 : 0);                // CFG-SIGNAL-GAL_ENA
  addKey(0x10310022UL, bds  ? 1 : 0);                // CFG-SIGNAL-BDS_ENA
  addKey(0x1031000fUL, (bds &&  bdsB1c) ? 1 : 0);    // CFG-SIGNAL-BDS_B1C_ENA (B1C)
  addKey(0x1031000dUL, (bds && !bdsB1c) ? 1 : 0);    // CFG-SIGNAL-BDS_B1_ENA  (B1I)
  addKey(0x10310025UL, glo  ? 1 : 0);                // CFG-SIGNAL-GLO_ENA
  addKey(0x10310024UL, qzss ? 1 : 0);                // CFG-SIGNAL-QZSS_ENA
  addKey(0x10310020UL, sbas ? 1 : 0);                // CFG-SIGNAL-SBAS_ENA

  sendUbx(0x06, 0x8A, p, n, true);                   // CFG-VALSET, ACKed (retried on NAK)
  delay(500);                                        // GNSS-subsystem reset settle (per M10 manual)
  s_conSig = sig;
}

// M10 receiver power mode (CFG-PM). The M10 has two power-save modes - ON/OFF (PSMOO) and
// cyclic tracking (PSMCT) - selected by CFG-PM-OPERATEMODE (0x20D00001: 0 = FULL/continuous,
// 1 = PSMOO, 2 = PSMCT). We use PSMCT for the intelligent tiers' cyclic power save.
//
// HARD CONSTRAINT (u-blox M10 integration manual, "Power save mode"): PSM does NOT support the
// BeiDou B1C signal, and the receiver cannot process SBAS while in PSM (u-blox recommends
// disabling SBAS). If either B1C or SBAS is enabled, the receiver NAKs
// CFG-PM-OPERATEMODE = PSMCT/PSMOO (the "20d00001 not acked" we used to see). The default
// gpsSecondaryGnss = 0 ("BeiDou B1C + GLONASS") enables B1C; only modes 1 (B1I only) and
// 2 (GLONASS only) are PSM-legal. See m10CyclicTrackingUsable(): we NEVER send PSMCT unless
// the live signal set is PSM-legal, so a mismatched config falls back to continuous instead
// of a rejected command. The Firmware Builder interlocks these so a normal build can't reach
// the bad state; this runtime check keeps a hand-edited CONFIG.h safe too.
int8_t s_pmMode = -1;                            // cache: -1 unknown, 0 FULL, 2 PSMCT
void m10ResetPmCache() { s_pmMode = -1; }

// True only when cyclic tracking is both requested AND compatible with the configured signals
// (no BeiDou B1C, no SBAS). Any incompatible config reads as "off" here - fail safe.
static inline bool m10CyclicTrackingUsable() {
  return m10CyclicTracking && !gpsBeidouB1c() && !gpsSbasEnable;
}

void m10SetContinuous() {
  if (s_pmMode == 0) return;                     // already continuous - don't re-send
  m10ValSetU1(0x20D00001UL, 0);                  // CFG-PM-OPERATEMODE = FULL
  s_pmMode = 0;
}

// Enter cyclic tracking. onTimeSec = CFG-PM-ONTIME, the time held in full tracking each cycle.
// Caller MUST have checked m10CyclicTrackingUsable() first (B1C/SBAS off), or the M10 NAKs it.
void m10SetPsmct(uint16_t onTimeSec) {
  if (s_pmMode == 2) return;                     // already in cyclic tracking
  if (onTimeSec < 1) onTimeSec = 1;
  m10ValSetU2(0x30D00005UL, onTimeSec);          // CFG-PM-ONTIME (s)
  m10ValSetU1(0x20D00001UL, 2);                  // CFG-PM-OPERATEMODE = PSMCT
  s_pmMode = 2;
}
#endif

// u-blox 6 legacy CFG-MSG: set the output rate of one message on the current port.
void m6CfgMsgRate(uint8_t cls, uint8_t id, uint8_t rate) {
  uint8_t p[3] = { cls, id, rate };
  sendUbx(0x06, 0x01, p, 3, true);   // CFG-MSG is ACKed
}

// Map gpsTrackingProfile -> (minimum elevation deg, minimum C/N0 dBHz).
// Higher sensitivity keeps weaker/lower satellites (better fix availability
// and geometry, a little more power). Verify exact effect on your hardware.
void gpsTrackingProfileValues(int8_t &minElevDeg, uint8_t &minCno) {
  switch (gpsTrackingProfile) {
    case 0:  minElevDeg = 0;  minCno = 6;  break;   // max sensitivity - fight for every sat
    case 2:  minElevDeg = 8;  minCno = 30; break;   // ultra power saving
    case 1:
    default: minElevDeg = 4;  minCno = 20; break;   // balanced (default)
  }
}

// Configure the receiver for the native UBX data path: dynamic model, disable
// NMEA, enable the UBX nav + jamming messages we parse, set the update rate and
// apply the tracking profile. Called from initGPS().
//
// NOTE: the register keys / message IDs below follow the u-blox interface
// manuals (M10 config-key DB and u-blox 6 receiver-description). If a unit
// behaves oddly, verify these against the manual for that exact module.
void gpsConfigureUbx() {
  const uint16_t measMs = 1000 / (gpsUpdateRateHz == 0 ? 1 : gpsUpdateRateHz);
  int8_t  minElevDeg; uint8_t minCno;
  gpsTrackingProfileValues(minElevDeg, minCno);

  if (rsm4x4) {
#ifdef RSM4x4
    // Dynamic model (configurable; default 6 = Airborne <1g)
    if (ubloxGpsAirborneMode) m10ValSetU1(0x20110021UL, gpsDynamicModel);  // CFG-NAVSPG-DYNMODEL

    // Output protocols: UBX on, NMEA off (UART1)
    m10ValSetU1(0x10740001UL, 1);   // CFG-UART1OUTPROT-UBX  = 1
    m10ValSetU1(0x10740002UL, 0);   // CFG-UART1OUTPROT-NMEA = 0

    // Enable the NAV-PVT solution stream. MON-RF (the 0..255 CW jam indicator) and
    // NAV-STATUS (spoofing) are POLLED each cycle in gpsHandler().
    m10ValSetU1(0x20910007UL, 1);     // CFG-MSGOUT-UBX_NAV_PVT_UART1 = 1

    // Solution / measurement rate
    m10ValSetU2(0x30210001UL, measMs);  // CFG-RATE-MEAS (ms)
    m10ValSetU2(0x30210002UL, 1);       // CFG-RATE-NAV  (cycles) = 1

    // Tracking profile: elevation + C/N0 masks. Both keys are the ones the
    // legacy (flight-tested) config already used, so they are known-valid on
    // this module: 0x..A4 = INFIL_MINELEV, 0x..A3 = INFIL_MINCNO.
    m10ValSetI1(0x201100A4UL, minElevDeg);  // CFG-NAVSPG-INFIL_MINELEV (deg)
    m10ValSetU1(0x201100A3UL, minCno);      // CFG-NAVSPG-INFIL_MINCNO  (dBHz)

    // SBAS is enabled as part of the atomic constellation set (m10SetConstellations),
    // called from initGPS and the intelligent GPS management.

    // AssistNow Autonomous: on-board orbit prediction -> faster re-acquisition
    if (gpsAssistNowAutonomous)
      m10ValSetU1(0x10230001UL, 1);   // CFG-ANA-USE_ANA = 1 (verified against M10 SPG 5.30 config DB)

    // NOTE: the old ubxCfgValSet_maxSvs64 message was dropped - its key was
    // 0x20110021 (that is DYNMODEL, not a max-SV limit) and its hardcoded
    // checksum was wrong, so the M10 always NAKed it and it never did anything.
    // The M10 has no artificial SV cap by default, so nothing is needed here.
#endif
  }
  else if (rsm4x2) {
    // Dynamic model / masks (default airborne 6 applied by initGPS via CFG-NAV5)

    // Disable NMEA output (set every standard NMEA message rate to 0)
    m6CfgMsgRate(0xF0, 0x00, 0);   // GGA
    m6CfgMsgRate(0xF0, 0x01, 0);   // GLL
    m6CfgMsgRate(0xF0, 0x02, 0);   // GSA
    m6CfgMsgRate(0xF0, 0x03, 0);   // GSV
    m6CfgMsgRate(0xF0, 0x04, 0);   // RMC
    m6CfgMsgRate(0xF0, 0x05, 0);   // VTG

    // Enable the UBX nav messages we parse
    m6CfgMsgRate(0x01, 0x02, 1);   // NAV-POSLLH  (position + altitude)
    m6CfgMsgRate(0x01, 0x12, 1);   // NAV-VELNED  (velocity, incl. velD)
    m6CfgMsgRate(0x01, 0x06, 1);   // NAV-SOL     (fix, numSV, pDOP)
    m6CfgMsgRate(0x01, 0x21, 1);   // NAV-TIMEUTC (UTC time)

    // Solution / measurement rate: CFG-RATE (measMs, navRate=1, timeRef=GPS)
    uint8_t rate[6] = { (uint8_t)(measMs & 0xFF), (uint8_t)(measMs >> 8), 0x01, 0x00, 0x01, 0x00 };
    sendUbx(0x06, 0x08, rate, 6, true);

    // Dynamic model + minimum elevation via CFG-NAV5 (mask selects the fields).
    uint8_t nav5[36] = {0};
    uint16_t nav5mask = 0x0002;          // minElev
    nav5[12] = (uint8_t)minElevDeg;      // minElev (deg)
    if (ubloxGpsAirborneMode) {
      nav5mask |= 0x0001;                // dynModel
      nav5[2]   = gpsDynamicModel;
    }
    nav5[0] = nav5mask & 0xFF; nav5[1] = nav5mask >> 8;
    sendUbx(0x06, 0x24, nav5, 36, true);

    // SBAS augmentation (EGNOS/WAAS/MSAS)
    if (gpsSbasEnable) {
      uint8_t sbas[8] = { 0x01, 0x03, 0x03, 0x00, 0, 0, 0, 0 };  // mode=on, usage=range+diff, 3 SBAS
      sendUbx(0x06, 0x16, sbas, 8, true);   // CFG-SBAS
    }
    // (AssistNow Autonomous on u-blox 6 needs CFG-NAVX5; applied on the M10 path only.)
  }
}

// True once enough time has elapsed since the last GPS power-mode/tier change.
// Debounces the adaptive switching so a satellite count wobbling around a
// boundary can't fire a burst of UBX reconfigurations (wastes power/time).
bool gpsPowerChangeDue() {
  if (!gpsPowerModeInitialized) return true;                 // first decision applies at once
  return (millis() - lastPowerSaveChange) >= gpsPowerSaveDebounce;
}
void gpsPowerModeApplied() {
  lastPowerSaveChange = millis();
  gpsPowerModeInitialized = true;
}

#ifdef RSM4x4
// Desired M10 intelligent tier from the satellite count. Tiers: 1 = weak (<=10,
// continuous), 2 = moderate (11-15), 3 = strong (>=16, cyclic power-save).
//
// The response is deliberately asymmetric. A weakening fix downgrades at once, on
// the nominal boundaries with no hysteresis, so the receiver returns to a harder-
// tracking tier the moment it needs to (e.g. at 10 sats it drops straight back to
// tier 1 / continuous). A strengthening fix climbs lazily - only once the count is
// clear of the boundary by the hysteresis margin - so a count wobbling just above a
// threshold cannot keep flipping up into power-save.
uint8_t m10DesiredTier() {
  uint8_t cur = currentM10IntelligentMode;
  const uint8_t H = 1;                                       // upgrade hysteresis (1 sat past the line)
  uint8_t nominal = (gpsSats <= 10) ? 1 : (gpsSats <= 15 ? 2 : 3);
  if (cur < 1 || cur > 3) return nominal;                    // no valid tier yet
  if (nominal < cur) return nominal;                         // fix weakened -> downgrade now (strict)
  if (cur == 1 && gpsSats >= 11 + H) return (gpsSats >= 16 + H) ? 3 : 2;  // rising, past hysteresis
  if (cur == 2 && gpsSats >= 16 + H) return 3;
  return cur;                                                // hold
}

// Apply the constellation + power configuration for an M10 tier. Tiers: 1 weak,
// 2 moderate, 3 strong. Constellation optimization sheds GNSS for power once the
// fix is strong enough; aggressive mode sheds sooner and more. Higher tiers also
// move to cyclic PSM. GPS + SBAS always stay on; the secondary GNSS (BeiDou and/or
// GLONASS) follows gpsSecondaryGnss.
void applyM10Tier(uint8_t tier) {
  bool secOn = true, galOn = true;   // secondary GNSS (BeiDou/GLONASS) and Galileo
  if (m10ConstellationOptimization) {
    if (m10AggressiveOpt) {
      // Aggressive: drop Galileo AND the secondary GNSS from a moderate fix up
      // (tier >= 2), leaving GPS + SBAS at strong fixes. Kept deliberately eager.
      secOn = (tier < 2);
      galOn = (tier < 2);
    } else {
      // Balanced: only drop Galileo at a strong fix; keep the secondary GNSS
      // (BeiDou/GLONASS), GPS and SBAS. Gentle, modest saving.
      galOn = (tier < 3);
    }
  }
  bool bdsOn = gpsUseBeidou()  && secOn;
  bool gloOn = gpsUseGlonass() && secOn;
  m10SetConstellations(true, gloOn, galOn, bdsOn, gpsQzssEnable, gpsSbasEnable, gpsBeidouB1c());

  // Power mode. Cyclic tracking (PSMCT) needs a PSM-legal signal set (no B1C, no SBAS - see
  // m10CyclicTrackingUsable), so an incompatible config just stays continuous. Weak fixes
  // (tier 1) always stay continuous for fastest acquisition; aggressive optimization enters
  // PSMCT one tier earlier (from tier 2), balanced only at the strong-fix tier (3).
  bool wantPsmct = m10CyclicTrackingUsable() &&
                   (tier >= 3 || (tier == 2 && m10AggressiveOpt));
  if (wantPsmct) m10SetPsmct(m10CyclicPeriodSec);
  else           m10SetContinuous();
  currentM10IntelligentMode = tier;
}
#endif

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void GPSManagement() {
  if(gpsOperationMode == 0) { // GPS disabled
    shutdownGPS();
  }
  else if(gpsOperationMode == 1) {
    startGPS();

    if (currentGPSPowerMode != 1) {
      if(rsm4x4) {
#ifdef RSM4x4
        m10SetContinuous();
        m10SetConstellations(true, gpsUseGlonass(), true, gpsUseBeidou(), gpsQzssEnable, gpsSbasEnable, gpsBeidouB1c());
#endif
      }
      else if(rsm4x2) {
        sendUblox(sizeof(ubxCfgNav5_maxPerformance), ubxCfgNav5_maxPerformance);
      }
      currentGPSPowerMode = 1;
    }
  }
  else if (gpsOperationMode == 2) {   // NFW Intelligent GNSS Algorithms (both boards)
    startGPS();

    if (rsm4x4) {
#ifdef RSM4x4
      // M10: full intelligent management - adaptive constellation + power tiers,
      // debounced + hysteresis (see m10DesiredTier / applyM10Tier).
      uint8_t desired = m10DesiredTier();
      if (desired != currentM10IntelligentMode) {
        // A downgrade (weakening fix) is applied immediately; only upgrades into a
        // lighter-tracking tier wait out the debounce, so we never sit in power-save
        // while the fix degrades.
        bool downgrade = desired < currentM10IntelligentMode;
        if (downgrade || gpsPowerChangeDue()) {
          applyM10Tier(desired);
          gpsPowerModeApplied();
        }
      }
#endif
    }
    else if (rsm4x2) {
      // G6010: the only power lever this chip has is the power-save nav mode. Run
      // max performance while satellites are scarce (fight for the fix), and power-
      // save once there is a comfortable margin above 9 sats. Debounced + 2-sat
      // hysteresis so it can't flip every cycle. currentGPSPowerMode: 1 = max, 2 = save.
      const uint8_t H = 2, THR = 9;
      uint8_t desired = currentGPSPowerMode;
      if (currentGPSPowerMode == 0)        desired = (gpsSats < THR) ? 1 : 2;  // first decision
      else if (gpsSats <= THR - H)         desired = 1;                        // scarce -> max perf
      else if (gpsSats >= THR + H)         desired = 2;                        // plenty -> power save

      if (desired != currentGPSPowerMode && gpsPowerChangeDue()) {
        if (desired == 1) sendUblox(sizeof(ubxCfgNav5_maxPerformance), ubxCfgNav5_maxPerformance);
        else              sendUblox(sizeof(ubxCfgNav5_powerSave),      ubxCfgNav5_powerSave);
        currentGPSPowerMode = desired;
        gpsPowerModeApplied();
      }
    }
  }
  else {
    gpsOperationMode = 1;   // unknown mode -> safe max performance
  }
}


// oif411

// Pump efficiency correction against pressure [hPa] for the SPC ECC-6A with 3.0 cm3 of cathode
// solution: Komhyr 1986, recommended by WMO/ASOPOS 2.0 (values: Vaisala M211486EN).
static const float OIF411_CEF_P[]  = {2.0f,   3.0f,   5.0f,  10.0f,  20.0f,  30.0f,  50.0f, 100.0f, 200.0f, 300.0f, 500.0f, 1000.0f};
static const float OIF411_CEF_V[]  = {1.171f, 1.131f, 1.092f, 1.055f, 1.032f, 1.022f, 1.015f, 1.011f, 1.008f, 1.006f, 1.004f, 1.000f};
static const uint8_t OIF411_CEF_N  = 12;

float ozoneCef(float p_hPa) {
  if (p_hPa <= OIF411_CEF_P[0])             return OIF411_CEF_V[0];
  if (p_hPa >= OIF411_CEF_P[OIF411_CEF_N-1]) return OIF411_CEF_V[OIF411_CEF_N-1];
  for (uint8_t i = 1; i < OIF411_CEF_N; i++) {
    if (p_hPa <= OIF411_CEF_P[i]) {
      float t = (p_hPa - OIF411_CEF_P[i-1]) / (OIF411_CEF_P[i] - OIF411_CEF_P[i-1]);
      return OIF411_CEF_V[i-1] + t * (OIF411_CEF_V[i] - OIF411_CEF_V[i-1]);
    }
  }
  return 1.0f;
}

float ozoneIbg(float p_hPa) {
  const float A0 =  0.00122504f;
  const float A1 =  0.0001241115f;
  const float A2 = -2.687066e-8f;
  float P0 = (ozone_P0 > 0) ? ozone_P0 : 1013.25f;
  float num = A0 + A1*p_hPa  + A2*p_hPa*p_hPa;
  float den = A0 + A1*P0     + A2*P0*P0;
  return (den > 0) ? (num / den) * ozoneBackgroundCurrent : ozoneBackgroundCurrent;
}

void ozoneComputeValues() {
  float p_hPa = (pressureValue > 0) ? pressureValue : 1013.25f;
  float Tp_K  = xdataOzonePumpTemperature + 273.15f;
  float I_eff = xdataOzoneCurrent - ozoneIbg(p_hPa);
  if (I_eff < 0) I_eff = 0;
  float cef = ozoneCef(p_hPa);
  xdataOzonePartialPressure = 4.3087e-4f * I_eff * Tp_K * ozonePumpTime * cef;
  xdataOzonePpb = (p_hPa > 0) ? (xdataOzonePartialPressure * 10000.0f / p_hPa) : 0;
}

static uint16_t parseHex(const char* s, uint8_t len) {
  uint16_t v = 0;
  for (uint8_t i = 0; i < len; i++) {
    char c = s[i];
    uint8_t d = (c >= '0' && c <= '9') ? c-'0' : (c >= 'A' && c <= 'F') ? c-'A'+10 : (c >= 'a' && c <= 'f') ? c-'a'+10 : 0;
    v = (v << 4) | d;
  }
  return v;
}
static uint32_t parseHex32(const char* s, uint8_t len) {
  uint32_t v = 0;
  for (uint8_t i = 0; i < len; i++) {
    char c = s[i];
    uint8_t d = (c >= '0' && c <= '9') ? c-'0' : (c >= 'A' && c <= 'F') ? c-'A'+10 : (c >= 'a' && c <= 'f') ? c-'a'+10 : 0;
    v = (v << 4) | d;
  }
  return v;
}

// data points directly to the content after "xdata=" (already stripped)
void ozoneParseFrame(const char* data) {
  uint8_t dlen = strlen(data);
  if (dlen < 4) return;
  // The frames have no checksum: anything but digits and letters A-F means a damaged one. Only the
  // serial number, characters 4 to 11 of the longer frame, may have others.
  for (uint8_t i = 0; i < dlen; i++) {
    const char c = data[i];
    const bool number = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f');
    if (!number && !(dlen == 21 && (i == 20 || (i >= 4 && i < 12 && c > ' ' && c < 0x7F && c != '|')))) return;
  }
  if (data[0] != '0' || data[1] != '5') return;

  xdataInstrumentType   = 5;
  xdataInstrumentNumber = (int)parseHex(data + 2, 2);
  ozoneLastFrameMs      = millis();
  ozoneConnectionError  = false;

  if (dlen == 20) {
    // frame: [type2][num2][pumpT4][I5][batV2][pumpI3][extV2]
    ozoneFrameTotal++;
    uint16_t rawT = parseHex(data + 4, 4);
    float pumpT = (rawT & 0x8000) ? -(float)(rawT & 0x7FFF) * 0.01f
                                  :  (float)(rawT)          * 0.01f;
    if (pumpT < -100 || pumpT > 100) return;   // damaged
    xdataOzonePumpTemperature = pumpT;
    xdataOzoneCurrent         = (float)parseHex32(data + 8, 5) * 0.0001f;
    xdataOzoneBatteryVoltage  = (float)parseHex(data + 13, 2) * 0.1f;
    xdataOzonePumpCurrent     = (float)parseHex(data + 15, 3);
    xdataOzoneExtVoltage      = (float)parseHex(data + 18, 2) * 0.1f;
    ozoneComputeValues();
  } else if (dlen == 21 && data[20] == 'I') {
    // ID frame: [type2][num2][serial8][diag4][swver4][I]
    ozoneFrameTotal++;
    memcpy(xdataOzoneSerial, data + 4, 8);
    xdataOzoneSerial[8] = '\0';
    xdataOzoneDiagnostics = parseHex(data + 12, 4);
    xdataOzoneFwVersion   = (uint8_t)parseHex(data + 16, 4);
  }
}

// State-machine approach: scan stream for "xdata=", then collect until CR/LF.
// This re-syncs on every frame prefix and is robust against leading garbage.
void ozoneHandler() {
  if (xdataPortMode != 3) return;
  static char    lineBuf[96];
  static uint8_t lineLen = 0;
  static unsigned long lastByteMs = 0;

  unsigned long _ozStart = millis();
  do {
  while (xdataSerial.available()) {
    char c = xdataSerial.read();
    ozoneRxByteTotal++;

    // Bytes lost to RX-buffer overflow leave a stale partial line behind;
    // a long pause between bytes means a new frame, not a continuation.
    if (lineLen > 0 && (millis() - lastByteMs) > 500UL) lineLen = 0;
    lastByteMs = millis();

    if (c == '\r' || c == '\n') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        lineLen = 0;   // now, because a long command reads the next lines itself
        // Take the LAST "xdata=" in the line: if a clipped frame got merged
        // with a complete one, the payload after the last header is intact.
        const char* x = NULL;
        for (const char* p = strstr(lineBuf, "xdata="); p != NULL; p = strstr(p + 1, "xdata=")) x = p;
        if (x != NULL) {
          x += 6;  // skip "xdata=" header, payload starts after '='
          strncpy(ozoneDbgRaw, x, sizeof(ozoneDbgRaw) - 1);
          ozoneDbgRaw[sizeof(ozoneDbgRaw) - 1] = '\0';
          ozoneDbgLen = (uint8_t)strlen(x);
          ozoneParseFrame(x);
        } else if (strstr(lineBuf, "CMD:") != NULL) {
          // GCS command interleaved with OIF411 data on the shared RX stream.
          runXdataCommand(lineBuf);
        }
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;  // line overflow without terminator - discard
    }
  }
  yield();
  } while (millis() - _ozStart < 1150);

  if (ozoneLastFrameMs > 0 && (millis() - ozoneLastFrameMs) > 3000UL) {
    ozoneConnectionError = true;
  }
}

static void flightLog(const __FlashStringHelper* event) {
  if (xdataPortMode != 1) return;
  xdataSerial.print(F("[flt]: "));
  xdataSerial.println(event);
}

// ---- GPS interference ---------------------------------------------------------------------------
// A jammed receiver has no fix. A deceived one (spoofing) reports a valid fix somewhere else, as a rule
// at the altitude of the ground. Taken for true, that would end the flight in mid-air.

struct GpsPlace {
  int      altitude, lat, lon;             // m, 0.001 degrees
  uint32_t time;                           // millis()

  // Rough distance in 0.001 degrees of latitude = 111 m
  int distance(const GpsPlace& from) const {
    int east = abs(lon - from.lon);
    if (east > 180000) east = 360000 - east;
    const int x = (lat / 100) * (lat / 100);
    return abs(lat - from.lat) + east * (64 * (3240000 - 4 * x) / (3240000 + x)) / 64;   // cos(lat), 1 % off
  }
  // Can the wind have taken the sonde from there to here? 20 km and 200 m/s: real ones drift by up to 70 m/s,
  // and millis() is up to a quarter slow
  bool driftedFrom(const GpsPlace& from) const {
    return distance(from) < 180 + (int)(time - from.time) / 555;
  }
};

// Can a sonde climb by so much in this time? In doubt yes: 3 km, and 50 m/s up or 250 m/s down. Real ones
// fell by 1.2 km in 10 s, 6.6 km in a minute and 21 km in 5 minutes after the burst.
static bool canClimb(int up, uint32_t ms) {
  const int t = (int)ms / 1000;
  return up < 3000 + 50 * t && -up < 3000 + 250 * t;
}

// Has a track moved by 1 km the way a sonde does: up, or down by at least 4 m/s?
static bool flies(int up) {
  return up > 1000 || (up < -1000 && gps.verticalVelocity < -4.0f);
}

// Does an altitude agree with the measured pressure? Only roughly, as the weather is not known.
static bool fitsPressure(int altitude) {
  return !pressureMeasured() || abs(altitude - (int)(7000.0f * logf(1013.25f / pressureValue))) < 1000 + abs(altitude) / 5;
}

// A fix from the last 10 s that can be true
static bool gpsUsable() {
  return !gpsDeceived && gpsTrustedTime != 0 && millis() - gpsTrustedTime < 10000UL;
}

// Looks at each fix once. A false track begins with a step that no sonde can make. It ends with a step back
// to where the sonde can be by then, or when it turns out that the track before the step was the false one.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
static void checkGps() {
  static GpsPlace trusted, last, step;     // the last fix that can be true, the last one of all, the first one after a step
  static bool     stepBack;                // that step can have led back to the truth
  static int      trackAtStep;             // m, where the sonde itself was then
  static bool     trackMoved;              // it has climbed or fallen since
  static bool     parted;                  // and not by as much as the GPS says
  static int      origin;                  // m, where the trusted track began, without a gap since
  static bool     proven;                  // it has moved from there like a sonde
  const GpsPlace  now = { (int)gps.altitude.meters(), (int)(gps.location.lat() * 1000.0f), (int)(gps.location.lng() * 1000.0f), gps.altitude.updateTime() };
  if (now.time == last.time || !gps.gnssFixOK || gps.fixType != 3 || gps.satellites.value() < 4) return;

  const bool fits = gpsTrustedTime == 0 ? fitsPressure(now.altitude)
                                        : canClimb(now.altitude - trackAltitude, now.time - trackTime) && now.driftedFrom(trusted);
  if (!gpsDeceived) {
    gpsDeceived = !fits;
    if (gpsDeceived) flightLog(F("GPS: false position"));
    step        = now;
    stepBack    = trackMoved = parted = false;
    trackAtStep = trackAltitude;
  } else {
    if (!canClimb(now.altitude - last.altitude, now.time - last.time) || !now.driftedFrom(last)) {
      step        = now;
      stepBack    = fits;
      trackAtStep = trackAltitude;
      trackMoved  = parted = false;
    }
    const uint32_t lasted = now.time - step.time;
    const int      up     = now.altitude - step.altitude;
    const bool     close  = fits && abs(now.altitude - trackAltitude) < 1500 && now.distance(trusted) < 180;
    const bool     likely = fitsPressure(now.altitude);
    const int      track  = trackAltitude - trackAtStep;
    trackMoved |= abs(track) > 500;
    parted     |= abs(up - track) > 500 + abs(track) / 16;
    // Climbs where the sonde has been before, or moves after the landing. The true one is higher by now, or falls.
    const bool     again  = proven && (hasLanded || (up > 0 && now.altitude < trackAltitude));
    // Moves like a sonde: along with the pressure, or far while the pressure stands still, as it is the broken one
    // then. Without a pressure the track that has moved first counts more, unless this one falls fast after a burst.
    const bool     moved  = pressureMeasured() ? (abs(up) > 3000 && likely && !parted) || (abs(up) > 5000 && !trackMoved && !again)
                                               : flies(up) && (!proven || gps.verticalVelocity < -12.0f);
    // Without a pressure a place may only seem to fit, so it has to move up or down, or to last.
    // No flight takes three hours more. On the ground the sonde may have been switched on during the interference.
    if (close || moved || (stepBack && (pressureMeasured() || fabsf(gps.verticalVelocity) > 1.0f))
        || lasted > ((beganFlying && !hasLanded && !stepBack) || !likely ? 10800000UL : 600000UL)) {
      gpsDeceived = false;
      // Not back on the first track: that one was false, and so is the pressure calculated from its altitude
      if (pressureMode == 2 && !close && !stepBack) pressureStarted = false;
      flightLog(F("GPS: position trusted again"));
    }
  }
  last = now;
  if (!gpsDeceived) {
    if (gpsTrustedTime == 0 || now.time - trusted.time > 30000UL) {
      origin = now.altitude;
      proven = false;
    }
    proven       |= flies(now.altitude - origin);
    trusted       = now;
    trackAltitude = now.altitude;
    trackTime     = gpsTrustedTime = now.time;
  }
}

// Publish the parser's current values into the gps* globals that telemetry, the
// interface and flight computing read. Split out of gpsHandler() so the scheduler's
// lightweight pre-TX drain path can publish too: during a dense TX schedule the full
// gpsHandler() can be skipped for a long stretch (every moment within 2.5 s of a slot),
// and when only the drain ran, the fresh decoded fix never reached these globals -
// every reading the user sees froze even though the receiver and parser were fine.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void gpsCommitReadings() {
  gpsTime = gps.time.value() / 100;
  gpsHours = gps.time.hour();
  gpsMinutes = gps.time.minute();
  gpsSeconds = gps.time.second();
  gpsLat = gps.location.lat();
  gpsLong = gps.location.lng();
  gpsAltFresh = gps.navUpdated;    // a fresh position solution was committed this cycle
  gps.navUpdated = false;
  gpsAlt = gps.altitude.meters();
  gpsSpeed = gps.speed.mps();
  gpsSpeedKph = gps.speed.kmph();
  gpsSats = gps.satellites.value();
  gpsHdop = gps.hdop.hdop();        // NAV-PVT/NAV-SOL pDOP (see CONFIG note)
#ifdef RSM4x4
  soundingFix = { gps.date.isValid() ? (uint16_t)(gps.date.day() | gps.date.month() << 5 | (gps.date.year() - 2024) << 9) : (uint16_t)0,
                  gps.time.isValid() ? (((gpsHours * 60L + gpsMinutes) * 60 + gpsSeconds) * 1000 + gps.timeNano / 1000000 + 86400000) % 86400000 : -1,
                  gps.location.latE7(), gps.location.lngE7(), gps.location.updateTime(), gps.headingDeg };
#endif

  verticalVelocityCalculationHandler();
  checkGps();
}

// A transmission blocks for seconds, during which the GPS UART fills with a backlog of
// solutions. Read in order, they would be taken for current although they are seconds old:
// wrong clock, position and altitude. Discard them, so the next read gets a current fix.
void gpsDropBacklog() {
  while (gpsSerial.available()) gpsSerial.read();
  gps.resetParse();
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void gpsHandler() {

  GPSManagement();

  if(rsm4x4) {
    gpsStatus = currentM10IntelligentMode;
  }
  else {
    gpsStatus = currentGPSPowerMode;
  }

  // Upper bound on how long we wait for a fresh UBX solution before giving up
  // this cycle. Normally we return far sooner - the instant a solution arrives.
  // Kept tight so a marginal-signal cycle cannot stall long enough to slip a TX slot.
  const uint16_t gpsReadBudgetMs = 800;

  if (gpsOperationMode != 0) {  //if gps disabled then don't unnecesarly try to read it
    // Integrity + diagnostics polls (no CFG-MSGOUT key needed - the receiver answers a
    // zero-length poll, decoded by the parser on the next drain). These do not need a
    // fast rate, so throttle them to ~2 s: it keeps the per-cycle RX burst small (so it
    // does not compete with NAV-PVT or push a TX slot) while still refreshing steadily.
    static unsigned long _lastIntegrity = 0;
    bool pollIntegrity = (millis() - _lastIntegrity > 2000UL);
    if (pollIntegrity) _lastIntegrity = millis();

    if (rsm4x4) {
      // M10: UBX-MON-RF gives the 0..255 CW jam indicator; UBX-NAV-STATUS gives the
      // spoofing state. Both are polled here and answered.
      if (pollIntegrity) {
        if (gpsHardwareJammingMonitor)
          sendUbxPoll(UbxGnss::CLS_MON, UbxGnss::MON_RF);
        if (gpsSpoofingDetection)
          sendUbxPoll(UbxGnss::CLS_NAV, UbxGnss::NAV_STATUS);
      }
    } else {
      // u-blox 6 (G6010): only NAV-TIMEUTC (the legacy time message does not always
      // stream reliably here). This is a single-GPS receiver: no per-constellation
      // NAV-SAT and no spoofing. UBX-MON-HW has a jamming indicator, but on this module
      // it always read 255, so we report no jamming rather than a garbage value.
      sendUbxPoll(UbxGnss::CLS_NAV, UbxGnss::NAV_TIMEUTC);   // time - keep every cycle
    }
    // Event-driven read: drain the UART and stop the moment a fresh position
    // solution is decoded (UBX streams at gpsUpdateRateHz). If none streams in
    // within half the budget, poll the receiver to force an immediate reply.
    unsigned long start = millis();
    bool gotFix = false, polled = false;
    uint16_t rxThisCycle = 0;   // bytes drained this cycle - freeze diagnosis (0 = receiver/UART silent)

    while (millis() - start < gpsReadBudgetMs) {
      while (gpsSerial.available()) {
        rxThisCycle++;
        if (gps.encode((uint8_t)gpsSerial.read())) gotFix = true;  // fresh position solution
      }
      if (gotFix) break;                          // freshest data in hand - return now

      if (!polled && (millis() - start) > (gpsReadBudgetMs / 2)) {
        if (rsm4x4) sendUbxPoll(UbxGnss::CLS_NAV, UbxGnss::NAV_PVT);
        else        sendUbxPoll(UbxGnss::CLS_NAV, UbxGnss::NAV_POSLLH);
        polled = true;
      }
      yield();
    }

    // Per-constellation satellite counts (NAV-SAT, M10 only - u-blox 6 has no such
    // message). It is by far the largest UBX reply (8 + 12*numSvs bytes, ~370 with a
    // full sky). We poll it only *after* the position read is done and then drain it
    // in one continuous pass, so its long reply streams into a quiet, actively-emptied
    // UART buffer with no NAV-PVT competing. Polling it earlier let its tail overrun
    // the UART RX buffer mid-stream, failing the checksum (inflating ubxerrs) and
    // freezing the counts. Throttled so the extra ~100 ms read is only occasional.
    static unsigned long _lastNavSat = 0;
    if (rsm4x4 && millis() - _lastNavSat > 8000UL) {
      _lastNavSat = millis();
      gps.navSatUpdated = false;
      sendUbxPoll(UbxGnss::CLS_NAV, UbxGnss::NAV_SAT);
      unsigned long t = millis();
      while (millis() - t < 450 && !gps.navSatUpdated) {   // ~730 B multi-GNSS frame + poll latency
        while (gpsSerial.available()) { rxThisCycle++; gps.encode((uint8_t)gpsSerial.read()); }
        yield();
      }
    }

    gpsCommitReadings();

    if (xdataPortMode == 1) {
      static unsigned long _lastGpsLog = 0;
      if (millis() - _lastGpsLog >= 30000UL) {
        _lastGpsLog = millis();
        xdataSerial.print(F("[gps]: "));
        xdataPrint(gpsLat, 6); xdataSerial.print(F(","));
        xdataPrint(gpsLong, 6);
        xdataSerial.print(F(" alt=")); xdataSerial.print((int)gpsAlt);
        xdataSerial.print(F("m sats=")); xdataSerial.print(gpsSats);
        xdataSerial.print(F(" hdop=")); xdataPrint(gpsHdop, 1);
        xdataSerial.print(F(" vv=")); xdataPrint(vVCalc, 1); xdataSerial.print(F("m/s"));
        // Freeze diagnosis: bytes drained this cycle, checksum failures, config NAKs,
        // age of the last committed position (s) and the parser state it sits in.
        xdataSerial.print(F(" rx="));   xdataSerial.print(rxThisCycle);
        xdataSerial.print(F(" err="));  xdataSerial.print(gps.frameErrors);
        xdataSerial.print(F(" nak="));  xdataSerial.print(gpsCfgNakCount);
        xdataSerial.print(F(" fixAge=")); xdataSerial.print(gps.location.age() / 1000);
        xdataSerial.print(F(" pst="));  xdataSerial.print(gps.parseState());
#ifdef RSM4x4
        // Watch cyclic tracking here: tier reaches 3 (or 2 aggressive) to request PSMCT, and
        // psm shows what the M10 is actually doing - 0 off (continuous), 3 tracking,
        // 4 power optimized tracking (cyclic power-save is working), 5 inactive (asleep).
        xdataSerial.print(F(" tier=")); xdataSerial.print(currentM10IntelligentMode);
        xdataSerial.print(F(" psm="));  xdataSerial.print(gps.psmState);
#endif
        xdataSerial.println();
      }
    }

    // Freeze alarm: a valid time reading that has stopped refreshing for >15 s means the
    // whole GPS pipeline stalled (the receiver streams at gpsUpdateRateHz and is polled
    // besides). Print what the pipeline saw this cycle so the failing stage is identifiable:
    // rx=0 -> no bytes at all (receiver/UART dead); rx>0 with err climbing -> corrupted
    // stream; rx>0, err stable -> frames arrive but nothing decodes (parser/state issue).
    if (xdataPortMode == 1 && gps.time.isValid() && gps.time.age() > 15000UL) {
      static unsigned long _lastStaleWarn = 0;
      if (millis() - _lastStaleWarn > 10000UL) {
        _lastStaleWarn = millis();
        xdataSerial.print(F("[warn]: GPS STALE "));
        xdataSerial.print(gps.time.age() / 1000);
        xdataSerial.print(F("s rx="));  xdataSerial.print(rxThisCycle);
        xdataSerial.print(F(" err=")); xdataSerial.print(gps.frameErrors);
        xdataSerial.print(F(" pst=")); xdataSerial.print(gps.parseState());
        xdataSerial.print(F(" nak=")); xdataSerial.println(gpsCfgNakCount);
      }
    }

    // A receiver that restarts by itself, for example when a cold battery sags, has lost its settings:
    // it sends NMEA again and is no longer in the airborne mode, so it would stop at 12 km.
    // Three sentences at once: a single one can be a notice about the antenna, or damaged bytes.
    if (gps.nmeaHeaders >= 3 && millis() - gpsConfiguredAt > 60000UL) {
      if (xdataPortMode == 1) xdataSerial.println(F("[warn]: GPS restarted by itself, sending the settings again"));
      initGPS();
    }
    gps.nmeaHeaders = 0;

    if (gpsTimeoutWatchdog > 0) {
      // A receiver that sends nothing at all has nothing to lose: no need to wait that long
      static uint32_t lastByte = millis(), silenceLimit = GPS_SILENCE_LIMIT;
      if (rxThisCycle > 0) {
        lastByte     = millis();
        silenceLimit = GPS_SILENCE_LIMIT;
      }
      const bool gpsSilent = millis() - lastByte > silenceLimit;

      // "GPS unhealthy" = no fix, OR the decoded solutions stopped refreshing outright
      // (receiver/UART dead). The sat count alone is NOT enough: in a freeze it just
      // holds its last good value (e.g. 17), which kept this watchdog from ever firing
      // and left the sonde without position for the rest of the flight.
      bool gpsDataStale = gps.location.isValid() && gps.location.age() > 60000UL;
      bool gpsUnhealthy = (gpsSats < 3) || gpsDataStale;

      // Check if GPS timer counter is inactive and GPS is unhealthy
      if (!gpsTimeoutCounterActive && gpsUnhealthy) {
        gpsTimerBegin = millis();        // Start the timer
        gpsTimeoutCounterActive = true;  // Mark timer as active
      }

      // Cancel the countdown the moment the GPS recovers. The reset must only fire after the
      // receiver has been continuously unhealthy for the whole gpsTimeoutWatchdog window - a
      // brief dip to a few / zero satellites (a common, self-healing event) should NOT be able
      // to arm a timer minutes ago and then trip a reset now. Without this the timer kept its
      // old start time across a recovery and reset the receiver even though it was fixing again.
      if (gpsTimeoutCounterActive && !gpsUnhealthy) {
        gpsTimeoutCounterActive = false;
        gpsTimerBegin = 0;
      }

      // Reset only after the full window of uninterrupted unhealthiness has elapsed.
      if (gpsSilent || (gpsTimeoutCounterActive && millis() - gpsTimerBegin > gpsTimeoutWatchdog)) {
        gpsTimeoutCounterActive = false;  // Reset the timer state
        gpsTimerBegin = 0;                // Clear the timer
        restartGPS();                     // Handle GPS timeout recovery
        delay(1000);
        initGPS();
        lastByte = millis();
        if (silenceLimit < gpsTimeoutWatchdog) silenceLimit *= 2;   // a broken one is not worth many tries
      }
    }

    // GPS integrity warning: the receiver's spoofing flag (UBX-NAV-STATUS), a position that
    // the sonde cannot have reached, or the in-flight DOP / vertical-speed heuristic.
    bool ubxSpoof     = (gps.spoofState  >= 2);    // 2 = spoofing indicated, 3 = multiple
    bool heuristicJam = beganFlying && (gpsHdop > 15 || fabsf(vVCalc) > 300);
    if (ubxSpoof || heuristicJam || gpsDeceived) {
      gpsJamWarning = true;

      if (xdataPortMode == 1) {
        if (ubxSpoof) xdataSerial.println("[warn]: GPS SPOOFING detected!");
        else          xdataSerial.println("[warn]: GPS integrity warning is active!");
      }
    } else {
      gpsJamWarning = false;
    }
  }
}

// Tracks the GPS reset-pin state so startGPS()/shutdownGPS() only act and log on an
// actual on<->off transition. startGPS() is called every GPSManagement() cycle, so
// without this it re-drove the pin and spammed "GPS is ON" on every single loop.
bool gpsPoweredOn = false;

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void shutdownGPS() {
  digitalWrite(GPS_RESET_PIN, LOW);
  if (!gpsPoweredOn) return;                 // already off - nothing to do or log
  gpsPoweredOn = false;
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: GPS shutdown");
  }
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void startGPS() {
  digitalWrite(GPS_RESET_PIN, HIGH);
  if (gpsPoweredOn) return;                  // already on - do not re-log every cycle
  gpsPoweredOn = true;
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: GPS is ON");
  }
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void restartGPS() {
  digitalWrite(GPS_RESET_PIN, LOW);
  delay(3000);
  digitalWrite(GPS_RESET_PIN, HIGH);
  gpsPoweredOn = true;                        // ends powered on

  gpsResetCounter++;

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: GPS restart has been issued");
  }
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void initGPS() {
  if (xdataPortMode == 1) {
    xdataSerial.println(F("[info]: GPS settings are being initialized..."));
  }

  // After a restart in flight the power mode has to be chosen again
  currentGPSPowerMode       = 0;
  currentM10IntelligentMode = 1;
  gpsPowerModeInitialized   = false;

  // Baseline dynamic model + navigation masks. On the M10 the model is applied
  // (configurably) by gpsConfigureUbx() below; on the u-blox 6 we send the full
  // CFG-NAV5 baseline here first, then overlay the tracking profile.
  if (ubloxGpsAirborneMode) {
    if (xdataPortMode == 1) {
      xdataSerial.println(F("[info]: setting GPS dynamic model..."));
    }
    if (rsm4x2) {
      sendUblox(sizeof(ubxCfgNav5_dynmodel6), ubxCfgNav5_dynmodel6);
      delay(500);
    }
  }

  // Native UBX data path: disable NMEA, enable the nav + jamming messages the
  // parser decodes, set the update rate (gpsUpdateRateHz) and the tracking
  // profile (elevation / C/N0). Replaces the former NMEA message setup.
  gpsConfigureUbx();

#ifdef RSM4x4
  // Enable the constellation set at start-up: GPS + Galileo + one secondary
  // (BeiDou and/or GLONASS, per gpsSecondaryGnss) + SBAS, optionally QZSS. The
  // intelligent GPS management then tunes which stay on per tier. The receiver was just
  // powered up / reset to its defaults, so invalidate the change-cache to force a full
  // (re)apply here.
  m10ResetConstellationCache();
  m10ResetPmCache();   // receiver reset to default (FULL) power mode too
  m10SetConstellations(true, gpsUseGlonass(), true, gpsUseBeidou(), gpsQzssEnable, gpsSbasEnable, gpsBeidouB1c());

  if(rsm4x4 && m10SuperS) {
    delay(100);
    sendUblox(sizeof(ubxCfgValSet_enableSuperS), ubxCfgValSet_enableSuperS);
  }

  // Ask the receiver which major constellations it actually supports and has enabled
  // (UBX-MON-GNSS) and log it, so the applied config can be verified at a glance.
  if (xdataPortMode == 1) {
    gps.monGnssSeen = false;
    sendUbxPoll(UbxGnss::CLS_MON, UbxGnss::MON_GNSS);
    unsigned long t = millis();
    while (millis() - t < 300 && !gps.monGnssSeen) {
      while (gpsSerial.available()) gps.encode((uint8_t)gpsSerial.read());
      yield();
    }
    if (gps.monGnssSeen) {
      xdataSerial.print(F("[info]: GNSS supported:"));
      if (gps.gnssSupported & 0x01) xdataSerial.print(F(" GPS"));
      if (gps.gnssSupported & 0x08) xdataSerial.print(F(" GAL"));
      if (gps.gnssSupported & 0x04) xdataSerial.print(F(" BDS"));
      if (gps.gnssSupported & 0x02) xdataSerial.print(F(" GLO"));
      xdataSerial.print(F(" | enabled:"));
      if (gps.gnssEnabled & 0x01) xdataSerial.print(F(" GPS"));
      if (gps.gnssEnabled & 0x08) xdataSerial.print(F(" GAL"));
      if (gps.gnssEnabled & 0x04) xdataSerial.print(F(" BDS"));
      if (gps.gnssEnabled & 0x02) xdataSerial.print(F(" GLO"));
      xdataSerial.println();
    } else {
      xdataSerial.println(F("[info]: GNSS status poll (MON-GNSS) not answered"));
    }
  }
#endif

  gpsDropBacklog();                      // NMEA from before the settings
  gps.nmeaHeaders = 0;
  gpsConfiguredAt = millis();

  if (xdataPortMode == 1) {
    xdataSerial.println(F("[info]: GPS settings done"));
  }
}

static float    referenceHeaterDebt = 0;    // s of level 1 still to be given, less than 0 = given too much
static uint32_t referenceHeaterGiven = 0;   // ms of level 1 given so far

// Selects the resistors that heat the references: 0 - none, 1 - the weaker ones (75 Ohm), 2 - the stronger
// ones (33 Ohm), 3 - all of them
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void selectReferencesHeater(int heatingMode) {
  static uint32_t since = 0;
  const uint32_t  now = realMillis();
  referenceHeaterDebt -= referenceHeaterStatus * (now - since) * 0.001f;
  referenceHeaterGiven += referenceHeaterStatus * (now - since);
  since = now;
  referenceHeaterStatus = heatingMode;

  switch (heatingMode) {
    case 0:                            //all OFF
      digitalWrite(PULLUP_TM, HIGH);   //disable temperature ring oscillator power
      digitalWrite(PULLUP_HYG, HIGH);  //disable wxHumidity ring oscillator power
      if (rsm4x4) {
        digitalWrite(HEAT_REF, LOW);  //disable reference heater
      } else if (rsm4x2) {
        writeRegister(0x0C, 0x01);  //change state of GPIO_1 pin output of SI4032 chip (it has 3 configurable GPIOs), older PCBs had heating controlled via its GPIOs
      }
      break;

    case 1:  //hyg reference heater on
      digitalWrite(PULLUP_TM, HIGH);
      digitalWrite(PULLUP_HYG, LOW);
      if (rsm4x4) {
        digitalWrite(HEAT_REF, HIGH);
      } else if (rsm4x2) {
        writeRegister(0x0C, 0x00);  //change state of GPIO_1 pin output of SI4032 chip (it has 3 configurable GPIOs), older PCBs had heating controlled via its GPIOs
      }
      break;

    case 2:  //temp reference heater on
      digitalWrite(PULLUP_TM, LOW);
      digitalWrite(PULLUP_HYG, HIGH);
      if (rsm4x4) {
        digitalWrite(HEAT_REF, HIGH);
      } else if (rsm4x2) {
        writeRegister(0x0C, 0x00);  //change state of GPIO_1 pin output of SI4032 chip (it has 3 configurable GPIOs), older PCBs had heating controlled via its GPIOs
      }
      break;

    case 3:  //all heaters on
      digitalWrite(PULLUP_TM, LOW);
      digitalWrite(PULLUP_HYG, LOW);
      if (rsm4x4) {
        digitalWrite(HEAT_REF, HIGH);
      } else if (rsm4x2) {
        writeRegister(0x0C, 0x00);  //change state of GPIO_1 pin output of SI4032 chip (it has 3 configurable GPIOs), older PCBs had heating controlled via its GPIOs
      }
      break;

    default:
      break;
  }
}

static void referenceHeaterOff() {
  referenceHeaterTarget = NAN;
  selectReferencesHeater(0);
}

// Keeps the area of the reference resistors at its temperature. Called by everything that waits and for
// every symbol of the long transmissions, because the area warms up by a few degrees within a second and
// a transmission can take half a minute. Twice a second it computes the power that is needed, from the
// error and its integral, and switches between the two nearest levels so that the mean is right. The
// stronger resistors are therefore used only when the weaker ones are not enough. The time without
// heating during a measurement counts as well.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
static void referenceHeaterControl() {
  static uint32_t last = 0;
  static float    integral = 0;
  const uint32_t  passed = realMillis() - last;
  if (isnan(referenceHeaterTarget) || passed < 500) return;
  last += passed;

  const float temperature = readThermistorTemp(), error = referenceHeaterTarget - temperature;
  if (!(temperature > -100)) {                               // broken thermistor (-273 C)
    selectReferencesHeater(0);
    return;
  }
  const float seconds = min(passed, 2000UL) * 0.001f;
  const float power   = constrain(0.3f * error + integral, 0.0f, 3.0f);
  if (power < 3 || error < 0) integral = constrain(integral + 0.01f * error * seconds, 0.0f, 3.0f);

  selectReferencesHeater(referenceHeaterStatus);             // counts the power given so far
  referenceHeaterDebt = constrain(referenceHeaterDebt + power * seconds, -1.5f, 1.5f);
  const int level = min((int)power + (referenceHeaterDebt > 0), 3);
  if (level != referenceHeaterStatus) selectReferencesHeater(level);
}

#ifdef RSM4x4
// For the frames of the Sounding Protocol: the mean level since the last call as a whole number. The level itself
// changes from one half second to the next. What is lost by rounding is added the next time, so the mean over
// some frames is right.
static uint8_t referenceHeaterMean() {
  static uint32_t since = 0, given = 0;
  static float    rest = 0;
  selectReferencesHeater(referenceHeaterStatus);             // counts the power given so far
  const uint32_t now = realMillis();
  if (now != since) rest += (float)(referenceHeaterGiven - given) / (now - since);
  since = now;
  given = referenceHeaterGiven;
  const int level = constrain(roundToInt(rest), 0, 3);
  rest = constrain(rest - level, -0.5f, 0.5f);
  return level;
}
#endif

// Battery below the cut-off voltage without a break for 10 s: not just a dip under load or a single
// bad conversion, which would end the flight.
static bool batteryEmpty() {
  static unsigned long lastGood = millis();
  if (batteryCutOffVoltage == 0 || readBatteryVoltage() >= batteryCutOffVoltage) lastGood = millis();
  return millis() - lastGood > 10000UL;
}

void powerHandler() {
  if (batteryEmpty()) {
    if (xdataPortMode == 1) {
      xdataSerial.println("[err]: battery cutoff - power off");
    }

    radioDisableTx();

    if (xdataPortMode == 1) {
      xdataSerial.println("\n PSU_SHUTDOWN_PIN set HIGH, bye!");
    }

    hardwarePowerShutdown();
  }
}

// Function to select reading of a sensor and set its state (on/off)
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void selectSensorBoom(int sensorNum, int state) {
  // Ensure state is either 0 (off) or 1 (on), return if invalid
  if (state != 0 && state != 1) {
    return;  // Invalid state, do nothing
  }

  // Set powerState based on the valid state
  int powerState = (state == 1) ? HIGH : LOW;

  switch (sensorNum) {
    case 0:                             // All sensors
      digitalWrite(SPST1, powerState);  // Reference 1
      digitalWrite(SPST2, powerState);  // Reference 2
      digitalWrite(SPST3, powerState);  // External Heater Temp
      digitalWrite(SPST4, powerState);  // Main
      digitalWrite(SPDT1, powerState);
      digitalWrite(SPDT2, powerState);
      digitalWrite(SPDT3, powerState);
      digitalWrite(PULLUP_TM, powerState);  // Common PULLUP for all
      digitalWrite(PULLUP_HYG, powerState);
      break;

    case 1:  // Reference 1 92khz (SPST1 and PULLUP_TM)
      digitalWrite(SPST1, powerState);
      digitalWrite(PULLUP_TM, powerState);
      digitalWrite(PULLUP_HYG, !powerState);
      break;

    case 2:  // Reference 2 62khz (SPST2 and PULLUP_TM)
      digitalWrite(SPST2, powerState);
      digitalWrite(PULLUP_TM, powerState);
      digitalWrite(PULLUP_HYG, !powerState);
      break;

    case 3:  // External Heater Temperature (SPST3 and PULLUP_TM)
      digitalWrite(SPST3, powerState);
      digitalWrite(PULLUP_TM, powerState);
      digitalWrite(PULLUP_HYG, !powerState);
      break;

    case 4:  // Main Temperature (SPST4 and PULLUP_TM)
      digitalWrite(SPST4, powerState);
      digitalWrite(PULLUP_TM, powerState);
      digitalWrite(PULLUP_HYG, !powerState);
      break;

    case 5:
      digitalWrite(SPDT1, powerState);
      digitalWrite(PULLUP_TM, !powerState);
      digitalWrite(PULLUP_HYG, powerState);
      break;

    case 6:
      digitalWrite(SPDT2, powerState);
      digitalWrite(PULLUP_TM, !powerState);
      digitalWrite(PULLUP_HYG, powerState);
      break;

    case 7:
      digitalWrite(SPDT3, powerState);
      digitalWrite(PULLUP_TM, !powerState);
      digitalWrite(PULLUP_HYG, powerState);
      break;

    default:
      // Invalid sensor number, do nothing
      break;
  }
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
float getSensorBoomFreq(int sensorNum) {
  static uint32_t firstEdge, lastEdge, prevCapture, currentCapture;
  static uint32_t totalTicks;          // enough for 2400 periods of 10 ms at 80 MHz
  static uint32_t timFreq, timeoutCounter;
  static float freq;
  
  static uint32_t original_gpio_cfg;
  static uint32_t original_uart_cr1;

  const uint32_t targetSamples = 2400; // Samples count
  const uint32_t CYCLE_TIMEOUT = 10;   // ms without an edge mean a broken connection, a period takes 10-30 us
  uint32_t blindTicks = 0;             // milliseconds that pass with interrupts off
  
  totalTicks = 0;
  freq = 0.0f;

  selectSensorBoom(sensorNum, 1);
  delay(18); 

  // --- 1. Clock Enable & GPIO Setup ---
#if defined(RSM4x4) // L412
  RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
  RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
  GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODE1) | GPIO_MODER_MODE1_1; 
  GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xF << 4)) | (0x1 << 4); // AF1 = TIM2
#elif defined(RSM4x2) // F100
  RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
  GPIOA->CRL = (GPIOA->CRL & ~(0xF << 4)) | (0x4 << 4); // Input Floating
#endif

  // --- 2. Timer Setup ---
  TIM2->CR1 = 0;
  TIM2->PSC = 0; 
  TIM2->ARR = 0xFFFFFFFF; // L4 is 32-bit native, F1 uses 16-bit
  TIM2->CCMR1 = TIM_CCMR1_CC2S_0 | (0x4 << 12); 
  TIM2->CCER = TIM_CCER_CC2E; 
  TIM2->SR = 0;                
  TIM2->EGR = TIM_EGR_UG;      
  TIM2->CR1 |= TIM_CR1_CEN;    

  // --- 3. TOTAL SYSTEM LOCKDOWN () ---
  // GPS UART seems to cause jitter
#if defined(RSM4x2)
  original_gpio_cfg = GPIOB->CRH;
  GPIOB->CRH &= ~(0xF << 12); // Disconnect PB11 RX
  original_uart_cr1 = USART3->CR1;
  USART3->CR1 &= ~USART_CR1_UE; 
#endif

  __disable_irq();
  (void)SysTick->CTRL;                  // clears the flag of an earlier millisecond

  // Wait for FIRST edge. With interrupts off millis() stands still, but SysTick flags every millisecond.
  TIM2->SR = ~TIM_SR_CC2IF;
  timeoutCounter = 0;
  while (!(TIM2->SR & TIM_SR_CC2IF)) {
    if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) {
      blindTicks++;
      if (++timeoutCounter > CYCLE_TIMEOUT) goto capture_error;
    }
  }
  firstEdge = TIM2->CCR2;
  prevCapture = firstEdge;

  // 4. Capture loop
  for (uint32_t i = 0; i < targetSamples; i++) {
    timeoutCounter = 0;
    while (!(TIM2->SR & TIM_SR_CC2IF)) {
      if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) {
        blindTicks++;
        if (++timeoutCounter > CYCLE_TIMEOUT) goto capture_error;
      }
    }
    
    currentCapture = TIM2->CCR2;
    TIM2->SR = ~TIM_SR_CC2IF; 
    
#if defined(RSM4x2)
    totalTicks += (uint16_t)(currentCapture - prevCapture); // Accumulate 16-bit
#else
    totalTicks += currentCapture - prevCapture;
#endif
    prevCapture = currentCapture;
  }
  lastEdge = currentCapture;

  __enable_irq();
  goto cleanup;

capture_error: 
  __enable_irq();
  totalTicks = 0; 

cleanup:
  if (blindTicks > 0) boomBlindMs += blindTicks - 1;   // the last one was only delayed, millis() has it
#if defined(RSM4x2)
  USART3->CR1 = original_uart_cr1;
  GPIOB->CRH = original_gpio_cfg; 
#endif

  TIM2->CR1 &= ~TIM_CR1_CEN;
  selectSensorBoom(sensorNum, 0);

  // --- 5. Final Calculation ---
  if (totalTicks > 0) {
    timFreq = HAL_RCC_GetPCLK1Freq();
    // Timer clock is 2x PCLK if APB1 divider > 1
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) timFreq *= 2;
    
    freq = (float)timFreq * targetSamples / (float)totalTicks;
  } else {
    freq = 0.0f;
  }

  return freq;
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
// A channel of the sensor boom, safe from disturbed readings. A frequency within 1.2 K (0.5%) or
// 4 %RH (0.1%) of the previous one is taken as it is. After a bigger step the channel is measured
// again until two readings agree, or three lie on a line, as they do while the sensor is heated: a
// real change is confirmed at once, an accident is left out. Six readings without such a match
// mean a broken connection, reported like a missing sensor (0).
float readSensorBoom(int sensorNum) {
  static float previous[8] = {-1, -1, -1, -1, -1, -1, -1, -1};            // not measured yet
  const float limit = sensorNum == 3 || sensorNum == 4 ? 0.005f : 0.001f; // temperature : humidity, references
  float &last = previous[sensorNum];
  float before = last, changeBefore = NAN;

  for (uint8_t i = 0; i < 6; i++) {
#ifdef RSM4x4
    soundingHandler();                   // a frame that is due goes first
    SoundingPause quiet;                 // no transmission during the measurement
#endif
    const float freq = getSensorBoomFreq(sensorNum), change = freq - before;
    if (fabsf(change) <= before * limit || fabsf(freq - last) <= last * limit
        || (fabsf(change) < before * 0.05f && fabsf(change - changeBefore) <= before * limit)) return last = freq;
    before = freq;
    changeBefore = change;
  }
  return last = 0;
}

// Frequencies of the 750 Ohm and 1100 Ohm reference resistors, from measureReferences()
float lastRefFreq750  = 0;
float lastRefFreq1100 = 0;

#if defined(RSM4x4) || defined(RSM4x2)
/* From the frequencies to temperature and humidity, for both calibration modes. Follows the RS41 PTU math
   of rs1729 (zilog80). In single precision (float, expf, logf), so that it fits the 64 KB flash of the
   RSM4x2, which has no FPU. The loss of accuracy is far below that of the sensors. */

// The period (not the frequency) of the oscillator is proportional to the resistance or capacitance in
// it, so the measured part lies between two known ones: low + (high - low) * (1/f - 1/f1) / (1/f2 - 1/f1).
// f, f1, f2: frequencies with the measured part and with the references low and high. 0 without a reading.
static float betweenReferences(float f, float f1, float f2, float low, float high) {
  if (f <= 0.0f || f1 <= 0.0f || f2 <= 0.0f || f1 == f2) return 0;
  return low + (high - low) * (f1 - f) * f2 / ((f1 - f2) * f);
}

// Resistance [Ohm] of a temperature sensor. Needs no calibration. Without a reading it is 0, which gives a
// temperature far below the valid range.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
float getBoomResistance(float fr, float fr1, float fr2) {
  return betweenReferences(fr, fr1, fr2, factoryRefResistorLow, factoryRefResistorHigh);
}

// Main platinum sensor: temperature [C] from its resistance
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
float getFactoryTc(float R) {
  R *= factoryCalT;
  return (factoryTaylorT0 + factoryTaylorT1 * R + factoryTaylorT2 * R * R + factoryPolyT0) * (1.0f + factoryPolyT1);
}

// The one in the humidity module, next to its heater
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
float getFactoryTH(float R) {
  R *= factoryCalTU;
  return (factoryTaylorTU0 + factoryTaylorTU1 * R + factoryTaylorTU2 * R * R + factoryPolyTrh0) * (1.0f + factoryPolyTrh1);
}

// Saturation water-vapour pressure [Pa] (Hyland & Wexler), used to convert RH
// referenced to the sensor temperature into RH referenced to the air temperature.
float factoryVaporSatP(float Tc) {
  float T = Tc + 273.15f;
  return expf(-5800.2206f / T
             + 1.3914993f
             + 6.5459673f * logf(T)
             - 4.8640239e-2f * T
             + 4.1764768e-5f * T * T
             - 1.4452093e-8f * T * T * T);
}

// Capacitance [pF] of the humidity sensor
float getFactoryCapacitance(float fr, float fr1, float fr2) {
  return betweenReferences(fr, fr1, fr2, factoryRefCapLow, factoryRefCapHigh);
}

// Relative humidity [%] at the sensor's own temperature: the factory calibration surface
// matrixU (7x6) over capacitance and sensor temperature [C], with the pressure correction.
// Not limited to 0-100: slightly negative values show a zero error, high ones a wet sensor.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
float getFactoryRH(float capacitance, float Tsensor, float pressure) {
  if (factoryCalibU0 == 0.0f) return 0.0f;                  // no calibration loaded
  float Cp = (capacitance / factoryCalibU0 - 1.0f) * factoryCalibU1;

  float Trh = (Tsensor - 20.0f) / 180.0f;
  float b[6];
  float bk = 1.0f;
  for (int k = 0; k < 6; k++) { b[k] = bk; bk *= Trh; }   // b[k] = Trh^k

  // The capacitance also depends on the air pressure [hPa]
  float bar = pressure / 1000.0f;
  float cpj = 1.0f;                                        // Cp^j
  float shift = 0.0f;
  for (int j = 0; j < 3; j++) {
    float hp = factoryCorHp[j];
    float bp = hp * (bar / (1.0f + hp * bar) - cpj / (1.0f + hp));
    float bt = 0.0f;
    for (int k = 0; k < 4; k++) bt += factoryCorHt[4 * j + k] * b[k];
    shift += bp * bt;
    cpj *= Cp;
  }
  Cp -= shift;

  // Outside this range the polynomial turns back: a soaked sensor would read dry, a broken one wet
  float top = 1.1f + ((Tsensor < -55.0f) ? 0.025f * (Tsensor + 55.0f) : 0.0f);
  Cp = constrain(Cp, -0.12f, top);

  float rh = 0.0f;
  float aj = 1.0f;                                          // aj = Cp^j
  for (int j = 0; j < 7; j++) {
    for (int k = 0; k < 6; k++) {
      rh += aj * b[k] * factoryMatrixU[6 * j + k];
    }
    aj *= Cp;
  }
  return rh;
}

// The humidity sensor is slow in the cold: water needs about 2 s at -20 C, 10 s at -40 C and
// 45 s at -60 C (sensor temperature) to move into or out of its polymer. This computes where the
// reading is heading from how fast it changes, after smoothing it over a third of that time.
// The time constant is the maker's own, stored in every RS41; GRUAN measured nearly the same
// (GRUAN-TD-8, eq. 4.23). In warm air the correction fades to nothing by itself.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
float removeHumidityLag(float rh, float Tsensor) {
  static float smoothed = 0;
  static uint32_t lastMs = 0;
  uint32_t now = realMillis();
  float dt = (now - lastMs) / 1000.0f;
  bool restart = (lastMs == 0) || dt > 60.0f;               // first reading or a long gap
  lastMs = now;
  if (restart || dt <= 0.0f) {
    smoothed = rh;
    return rh;
  }
  float tau = expf(-0.79687f - 0.0772882f * Tsensor);
  float previous = smoothed;
  smoothed += dt / (0.35f * tau + dt) * (rh - smoothed);
  return smoothed + tau * (smoothed - previous) / dt;
}
#endif

bool sondeInFlight() {
  if (weatherStationMode) return false;
  return (beganFlying && !hasLanded) || fabsf(vVCalc) > 2.0f;   // the speed covers a reset in mid-air
}

// Air pressure [hPa] for the humidity and solar corrections: measured if possible, else
// from the standard atmosphere.
float pressureForCorrections() {
  if (pressureValue > 0) return pressureValue;
  return isaPressure(geopotentialAltitude(gpsDeceived ? trackAltitude : gpsAlt, gpsLat), seaLevelPressure);
}

// Vertical speed through the air [m/s], for the effects of the airflow on the sensors. 0 without a good fix.
static float airSpeed() {
  return gpsUsable() ? constrain(vVCalc, -120.0f, 120.0f) : 0;
}

// Subtracts from mainTemperatureValue what the sun and the airflow add to the reading. Only in
// flight, where the sonde moves through the air at a known speed (Section 15b of CONFIG.h).
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void applySolarCorrection() {
  solarCorrection = 0;
  if (!solarRadiationCorrection || !sondeInFlight() || sensorBoomMainTempError) return;
  if (!gps.date.isValid() || !gps.time.isValid() || !gps.location.isValid()) return;

  const float speed = fabsf(airSpeed());
  float pressure = pressureForCorrections();

  // Date and time are used as a pair, moved on by their age in case the GPS has gone quiet.
  // A deceived GPS may be wrong about them, too.
  static float sunSin = 0;
  if (!gpsDeceived) {
    uint32_t utc = gps.time.hour() * 3600UL + gps.time.minute() * 60UL + gps.time.second() + gps.time.age() / 1000UL;
    sunSin = solarElevationSin(gps.date.year(), gps.date.month(), gps.date.day(), utc, gpsLat, gpsLong);
  }
  // Besides the sun: air that the sensor brings to a stop warms up, by 0.76 * v^2 / (2 * 1005 J/(kg K)).
  // That is 0.01 C at the speed of the climb, but 2 C at the 70 m/s after the burst. The factor is from
  // the way down of 40 flights.
  solarCorrection = solarSensorHeating(mainTemperatureValue, pressure, speed,
                                       solarEffectiveIrradiance(sunSin, pressure, trackAltitude)) + 3.8e-4f * speed * speed;
  mainTemperatureValue -= solarCorrection;
}

// Reads the 750 Ohm and 1100 Ohm reference resistors, which every temperature is compared with
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void measureReferences() {
  lastRefFreq750 = readSensorBoom(1);
  selectSensorBoom(0, 0);
  lastRefFreq1100 = readSensorBoom(2);
  selectSensorBoom(0, 0);
}

/* NFW calibration (mode 1). All RS41 share the same curves, only a few numbers belong to one sonde:
   the scale of each platinum sensor (its resistance differs by up to 25 %), the capacitance of the dry
   humidity sensor, and small corrections. Here the scales and the dry capacitance are measured at the
   start and the rest is the mean of the factory data of 434 sondes (series O to Y, 2016-2026). */
const float typicalCalT  = 1.1754f;
const float typicalCalTU = 1.2974f;

// The sensor was dry and hot: from that reading to the zero of the factory curve. Checked with the
// capacitance that 454 sondes had in their own ground check: 0.04 pF below it, give or take 0.02.
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void useDryCapacitance() {
  factoryCalibU0 = drySensorCapacitance > 0 ? drySensorCapacitance + 0.038f : 44.41f;   // never measured: the mean
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void loadTypicalCalibration() {
  factoryCalT     = mainTemperatureScale;
  factoryPolyT0   = -0.1541f;
  factoryPolyT1   = 0.00807f;
  factoryCalTU    = extHeaterTemperatureScale;
  factoryPolyTrh0 = -0.2209f;
  factoryPolyTrh1 = 0.00968f;
  factoryCalibU1  = 5.029f * humidityRangeScale;
  useDryCapacitance();
}

/* What the NFW calibration measured, in a part of the memory that a restart does not erase. A sonde that
   restarts in the air (watchdog, crash, a dip of the battery voltage) goes on with it. Calibrated again up
   there, it would take the cold air for that of the launch site, and the wind would cool the hot sensor. */
static struct {
  float    mainScale, heaterScale, dryCapacitance;
  uint32_t failed;                 // calibrationError
  uint32_t check;                  // sum of the above. One more than that: the firmware restarted by itself
} kept __attribute__((noinit));

static uint32_t keptSum() {
  uint32_t words[4], sum = 0x4E465721;
  memcpy(words, &kept, sizeof(words));
  for (uint32_t word : words) sum = (sum ^ word) * 16777619UL;
  return sum;
}

static void __attribute__((noinline)) keepCalibration() {
  kept.mainScale      = factoryCalT;
  kept.heaterScale    = factoryCalTU;
  kept.dryCapacitance = drySensorCapacitance;
  kept.failed         = calibrationError;
  kept.check          = keptSum();
}

// The next start calibrates again
void forgetCalibration() {
  if (!FACTORY_CAL_ACTIVE) kept.check += 2;
}

// False if there is nothing to go on with, or if somebody restarted the sonde: a programmer with new
// settings, or the command of Ground Control. A failed calibration is tried again after new batteries.
static bool restoreCalibration() {
#ifdef RSM4x4
  const uint32_t power = RCC_CSR_BORRSTF;
#else
  const uint32_t power = RCC_CSR_PORRSTF;
#endif
  const bool itself = RCC->CSR & (kept.failed ? RCC_CSR_IWDGRSTF : RCC_CSR_IWDGRSTF | power);
  RCC->CSR |= RCC_CSR_RMVF;        // the causes add up until they are cleared
  const uint32_t more = kept.check - keptSum();
  forgetCalibration();             // until the next keepCalibration()
  if (more != 1 && (more != 0 || !itself)) return false;

  factoryCalT          = kept.mainScale;
  factoryCalTU         = kept.heaterScale;
  drySensorCapacitance = kept.dryCapacitance;
  calibrationError     = kept.failed;
  useDryCapacitance();
  return true;
}

// Restarts the sonde without a new calibration
void restartSonde() {
  if (!FACTORY_CAL_ACTIVE) kept.check++;
  NVIC_SystemReset();
}

// humidityRangeScale that makes the highest reading of the range calibration 100 %RH
static float measuredRangeScale() {
  return humidityRangePeak > 0 ? humidityRangeScale * 100.0f / humidityRangePeak : humidityRangeScale;
}

// Changes the scale of a temperature sensor so that its last reading becomes the actual temperature
// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
static void fitScale(float &scale, float (*curve)(float), float freq, float actual) {
  const float R = getBoomResistance(freq, lastRefFreq750, lastRefFreq1100);
  for (uint8_t i = 0; i < 5; i++) scale *= 1.0f + (actual - curve(R)) / (actual + 261.0f);
}

// A failed or absurd reading must not reach the filters, where it could stay for good. On an
// error the last good value is kept, and the error flag goes out in the telemetry. All the
// comparisons are written so that NaN counts as an error too.
static bool storeTemperature(float &value, float reading) {
  if (!(reading > -120.0f && reading < 200.0f)) return false;
  value = reading;
  return true;
}

// The humidity sensor has about 45 pF when dry and 55 pF when soaked. Anything far from that means
// a broken or shorted one, which would otherwise pass for 0 or 100 %RH.
static bool humidityCapacitanceValid() {
  return humidityCapacitance > 20 && humidityCapacitance < 150;
}

#ifdef RSM4x4
static uint32_t boomReadAt = 0;          // realMillis() of the last air temperature
#endif

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void sensorBoomHandler() {
  if (sensorBoomEnable) {
#ifdef RSM4x4
    nfcWait();
#endif

    // The heater of the references uses the same switches
    const int   lastReferenceHeaterStatus = referenceHeaterStatus;
    const float lastReferenceHeaterTarget = referenceHeaterTarget;
    referenceHeaterOff();

    measureReferences();

#if defined(RSM4x4) || defined(RSM4x2)
    // The same for both calibrations, they differ only in where the coefficients come from
    mainTemperatureFrequency = readSensorBoom(4);
#ifdef RSM4x4
    boomReadAt = realMillis();
#endif
    sensorBoomMainTempError = !storeTemperature(mainTemperatureValue, getFactoryTc(getBoomResistance(mainTemperatureFrequency, lastRefFreq750, lastRefFreq1100)));
    if (!sensorBoomMainTempError) applySolarCorrection();
    selectSensorBoom(0, 0);

    extHeaterTemperatureFrequency = readSensorBoom(3);
    sensorBoomHumidityModuleError = !storeTemperature(extHeaterTemperatureValue, getFactoryTH(getBoomResistance(extHeaterTemperatureFrequency, lastRefFreq750, lastRefFreq1100)));
    selectSensorBoom(0, 0);

    humidityFrequency   = readSensorBoom(5);
    refCapHighFrequency = readSensorBoom(6); // 47pF Ref
    refCapLowFrequency  = readSensorBoom(7); // 0pF Ref
    humidityCapacitance = getFactoryCapacitance(humidityFrequency, refCapLowFrequency, refCapHighFrequency);
    if (humidityCapacitanceValid() && !sensorBoomHumidityModuleError) {
      humidityAtSensor = getFactoryRH(humidityCapacitance, extHeaterTemperatureValue, pressureForCorrections());

      // The sensor is heated, so it sees a lower relative humidity than there is in the colder
      // air around it. Same amount of water, different saturation pressure. While it is being cleaned
      // or calibrated it is far too hot to say anything about the air: then its own value counts, 0 %.
      const bool baking = extHeaterTemperatureValue > mainTemperatureValue + 40;
      float toAir = baking ? 1 : factoryVaporSatP(extHeaterTemperatureValue) / factoryVaporSatP(mainTemperatureValue);
      humidityRawValue = humidityAtSensor * toAir;
      humidityValue = humidityLagCorrection ? removeHumidityLag(humidityAtSensor, extHeaterTemperatureValue) * toAir : humidityRawValue;
      humidityValue = constrain(humidityValue, 0.0f, 100.0f);
    }
#endif

    if (humidityModuleEnable && !humidityCapacitanceValid()) sensorBoomHumidityModuleError = true;

    // Check overall sensor status
    sensorBoomFault = sensorBoomMainTempError || sensorBoomHumidityModuleError;

    if (sensorBoomMainTempError && sensorBoomHumidityModuleError) {
      if (xdataPortMode == 1) {
        xdataSerial.println("[err]: The sensor boom seems disconnected!");
      }
    }

    selectSensorBoom(0, 0);
    selectReferencesHeater(lastReferenceHeaterStatus);
    referenceHeaterTarget = lastReferenceHeaterTarget;
  }
  else {
    selectSensorBoom(0, 0);
  }
}

void verticalVelocityCalculationHandler() {
  // Vertical velocity now comes straight from the GPS solution (UBX velD),
  // which is a true receiver-computed climb/descent rate - no more differencing
  // successive altitudes (which aliased to 0 when gpsHandler ran faster than the
  // fix rate). Positive = climbing. Reported 0 only when there is no usable fix.
  if (gpsSats <= 3 || !gps.gnssFixOK) {
    vVCalc = 0;
    return;
  }

  vVCalc = gps.verticalVelocity;

  // Keep the altitude reference updated so any consumer of lastGpsAlt stays sane.
  if (gpsAltFresh) {
    lastGpsAltMillisTime = millis();
    lastGpsAlt = gpsAlt;
  }
}

// Function to send the space tone (2400 Hz, two periods in a bit)
void aprsSendSpace() {
  writeRegister(0x73, 0x0A);
  delayMicroseconds(aprsSpaceTime);  // Half cycle of space (2400 Hz)
  writeRegister(0x73, 0x00);
  delayMicroseconds(aprsSpaceTime);  // Half cycle of silence

  // Repeat to match 833 microseconds for 1 full bit duration at 1200 baud
  writeRegister(0x73, 0x0A);
  delayMicroseconds(aprsSpaceTime);  // Half cycle of space (2400 Hz)
  writeRegister(0x73, 0x00);
  delayMicroseconds(aprsSpaceTime);  // Half cycle of silence
}

// Function to send the mark tone (1200 Hz, one period in a bit)
void aprsSendMark() {
  writeRegister(0x73, 0x0A);
  delayMicroseconds(aprsMarkTime);  // Half cycle of mark (1200 Hz)
  writeRegister(0x73, 0x00);
  delayMicroseconds(aprsMarkTime);  // Half cycle of silence
}

void aprsSetTone(bool currentTone) {
  if (currentTone)
    aprsSendMark();
  else
    aprsSendSpace();
}

/*
 * This function will calculate CRC-16 CCITT for the FCS (Frame Check Sequence)
 * as required for the HDLC frame validity check.
 * 
 * Using 0x1021 as polynomial generator. The CRC registers are initialized with
 * 0xFFFF
 */
void calcAprsCrc(bool in_bit) {
  unsigned short xor_in;

  xor_in = aprsCrc ^ in_bit;
  aprsCrc >>= 1;

  if (xor_in & 0x01)
    aprsCrc ^= 0x8408;
}

void sendAprsCrc(void) {
  unsigned char crc_lo = aprsCrc ^ 0xff;
  unsigned char crc_hi = (aprsCrc >> 8) ^ 0xff;

  sendAprsChar_NRZI(crc_lo, HIGH);
  sendAprsChar_NRZI(crc_hi, HIGH);
}

// One AX.25 address: 6 characters (padded with spaces) and the SSID, all shifted left by one bit.
// The lowest bit of the SSID byte marks the last address of the header.
static void sendAprsAddress(const char* call, uint8_t ssid, bool last) {
  for (int j = 0; j < 6; j++) {
    sendAprsChar_NRZI((*call ? *call++ : ' ') << 1, HIGH);
  }
  sendAprsChar_NRZI(((('0' | (ssid & 15)) << 1) | (last ? 1 : 0)), HIGH);
}

void sendAprsHeader(void) {
  /*
   * APRS AX.25 Header 
   * ........................................................
   * |   DEST   |  SOURCE  |   DIGI   | CTRL FLD |    PID   |
   * --------------------------------------------------------
   * |  7 bytes |  7 bytes |  7 bytes |   0x03   |   0xf0   |
   * --------------------------------------------------------
   * 
   * DEST   : 6 byte "callsign" + 1 byte ssid
   * SOURCE : 6 byte Your callsign + 1 byte ssid
   * DIGI   : 6 byte "digi callsign" + 1 byte ssid, left out if aprsDigi is empty
   */
  const bool path = aprsDigi[0] != 0;
  sendAprsAddress(aprsDest, 0, false);
  sendAprsAddress(aprsCall, aprsSsid, !path);
  if (path) sendAprsAddress(aprsDigi, aprsDigiSsid, true);

  sendAprsChar_NRZI(0x03, HIGH);   // control field
  sendAprsChar_NRZI(0xf0, HIGH);   // protocol: no layer 3
}

void sendAprsPayload(char type) {
  /*
   * Plain ASCII, not shifted. Position without timestamp, then a comment or a weather report:
   * ......................................................................
   * |   !    |   LAT    | SYMBOL TABLE |    LON    | SYMBOL |    TEXT    |
   * ----------------------------------------------------------------------
   * | 1 byte | 8 bytes  |    1 byte    |  9 bytes  | 1 byte |   N bytes  |
   * ----------------------------------------------------------------------
   * LAT: ddmm.ssN or ddmm.ssS    LON: dddmm.ssE or dddmm.ssW
   * Without a position: a status report, ">" and up to 62 characters.
   */

  if (type == 1) {  //HAB format, see aprsHabFormat()
    sendAprsStringLen(aprsLocationMsg, strlen(aprsLocationMsg));
    sendAprsChar_NRZI(aprsSymbolOverlay, HIGH);
    sendAprsStringLen(aprsOthersMsg, strlen(aprsOthersMsg));
  } else if (type == 2 || type == 3) {  //WX format, status report
    sendAprsStringLen(aprsWxMsg, strlen(aprsWxMsg));
  } else if (type == 11) {  //HAB format + flight recorder message
    sendAprsStringLen(aprsLocationMsg, strlen(aprsLocationMsg));
    sendAprsChar_NRZI(aprsSymbolOverlay, HIGH);
    sendAprsStringLen(aprsOthersMsg, strlen(aprsOthersMsg));
  }
}

/*
 * This function will send one byte input and convert it
 * into AFSK signal one bit at a time LSB first.
 * 
 * The encode which used is NRZI (Non Return to Zero, Inverted)
 * bit 1 : transmitted as no change in tone
 * bit 0 : transmitted as change in tone
 */
void sendAprsChar_NRZI(unsigned char in_byte, bool enaprsBitStuffingCounter) {
  bool bits;

  for (int i = 0; i < 8; i++) {
    bits = in_byte & 0x01;

    calcAprsCrc(bits);

    if (bits) {
      aprsSetTone(aprsTone);
      aprsBitStuffingCounter++;

      if ((enaprsBitStuffingCounter) && (aprsBitStuffingCounter == 5)) {
        aprsTone ^= 1;
        aprsSetTone(aprsTone);

        aprsBitStuffingCounter = 0;
      }
    } else {
      aprsTone ^= 1;
      aprsSetTone(aprsTone);

      aprsBitStuffingCounter = 0;
    }

    in_byte >>= 1;
  }
}

void sendAprsStringLen(const char* in_string, int len) {
  for (int j = 0; j < len; j++)
    sendAprsChar_NRZI(in_string[j], HIGH);
}

void sendAprsFlag(unsigned char flag_len) {
  for (int j = 0; j < flag_len; j++)
    sendAprsChar_NRZI(0x7e, LOW);
}

/*
 * In this preliminary test, a packet is consists of FLAG(s) and PAYLOAD(s).
 * Standard APRS FLAG is 0x7e character sent over and over again as a packet
 * delimiter. In this example, 100 flags is used the preamble and 3 flags as
 * the postamble.
 */
void sendAprsPacket(char packet_type) {
  /*
   * AX25 FRAME
   * 
   * ........................................................
   * |  FLAG(s) |  HEADER  | PAYLOAD  | FCS(CRC) |  FLAG(s) |
   * --------------------------------------------------------
   * |  N bytes | 22 bytes |  N bytes | 2 bytes  |  N bytes |
   * --------------------------------------------------------
   * 
   * FLAG(s)  : 0x7e
   * HEADER   : see header
   * PAYLOAD  : 1 byte data type + N byte info
   * FCS      : 2 bytes calculated from HEADER + PAYLOAD
   */
  writeRegister(0x72, 0x00);
#ifdef RSM4x4
  nfcListen(false);         // an answer to a phone would take time from the tones
#endif

  aprsTone = 0;
  sendAprsFlag(100);
  aprsCrc = 0xffff;
  aprsBitStuffingCounter = 0;  // Reset aprsBitStuffingCounter counter
  sendAprsHeader();
  sendAprsPayload(packet_type);
  sendAprsCrc();
  sendAprsFlag(3);
}

// Splits a position given in microdegrees into degrees, minutes and hundredths of a minute, rounded
// to the nearest hundredth (18 m, as fine as APRS gets).
void convert_degrees_to_dmh(long x, int16_t* degrees, uint8_t* minutes, uint8_t* h_minutes) {
  long d = labs(x) / 1000000;
  long h = (labs(x) % 1000000 * 6 + 500) / 1000;   // hundredths of a minute, 0-6000
  if (h == 6000) {
    h = 0;
    d++;
  }
  *degrees = (int16_t)(x < 0 ? -d : d);
  *minutes = (uint8_t)(h / 100);
  *h_minutes = (uint8_t)(h % 100);
}

void aprsLocationFormat(float latitude, float longitude, char* aprsMessage) {
  // Latitude buffer (8 characters: DDMM.ssN/S, more if a value is out of range)
  char latBuffer[16];
  // Longitude buffer (9 characters: DDDMM.ssE/W, more if a value is out of range)
  char lonBuffer[16];

  // Convert Latitude to DMH format
  int16_t latDegrees;
  uint8_t latMinutes, latHMinutes;
  convert_degrees_to_dmh((long)(latitude * 1000000), &latDegrees, &latMinutes, &latHMinutes);

  // Determine Hemisphere for Latitude
  char latHemisphere = (latitude >= 0) ? 'N' : 'S';

  // Format Latitude: ddmm.ssN or ddmm.ssS
  sprintf(latBuffer, "%02d%02d.%02d%c", abs(latDegrees), latMinutes, latHMinutes, latHemisphere);

  // Convert Longitude to DMH format
  int16_t lonDegrees;
  uint8_t lonMinutes, lonHMinutes;
  convert_degrees_to_dmh((long)(longitude * 1000000), &lonDegrees, &lonMinutes, &lonHMinutes);

  // Determine Hemisphere for Longitude
  char lonHemisphere = (longitude >= 0) ? 'E' : 'W';

  // Format Longitude: dddmm.ssE or dddmm.ssW
  sprintf(lonBuffer, "%03d%02d.%02d%c", abs(lonDegrees), lonMinutes, lonHMinutes, lonHemisphere);

  // Combine the latitude and longitude into the aprsMessage
  // Format: !ddmm.ssN/dddmm.ssE, with the symbol table in place of the slash
  const bool tableValid = aprsSymTable == '\\' || (aprsSymTable >= '0' && aprsSymTable <= '9') || (aprsSymTable >= 'A' && aprsSymTable <= 'Z');
  sprintf(aprsMessage, "!%s%c%s", latBuffer, tableValid ? aprsSymTable : '/', lonBuffer);
}

// The measurements as text, see aprsOperationMode in CONFIG.h, and the comment
static void aprsValuesFormat(char* out, size_t size) {
  const int boardRev = rsm4x4 ? 4 : rsm4x2 ? 2 : 0;
  snprintf(out, size, "F%dS%dV%04dC%dI%dT%dH%dP%dJ%dR%d %s",
           aprsPacketNum, gpsSats, static_cast<int>(readBatteryVoltage() * 1000), static_cast<int>(vVCalc * 100), readAvgIntTemp(), (int)roundToInt(mainTemperatureValue), (int)roundToInt(humidityValue), (int)roundToInt(pressureValue * 10), gpsJamWarning, boardRev, aprsComment);
}

// What follows the position and the symbol in mode 1: "/A=<altitude in feet>/<measurements>"
void aprsHabFormat(char* aprsMessage) {
  const size_t size = sizeof(g_txScratch.aprsOthers);
  const int n = snprintf(aprsMessage, size, "/A=%06d/", static_cast<int>(gpsAlt * 3.28084f));
  aprsValuesFormat(aprsMessage + n, size - n);
}

// Status report, sent as long as the sonde does not know its position. One of 0,0 would put it on
// the maps in the Gulf of Guinea.
static void aprsStatusFormat(char* aprsMessage) {
  strcpy(aprsMessage, ">No GPS fix ");
  aprsValuesFormat(aprsMessage + 12, 64 - 12);   // the text of a status report has up to 62 characters
}

// A weather station knows its place once the GNSS receiver has been switched off, or from CONFIG.h.
// Without radio it does not need to.
static bool stationPositionKnown() {
  return gpsOperationMode == 0 && (gpsLat != 0 || gpsLong != 0 || !aprsEnable);
}

// Which measurements can be trusted at the moment. A weather station leaves out the air temperature
// for 3 minutes and the humidity for 5 minutes after it has heated the humidity sensor to clean it.
static bool boomSettled(uint16_t seconds) {
  return !weatherStationMode || !stationCooling || realMillis() - stationHeatedAt > seconds * 1000UL;
}
bool airTemperatureValid() {
  return sensorBoomEnable && !sensorBoomMainTempError && boomSettled(180);
}
bool humidityValid() {
  return sensorBoomEnable && humidityModuleEnable && !sensorBoomFault && boomSettled(300);
}
bool pressureMeasured() {
  return pressureMode == 1 && pressureStarted && !rpm411Error;
}

// APRS weather report: "!ddmm.ssN/dddmm.ssE_.../...g...t034h95b10132 U=3012mV comment". Wind, gust
// and temperature have to be there, dots mean "not known"; humidity and pressure can be left out.
void aprsWxFormat(float latitude, float longitude, char* aprsMessage) {
  float temperature, humidity, pressure;   // NAN = not known
  if (weatherStationMode) {                // averages, pressure at sea level
    temperature = stationMinute.temperature.get();
    humidity    = stationMinute.humidity.get();
    pressure    = altimeterSetting(stationMinute.pressure.get(), gpsAlt);
  } else {
    temperature = airTemperatureValid() ? mainTemperatureValue : NAN;
    humidity    = humidityValid() ? humidityValue : NAN;
    pressure    = pressureMode != 0 && pressureStarted ? pressureValue : NAN;
  }

  aprsLocationFormat(latitude, longitude, aprsMessage);
  aprsMessage[9] = '/';                    // the weather station symbol is in the primary table
  char* p = aprsMessage + strlen(aprsMessage);
  p += sprintf(p, "_.../...g...");
  if (temperature > -73.0f && temperature < 100.0f) p += sprintf(p, "t%03d", (int)roundToInt(temperature * 1.8f + 32.0f));   // F, three characters
  else                                              p += sprintf(p, "t...");
  if (humidity >= 0.0f) p += sprintf(p, "h%02d", (int)constrain(roundToInt(humidity), 1, 100) % 100);                       // "00" means 100 %
  if (pressure > 0.0f)  p += sprintf(p, "b%05d", (int)roundToInt(pressure * 10.0f));                                         // 0.1 hPa
  snprintf(p, sizeof(g_txScratch.aprsWx) - (p - aprsMessage), " U=%dmV %s", static_cast<int>(readBatteryVoltage() * 1000), aprsComment);
}

// Writes the text of the next packet. Returns its type for sendAprsPacket().
static char aprsPrepare() {
  char type = aprsFormat;
  if (weatherStationMode ? !stationPositionKnown() : gpsLat == 0 && gpsLong == 0) {
    type = 3;
    aprsStatusFormat(aprsWxMsg);
  } else if (type == 2) {
    aprsWxFormat(gpsLat, gpsLong, aprsWxMsg);
  } else {
    aprsLocationFormat(gpsLat, gpsLong, aprsLocationMsg);
    aprsHabFormat(aprsOthersMsg);
  }
  aprsPacketNum++;
  return type;
}


void redLed() {
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(GREEN_LED_PIN, HIGH);
}

void greenLed() {
  digitalWrite(RED_LED_PIN, HIGH);
  digitalWrite(GREEN_LED_PIN, LOW);
}

void orangeLed() {
  digitalWrite(RED_LED_PIN, LOW);
  digitalWrite(GREEN_LED_PIN, LOW);
}

void bothLedOff() {
  digitalWrite(RED_LED_PIN, HIGH);
  digitalWrite(GREEN_LED_PIN, HIGH);
}

#ifdef RSM4x4
// Private landing latch: once the sonde has flown, climbed above the threshold
// and dropped back below it, latch every mode onto its private frequency to keep
// the landing spot off public maps.
static void updatePrivateLanding() {
  // High up and climbing again: the landing was a GPS error. Lower it can also be a drive through the mountains.
  if (!burstDetected && trackAltitude > 6000) privateLandingActive = false;

  if (privateLandingModeEnable && !privateLandingActive && beganFlying) {
    if (trackAltitude > privateLandingAltitudeThreshold) privateLandingArmed = true;
    // On the way up the altitude passes the threshold several times, as it is noisy: wait for the burst
    if (privateLandingArmed && burstDetected && trackAltitude < privateLandingAltitudeThreshold) {
      privateLandingActive = true;
      if (xdataPortMode == 1) xdataSerial.println(F("[flt]: private landing frequencies active"));
    }
  }
}
#endif

// Follows the flight: launch, burst and landing. Runs in every loop, but counts every altitude once.
static void flightState() {
  static bool     based = false;           // siteAltitude is known
  static int      siteAltitude = 0;        // m, of the launch site, later of the landing site
  static int      top = 0;                 // highest altitude of this flight
  static int      spot = 0;                // altitude the sonde stays at
  static uint32_t spotSince = 0;           // realMillis() since when
  static uint32_t firstFix = 0;            // realMillis()
  static bool     located = false;         // there has been a fix
  static uint8_t  high = 0;                // consecutive altitudes above the launch threshold: a single wrong one does not count
  static int      lastAltitude = 0;
  static uint32_t lastTime = 0;            // to look at each altitude once
  const uint32_t  now    = realMillis();
  const int       height = trackAltitude - siteAltitude;

  // Lying on the ground, the sonde often has no reception. Then it counts as landed when it must
  // have come down: at 2 m/s from where it was seen last, and 5 minutes more.
  bool landed = millis() - trackTime > 300000UL + 500UL * max(height, 0);

  if (trackTime != lastTime) {
    const int previous = lastAltitude;
    lastAltitude = trackAltitude;
    lastTime     = trackTime;

    // The first fix. Until now there was only the pressure, which tells differences, not the altitude.
    if (!located && gpsTrustedTime != 0) {
      located = true;
      if (beganFlying) {
        siteAltitude += trackAltitude - previous;
      } else {
        based    = false;
        firstFix = 0;
      }
    }

    // For how long it has been standing still: at the same altitude and, unless it is close to that
    // of the launch site, without drifting. The altitude can be off by tens of metres.
    const int room = beganFlying && !hasLanded ? 100 : 30;
    if (abs(trackAltitude - spot) > room || (gpsUsable() && gpsSpeedKph > 5.0f && height > flightStartClimbThreshold)) {
      spot      = trackAltitude;
      spotSince = now;
    }
    const uint32_t still = now - spotSince;

    if (!based) {
      // The altitude of the first fixes can be 100-200 m off, it settles within seconds
      if (firstFix == 0) firstFix = now;
      based        = now - firstFix >= flightBaselineSettleTime;
      siteAltitude = trackAltitude;
    } else if (!beganFlying || hasLanded) {
      if (still > 300000UL) siteAltitude = trackAltitude;               // brought to the launch site, or a better fix
      const bool restarted = trackAltitude > 6000 && fabsf(vVCalc) > 1.0f;   // switched on in mid-air: no launch site is that high
      const int climb = hasLanded ? burstDetectionThreshold : flightStartClimbThreshold;   // the fix can be poor after a landing
      high = height >= climb || restarted ? high + 1 : 0;
      if (high >= 5) {
        high = 0;
        if (landingTimeMillis == 0) maxAlt = max(trackAltitude, 0);     // a GPS error on the ground is not the top of the flight
        if (restarted) siteAltitude = 0;
        top           = trackAltitude;
        beganFlying   = true;
        burstDetected = hasLanded = false;
        flightLog(F("liftoff!"));
      }
    } else {
      const int lower = min(trackAltitude, previous);                   // of two, in case one is wrong
      if (burstDetected && lower > top) {
        burstDetected = false;                                          // still climbing: it was a GPS error
#ifdef RSM4x4
        privateLandingActive = false;
#endif
      }
      top = max(top, lower);
      if (!burstDetected && max(trackAltitude, previous) < top - burstDetectionThreshold) {
        burstDetected = true;
        lowAltitudeFastTxModeEnd = false;                               // a second flight gets it again
        flightLog(F("burst!"));
      }
      if (burstDetected) {
        // Falling, it comes down by much more than 100 m in two minutes. High up it is a balloon in calm air.
        landed |= still > 120000UL && 2 * height < top - siteAltitude;
      } else if (still > 600000UL && height < burstDetectionThreshold) {
        // Not a flight, but a hill on the way to the launch site or a GPS error
        beganFlying = burstDetected = hasLanded = landingTimeMillis != 0;
        siteAltitude = trackAltitude;
      }
    }
  }

  if (landed && burstDetected && !hasLanded) {
    hasLanded         = true;
    landingTimeMillis = now;
    siteAltitude      = trackAltitude;
    flightLog(F("landed!"));
  }
}

void flightComputing() {
  // The lower one of the last two altitudes: a single wrong one is not the top of the flight
  static int newest = 0, previous = 0;
  if (trackAltitude != newest) {
    previous = newest;
    newest   = trackAltitude;
  }

  if (!dataRecorderFlightNoiseFiltering || beganFlying) {
    const int altitude = min(newest, previous);
    if (altitude > maxAlt) {
      maxAlt = altitude;
    }

    if (!gpsDeceived && static_cast<int>(gpsSpeedKph) > maxSpeed) {
      maxSpeed = static_cast<int>(gpsSpeedKph);
    }

    if (vVCalc > 0 && vVCalc > maxAscentRate) {
      maxAscentRate = vVCalc;
    }

    if (vVCalc < 0 && vVCalc < maxDescentRate) {
      maxDescentRate = vVCalc;
    }
  }

  if (mainTemperatureValue > maxMainTemperature) {
    maxMainTemperature = roundToInt(mainTemperatureValue);
  }
  if (mainTemperatureValue < minMainTemperature) {
    minMainTemperature = roundToInt(mainTemperatureValue);
  }

  int tempInternal = static_cast<int>(readAvgIntTemp());
  if (tempInternal > maxInternalTemp) {
    maxInternalTemp = tempInternal;
  }
  if (tempInternal < minInternalTemp) {
    minInternalTemp = tempInternal;
  }

  flightState();

  if (disableGpsImprovementInFlight && beganFlying) {
    cancelGpsImprovement = true;
  }

#ifdef RSM4x4
  updatePrivateLanding();
#endif

  // Ground-level pressure P0 for ozone calc: average 5 onboard readings, or fall
  // back to ISA sea level after 20 s if no pressure is available (e.g. no RPM411).
  if (xdataPortMode == 3 && !ozone_P0Set) {
    if (pressureValue > 1.0f) {
      ozone_P0Accumulator += pressureValue;
      ozone_P0SampleCount++;
      if (ozone_P0SampleCount >= 5) {
        ozone_P0    = ozone_P0Accumulator / 5.0f;
        ozone_P0Set = true;
      }
    } else if (millis() > 20000UL) {
      ozone_P0    = 1013.25f;   // ISA sea-level fallback (no onboard pressure)
      ozone_P0Set = true;
    }
  }
}

#ifdef RSM4x4
// One packet of each enabled data mode on its first frequency, or on the private one during a
// private landing. For the two modes below, which work outside the transmission schedule.
void transmitPosition(uint8_t power) {
  if (!radioEnablePA) return;
  setRadioPower(power);

  if (horusEnable) {
    int pkt_len = build_horus_binary_packet_v2(rawbuffer);
    int coded_len = horus_l2_encode_tx_packet((unsigned char*)codedbuffer, (unsigned char*)rawbuffer, pkt_len);

    setRadioModulation(0);
    setRadioFrequency(privateLandingActive ? horusPrivateFreq : horusFreqTable[0]);

    radioEnableTx();
    fsk4_preamble(horusPreambleLength);
    fsk4_write(codedbuffer, coded_len);
    radioDisableTx();
  }

  if (horusV3Enable) {
    int pkt_len = buildHorusV3Packet(rawbuffer);

    if (pkt_len != 0) {   // 0 = could not encode
      int coded_len = horus_l2_encode_tx_packet((unsigned char*)codedbuffer, (unsigned char*)rawbuffer, pkt_len);

      setRadioModulation(0);  // CW modulation
      setRadioFrequency(privateLandingActive ? horusV3PrivateFreq : horusV3FreqTable[0]);

      radioEnableTx();
      fsk4_preamble(horusPreambleLength);
      fsk4_write(codedbuffer, coded_len);
      radioDisableTx();
    }
  }

  if (aprsEnable) {
    setRadioModulation(2);
    setRadioFrequency((privateLandingActive ? aprsPrivateFreq : aprsFreqTable[0]) - 0.002f);  //its lower due to the deviation in FSK adding 0.002MHz when the signal is in total 10kHz wide

    const char type = aprsPrepare();

    radioEnableTx();
    for (int i = 0; i < 128; i++) {
      aprsSendMark();
    }
    sendAprsPacket(type);
    radioDisableTx();
  }
}

// Low on the way down, sends the position as often as possible for lowAltitudeFastTxDuration,
// outside the schedule (Section 20 of CONFIG.h).
void lowAltitudeFastTx() {
  if (!burstDetected || lowAltitudeFastTxModeEnd || lowAltitudeFastTxThreshold == 0 || trackAltitude >= lowAltitudeFastTxThreshold) return;
  if (!horusEnable && !horusV3Enable && !aprsEnable) return;
  SoundingPause quiet;

  // The GPS runs at full power meanwhile. The first tier of the intelligent mode is the same setting.
  const uint8_t gpsMode = gpsOperationMode;
  gpsOperationMode = 1;
  currentM10IntelligentMode = 1;

  if (xdataPortMode == 1) xdataSerial.println(F("[sch]: low altitude, fast TX"));
  const uint32_t begin = realMillis();
  while (realMillis() - begin < lowAltitudeFastTxDuration) {
    gpsDropBacklog();         // piled up during the previous transmissions
    sensorBoomHandler();
    gpsHandler();             // after the boom, so the packet carries the newest position
    flightComputing();
    pressureHandler();
    ozoneHandler();
    flightHeatingHandler();
    deviceStatusHandler();
    if (xdataPortMode != 3) interfaceHandler();   // at 9600 baud it would take as long as a packet
    buttonHandler();
    powerHandler();

    soundingTransmit();
    transmitPosition(7);

    delay(lowAltitudeFastTxInterval);
  }

  gpsOperationMode = gpsMode;
  currentGPSPowerMode = 0;    // not known any more, mode 1 has to set it again
  lowAltitudeFastTxModeEnd = true;
  if (xdataPortMode == 1) xdataSerial.println(F("[sch]: fast TX done"));
}
#endif  // RSM4x4 (lowAltitudeFastTx)

void autoResetHandler() {
  if (autoResetEnable && millis() >= SYSTEM_RESET_PERIOD) {
    restartSonde();
  }
}

void initRecorderData() {
  if (!recorderInitialized) {
    maxAlt = max(gpsAlt, 0.0f);
    maxSpeed = gpsSpeedKph;

    maxAscentRate = vVCalc;
    maxDescentRate = vVCalc;

    maxMainTemperature = roundToInt(mainTemperatureValue);
    minMainTemperature = roundToInt(mainTemperatureValue);

    int tempInternal = static_cast<int>(readAvgIntTemp());
    maxInternalTemp = tempInternal;
    minInternalTemp = tempInternal;

    recorderInitialized = true;
  }
}

void pipTx() {
  if (pipEnable) {
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: PIP mode enabled");
    }

    if (radioEnablePA) {
      float pipFreq = pipFrequencyMhz;
#ifdef RSM4x4
      if (privateLandingActive) pipFreq = pipPrivateFreq;
#endif
      setRadioPower(pipRadioPower);
      setRadioModulation(0);
      setRadioFrequency(pipFreq);

      xdataLine("[info]: Transmitting PIP (MHz): ", pipFreq);

      for (txRepeatCounter; txRepeatCounter < pipRepeat; txRepeatCounter++) {
        radioEnableTx();

        if (xdataPortMode == 1) {
          xdataSerial.print("pip ");
        }

        delay(pipLengthMs);
        radioDisableTx();
        delay(pipLengthMs);
      }

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: PIP TX done");
      }

      txRepeatCounter = 0;
    } else {
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: radioEnablePA false, won't transmit");
      }
    }
  }
}

void morseTx() {
  if (morseEnable) {
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: Morse mode enabled");
    }

    if (radioEnablePA) {
      // Beacon mode: the fixed custom text. Telemetry mode: live data.
      const char* morseMsg = !morseBeaconMode ? createRttyMorsePayload() : *morseBeaconText ? morseBeaconText : CALLSIGN;
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: Morse payload created: ");
        xdataSerial.println(morseMsg);
        xdataSerial.println();
      }

      float morseFreq = morseFrequencyMhz;
#ifdef RSM4x4
      if (privateLandingActive) morseFreq = morsePrivateFreq;
#endif
      setRadioPower(morseRadioPower);
      setRadioModulation(0);  // CW modulation
      setRadioFrequency(morseFreq);

      xdataLine("[info]: Morse transmitting on (MHz): ", morseFreq);

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: Transmitting morse...");
      }

      uint8_t morseRepeats = morseBeaconMode ? (morseBeaconRepeat == 0 ? 1 : morseBeaconRepeat) : 1;
      for (uint8_t r = 0; r < morseRepeats; r++) {
        transmitMorseString(morseMsg, morseUnitTime);
      }
      radioDisableTx();

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: Morse TX done");
      }

    } else {
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: radioEnablePA false, won't transmit");
      }
    }
  }
}

#ifdef RSM4x4
void rttyTx() {
  if (rttyEnable) {
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: RTTY mode enabled");
    }

    if (radioEnablePA) {
      const char* rttyMsg = createRttyMorsePayload();
      if (xdataPortMode == 1) {
        xdataSerial.print("[info]: RTTY payload created: ");
        xdataSerial.println(rttyMsg);
        xdataSerial.println("");
      }

      float rttyFreq = privateLandingActive ? rttyPrivateFreq : rttyFrequencyMhz;
      setRadioPower(rttyRadioPower);
      setRadioModulation(0);  // CW modulation
      setRadioFrequency(rttyFreq);
      xdataLine("[info]: RTTY frequency set to (MHz): ", rttyFreq);

      radioEnableTx();

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: Transmitting RTTY");
      }

      sendRTTYPacket(rttyMsg);
      radioDisableTx();

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: RTTY TX done");
      }

    } else {
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: radioEnablePA false, won't transmit");
      }
    }
  }
}
#endif  // RSM4x4 (rttyTx)

#ifdef RSM4x4
void horusTx() {
  int freqTableSize = frequencyCount(horusFreqTable, sizeof(horusFreqTable) / sizeof(horusFreqTable[0]));

  if (horusEnable) {
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: HORUS V2 mode enabled");
    }

    if (radioEnablePA) {
      int pkt_len = build_horus_binary_packet_v2(rawbuffer);
      int coded_len = horus_l2_encode_tx_packet((unsigned char*)codedbuffer, (unsigned char*)rawbuffer, pkt_len);

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: HORUS V2 payload created.");
      }

      // Private landing: transmit on the single private frequency only.
      if (privateLandingActive) freqTableSize = 1;

      for (int i = 0; i < freqTableSize; i++) {
        float currentFreq = privateLandingActive ? horusPrivateFreq : horusFreqTable[i];

        setRadioPower(horusRadioPower);
        setRadioModulation(0);
        setRadioFrequency(currentFreq);

        xdataLine("[info]: TX HORUS V2 ", currentFreq);

        radioEnableTx();
        fsk4_preamble(horusPreambleLength);
        fsk4_write(codedbuffer, coded_len);
        radioDisableTx();
      }

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: HORUS V2 done");
      }

    } else {
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: radioEnablePA false, won't transmit");
      }
    }
  }
}
#endif

void horusV3Tx() {
  int freqTableSize = frequencyCount(horusV3FreqTable, sizeof(horusV3FreqTable) / sizeof(horusV3FreqTable[0]));

  if (horusV3Enable) {
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: HORUS V3 mode enabled");
    }

    if (radioEnablePA) {
      // 1. Prepare the payload once
      int pkt_len = buildHorusV3Packet(rawbuffer);
      // Bomb out if we can't encode
      if (pkt_len == 0){
        return;
      }

      int coded_len = horus_l2_encode_tx_packet((unsigned char*)codedbuffer, (unsigned char*)rawbuffer, pkt_len);

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: HORUS V3 payload created.");
      }

      if (xdataPortMode == 1) {
        xdataSerial.print("[info]: HORUS V3 payload created.");

        xdataSerial.print(F("Uncoded Length (bytes): "));
        xdataSerial.println(pkt_len);
        xdataSerial.print("Uncoded: ");
        PrintHex(rawbuffer, pkt_len, debugbuffer);
        xdataSerial.println(debugbuffer);
        xdataSerial.print(F("Encoded Length (bytes): "));
        xdataSerial.println(coded_len);
        xdataSerial.print("Coded: ");
        PrintHex(codedbuffer, coded_len, debugbuffer);
        xdataSerial.println(debugbuffer);
      }

#ifdef RSM4x4
      // Private landing: transmit on the single private frequency only.
      if (privateLandingActive) freqTableSize = 1;
#endif

      // 2. Loop through every frequency in the table
      for (int i = 0; i < freqTableSize; i++) {
        float currentFreq = horusV3FreqTable[i];
#ifdef RSM4x4
        if (privateLandingActive) currentFreq = horusV3PrivateFreq;
#endif

        // Configure Radio for this specific hop
        setRadioPower(horusV3RadioPower);
        setRadioModulation(0);  // CW modulation
        setRadioFrequency(currentFreq);

        xdataLine("[info]: Transmitting on (MHz): ", currentFreq);

        // 3. Physical Transmission
        radioEnableTx();

        fsk4_preamble(horusPreambleLength);
        fsk4_write(codedbuffer, coded_len);

        radioDisableTx();

        xdataLine("[info]: Done on ", currentFreq);
      }

      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: All HORUS V3 frequencies transmitted");
      }

    } else {
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: radioEnablePA false, won't transmit");
      }
    }
  }
}

void aprsTx() {
  if (aprsEnable) {
    int tableSize = frequencyCount(aprsFreqTable, sizeof(aprsFreqTable) / sizeof(aprsFreqTable[0]));

    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: APRS mode enabled");
    }

    if (radioEnablePA) {
#ifdef RSM4x4
      // Private landing: transmit on the single private frequency only.
      if (privateLandingActive) tableSize = 1;
#endif
      for (int f = 0; f < tableSize; f++) {
        float currentFreq = aprsFreqTable[f];
#ifdef RSM4x4
        if (privateLandingActive) currentFreq = aprsPrivateFreq;
#endif
        float adjustedFreq = currentFreq - 0.002f;

        setRadioPower(aprsRadioPower);
        setRadioModulation(2);
        setRadioFrequency(adjustedFreq);

        xdataLine("[info]: Transmitting APRS (MHz): ", adjustedFreq, "", 3);

        const char type = aprsPrepare();

        radioEnableTx();
        for (int i = 0; i < 128; i++) {
          aprsSendMark();
        }
        sendAprsPacket(type);
        radioDisableTx();

        // Calibration tones only on the first frequency
        if (aprsToneCalibrationMode && f == 0) {
          radioEnableTx();
          for (int i = 0; i < 5000; i++) { aprsSendSpace(); }
          for (int i = 0; i < 5000; i++) { aprsSendMark(); }
          radioDisableTx();
        }

        if (xdataPortMode == 1) {
          xdataSerial.print("[info]: APRS TX done on index: ");
          xdataSerial.println(f);
        }

        if (f < (tableSize - 1)) delay(200);
      }
    } else {
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: radioEnablePA false, won't transmit");
      }
    }
  }
}

#if defined(RSM4x4) || defined(RSM4x2)   // dataRecorder runs on both boards
void dataRecorderTx() {
  if (!dataRecorderEnable || millis() - lastDataRecorderTransmission <= dataRecorderInterval) {
    return;
  }
  lastDataRecorderTransmission = millis();

  if (!horusV3Enable || !radioEnablePA) {
    return;
  }
#ifdef RSM4x4
  SoundingPause quiet;
#endif

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: dataRecorder TX start");
  }

  setRadioPower(horusV3RadioPower);
  setRadioModulation(0);
#ifdef RSM4x4
  setRadioFrequency(privateLandingActive ? horusV3PrivateFreq : horusV3FreqTable[0]);
#else
  setRadioFrequency(horusV3FreqTable[0]);
#endif

  // Send all pages back-to-back in this ONE interval, refreshing GPS and the sensors between
  // frames so each carries fresh data. The whole set goes out together every
  // dataRecorderInterval. On very short TX intervals the burst can occasionally overrun a
  // scheduled slot (that mode's window is then skipped once) - that is acceptable, the
  // recorder data is worth it.
  // 5 pages normally (A GNSS, B integrity, C satellites, D flight, E heaters);
  // ozone mode adds F (pump) and G (OIF411).
  const uint8_t totalDrPages = (xdataPortMode == 3) ? 7 : 5;
  for (uint8_t page = 0; page < totalDrPages; page++) {
    // RSM4x2 (u-blox 6) has no jamming/spoofing and no per-constellation NAV-SAT, so its
    // GNSS integrity page (B) and satellite-counts page (C) carry nothing meaningful -
    // skip them entirely on that board.
    if (rsm4x2 && (page == 1 || page == 2)) continue;

    int pkt_len = buildHorusV3PacketDataRecorder(rawbuffer, page);
    if (pkt_len == 0) {
      if (xdataPortMode == 1) {
        xdataSerial.print("[error]: dataRecorder page ");
        xdataSerial.print(page);
        xdataSerial.println(" encoding failed, skipping");
      }
      continue;
    }

    int coded_len = horus_l2_encode_tx_packet((unsigned char*)codedbuffer, (unsigned char*)rawbuffer, pkt_len);

    if (xdataPortMode == 1) {
      const char* labels[] = {"A(gps)", "B(integ)", "C(sats)", "D(stats)", "E(heat)", "F(ozone)", "G(oif)"};
      xdataSerial.print("[info]: dataRecorder ");
      xdataSerial.print(labels[page]);
      xdataSerial.print(" uncoded=");
      xdataSerial.print(pkt_len);
      xdataSerial.print("B coded=");
      xdataSerial.print(coded_len);
      xdataSerial.println("B");
    }

    radioEnableTx();
    fsk4_preamble(horusPreambleLength);
    fsk4_write(codedbuffer, coded_len);
    radioDisableTx();
    gpsDropBacklog();

    // Refresh GPS time and the sensors between every page except the last. Without this
    // the later pages reuse the timestamp captured before the first page, so a decoder
    // sees several frames with an identical time and drops them as repeats.
    if (page < totalDrPages - 1) {
      sensorBoomHandler();   // the next GPS solution arrives meanwhile
      gpsHandler();
      pressureHandler();
#ifdef RSM4x4
      soundingTransmit();    // the sounding would have a gap of 45 s otherwise
#endif
    }
  }

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: dataRecorder TX done");
  }
}
#endif  // dataRecorder (dataRecorderTx) - both boards

#ifdef RSM4x4   // Ultra power save after landing is RSM4x4-only: the RSM4x2 (F100) build has
                // no room for it once everything else is enabled.
void ultraPowerSaveHandler() {
  if (ultraPowerSaveAfterLanding) {
    // It is for good, and a deceived GPS can feign a landing, but not the warmer air at the ground
    const bool cold = airTemperatureValid() && mainTemperatureValue < -40.0f;
    if (hasLanded && !gpsDeceived && !cold && realMillis() - landingTimeMillis > 1200000) {  //20 minutes after landing
      gpsOperationMode = 0;
      sensorBoomEnable = false;
      ledStatusEnable = false;
      selectSensorBoom(0, 0);
      HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_NOCLOCK, RCC_MCODIV_1);   // the RPM411 stops without its clock
      pressureStarted = false;                                             // no longer measured: leave it out of the frames
      SoundingPause quiet;
      for (;;) {
        soundingTransmit();
        transmitPosition(6);  //NOTE: power save mode changes the power to 50mW, which may not be what a powersave is meant to be. However, sonde laying on the ground has a very poor radio propagation and range, therefore a couple second long transmission won't impact it much

        unsigned long waitBegin = millis();   // transmit the last position every 3 minutes

        while (millis() - waitBegin < 180000) {
          buttonHandler();
          deviceStatusHandler();
          gpsHandler();
          powerHandler();
          redLed();
          delay(50);
          bothLedOff();
          delay(950);
        }

        autoResetHandler();
      }
    }
  }
}
#endif  // RSM4x4 (ultraPowerSaveHandler)

// Update the stage code and announce it: "[stage]: XX" in mode 1, "$STG|XX" in
// mode 3 (mode 3 needs the beacon since $NFW frames only start once the scheduler runs).
void setStage(const char* code) {
  if (strcmp(nfwCurrentStage, code) == 0) return;
  memcpy(nfwCurrentStage, code, 3);
  if (xdataPortMode == 1) {
    xdataSerial.print(F("[stage]: "));
    xdataSerial.println(nfwCurrentStage);
  } else if (xdataPortMode == 3) {
    xdataSerial.print(F("$STG|"));
    xdataSerial.println(nfwCurrentStage);
  }
}

// For the steps that depend on one good reading of the boom: tries again, twice, if anything fails.
static void readBoom() {
  uint8_t tries = 3;
  do sensorBoomHandler(); while (sensorBoomFault && --tries);
}

// For the procedures that read the boom a hundred times. A single failed reading does not stop them,
// three in a row do. The heater is off meanwhile, see extHeaterHandler().
static bool boomBroken() {
  static uint8_t failures = 0;
  failures = sensorBoomHumidityModuleError ? failures + 1 : 0;
  return failures >= 3;
}

void temperatureCalibration() {
  if (autoTemperatureCalibration) {

    setStage(autoTemperatureCalibrationMethod == 2 ? "12" : "11");   // from the temperature of the board : from the known one

    const float previous = factoryCalT;
    factoryCalT = typicalCalT;             // any other start could put a healthy sensor out of range
    readBoom();
    if (sensorBoomMainTempError) {
      factoryCalT = previous;
      calibrationError = true;
      if (xdataPortMode == 1) xdataSerial.println("[err]: temp cal - sensor boom error");
      return;
    }

    float actual = environmentStartupAirTemperature;
    if (autoTemperatureCalibrationMethod == 2) {  //based on the PCB temperature
      float internalTemperature = readAvgIntTemp();
      // Plain multiplies instead of pow(x,2)/pow(x,3): identical result, and it avoids
      // pulling the (double) libm pow() into the flash-tight F100 build.
      float it2 = internalTemperature * internalTemperature;
      float it3 = it2 * internalTemperature;
      float selfHeatingCorrectedInternalTemperature = -8.5f + 1.307f * internalTemperature - 0.001461f * it2 - 0.000082f * it3;
      actual = selfHeatingCorrectedInternalTemperature;

      if (xdataPortMode == 1) {
        xdataSerial.print("[info]: PCB=");
        xdataPrint(internalTemperature);
        xdataLine(" C, estimated air=", selfHeatingCorrectedInternalTemperature, " C");
      }
    }

    fitScale(factoryCalT, getFactoryTc, mainTemperatureFrequency, actual);

    xdataLine("mainTemperatureScale = ", factoryCalT, "", 4);
  }
  if (autoHumidityModuleTemperatureCorrection) {  //automatically correct the humidity module readings - simple calibration
    setStage("15");

    const float previous = factoryCalTU;
    factoryCalTU = typicalCalTU;
    // Started from Ground Control, the sensor may be warm, or hot from a cleaning. Compared with the air like
    // that, it would be heated by the difference for the whole flight, so wait until it has cooled down.
    extHeaterHandler(false, 0, 0);
    readBoom();
    float before;
    do {
      before = extHeaterTemperatureValue;
      buttonHandlerSimplified();
      delay(3000);
      readBoom();
    } while (before - extHeaterTemperatureValue > 0.2f);
    if (sensorBoomFault) {
      factoryCalTU = previous;
      calibrationError = true;
    } else {
      fitScale(factoryCalTU, getFactoryTH, extHeaterTemperatureFrequency, mainTemperatureValue);
    }

    xdataLine("extHeaterTemperatureScale = ", factoryCalTU, "", 4);
  }

}

// Switches the heater off and blinks red five times
static void calibrationFailed(const char* message) {
  extHeaterHandler(false, 0, 0);
  calibrationError = true;
  if (xdataPortMode == 1) xdataSerial.println(message);

  for (uint8_t i = 0; i < 5; i++) {
    redLed();
    delay(250);
    bothLedOff();
    delay(300);
    buttonHandlerSimplified();
  }
}

void reconditioningPhase() {
  if (xdataPortMode == 1) {
    xdataSerial.println("[warn]: reconditioning, the sensor gets hot - don't touch");
  }

  setStage("20");

  unsigned long reconBeginMillis = millis();
  delay(500);

  while (millis() - reconBeginMillis < 60000) {  //1 minute
    orangeLed();
    delay(100);
    bothLedOff();
    sensorBoomHandler();
    buttonHandlerSimplified();
    interfaceHandler();

    if (boomBroken()) {
      calibrationFailed("[err]: e220 - sensor boom error during reconditioning");
      return;
    }

    extHeaterHandler(true, reconditioningTemperature, extHeaterTemperatureValue);

    xdataLine("[warn]: extHeater T = ", extHeaterTemperatureValue, " C");
  }

  extHeaterHandler(false, 0, 0);

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: reconditioning done, heating off");
  }
}

void zeroHumidityCheck() {
  if (xdataPortMode == 1) {
    xdataSerial.println("[warn]: zero-humidity calibration, the sensor gets hot (no wind, RH<70%, T>0C)");
  }

  setStage("21");

  float dryCapacitance = 0;
  uint8_t measurementCount = 0;
  unsigned long measurementBeginMillis;

  buttonHandlerSimplified();

  readBoom();

  if (sensorBoomHumidityModuleError) {
    calibrationFailed("[err]: e221 - sensor boom error in zero-humidity measurement");
    return;
  }

  measurementBeginMillis = millis();
  // Between 115 and 135 C the dry capacitance hardly depends on the temperature, above that it rises quickly
  const float lowest = humidityCalibrationMeasurementTemperature - 13;
  float warmest = -100;                                                  // so far
  unsigned long warmerMillis = millis();                                 // when it last rose

  // 30 readings, about 13 s. The later ones count more, so that whatever is left on the sensor can evaporate
  while (measurementCount < 30) {
    buttonHandlerSimplified();
    sensorBoomHandler();
    extHeaterHandler(true, humidityCalibrationMeasurementTemperature, extHeaterTemperatureValue);
    interfaceHandler();

    if (boomBroken()) {
      calibrationFailed("[err]: e221 - sensor boom error in zero-humidity measurement");
      return;
    }

    xdataLine("[info]: Humidity module temperature = ", extHeaterTemperatureValue, " C");

    if (extHeaterTemperatureValue > warmest + 1 && extHeaterTemperatureValue <= lowest) {
      warmest = extHeaterTemperatureValue;
      warmerMillis = millis();
    }

    if (extHeaterTemperatureValue > lowest && extHeaterTemperatureValue < humidityCalibrationMeasurementTemperature + 7 && !sensorBoomHumidityModuleError) {
      orangeLed();
      delay(50);
      bothLedOff();

      measurementCount++;
      dryCapacitance += (humidityCapacitance - dryCapacitance) / (measurementCount < 10 ? measurementCount : 10);
      xdataLine("[info]: Dry sensor, pF = ", dryCapacitance);
    } else {
      orangeLed();
      delay(100);
      bothLedOff();
    }

    // Too cold and not getting any warmer for 40 s: strong wind, hard frost or a broken heater
    const bool stuck = extHeaterTemperatureValue <= lowest && millis() - warmerMillis > 40000;

    if (stuck || millis() - measurementBeginMillis > humidityCalibrationTimeout) {
      calibrationFailed(stuck ? "[err]: e222 - sensor does not get hot (wind, frost or broken heater)" : "[err]: e221 - calibration took too long (unstable air or a hardware fault)");
      return;
    }
  }

  extHeaterHandler(false, 0, 0);

  drySensorCapacitance = dryCapacitance;
  useDryCapacitance();

  xdataLine("drySensorCapacitance = ", drySensorCapacitance);
}


bool temperatureCheckError = false;   // set by temperatureCheck()
bool humidityCheckError    = false;   // set by humidityCheck()

// Factory-mode start-up self-checks. Factory (Vaisala) calibration now runs on both
// board families (RSM4x2 / RSM4x1 use it exclusively), so these are compiled for both.
#if defined(RSM4x4) || defined(RSM4x2)

// temperatureCheck - verifies the main and heater temperature sensors read consistent
// values (a healthy boom at rest reads almost the same on both). Runs at start-up only,
// on a cold boom; it is NOT re-runnable from Ground Control because by then the humidity
// check may have heated the sensor. A momentary post-power-on settling can briefly exceed
// the window, so it auto-retries up to 2 extra times before flagging an error.
void temperatureCheck() {
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Factory temperature CHECK...");
  }
  setStage("13");

  bool boomFault = false;
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (attempt > 1) delay(800);
    sensorBoomHandler();
    buttonHandlerSimplified();
    interfaceHandler();

    boomFault = sensorBoomMainTempError || extHeaterTemperatureFrequency <= 0;
    if (boomFault) continue;   // a single disturbed reading looks the same as a broken boom

    float diff = mainTemperatureValue - extHeaterTemperatureValue;
    if (diff < 0) diff = -diff;

    if (diff <= 3.0f) {
      temperatureCheckError = false;
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: temperature CHECK passed");
      }
      return;
    }

    if (xdataPortMode == 1) {
      xdataSerial.print("[warn]: temperature CHECK attempt "); xdataSerial.print(attempt);
      xdataLine("/3 - sensors differ by ", diff, " C (>3)");
    }
  }

  temperatureCheckError = true; calibrationError = true;  // light the red fault LED
  if (xdataPortMode == 1) {
    xdataSerial.println(boomFault ? "[err]: temperature CHECK - sensor boom error" : "[err]: temperature CHECK FAILED after 3 attempts (>3 C)");
  }
}

// humidityCheck - runs a one-minute reconditioning phase (heats the sensor to ~145 °C),
// then holds ~130 °C and verifies a bone-dry reading (< 4 %RH). Fails if the sensor never
// exceeds 115 °C within the minute (heater/boom problem) or if the dry reading is high.
// The reading is taken at the sensor's own temperature: there, room air is at most 1 %RH.
// Converted to the air temperature it would be the room humidity again, not a dry one.
// May be re-run from Ground Control. A weather station cleans its sensor with it. In frost and wind
// it may stay below 115 °C, which is no fault there as long as the heater warms the sensor by 50 °C.
void humidityCheck() {
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Factory humidity CHECK (reconditioning)...");
    xdataSerial.println("[warn]: Humidity module heating to ~145C - don't touch sensor");
  }
  setStage("22");

  unsigned long beginMillis = millis();
  unsigned long reached115Millis = 0;
  bool reached115 = false;
  delay(500);

  // Reconditioning at ~145 C. The dwell lasts 30 s measured FROM the moment the sensor
  // first exceeds 115 C; if it never reaches 115 C within 60 s of heating, the heater /
  // boom is faulty. NOTE: these are millis() budgets, and millis() is frozen while
  // getSensorBoomFreq() runs with interrupts disabled, so the real wall-clock time is
  // somewhat longer (markedly so on the slow F100).
  while (true) {
    orangeLed(); delay(100); bothLedOff();
    sensorBoomHandler();
    buttonHandlerSimplified();
    interfaceHandler();

    if (boomBroken()) {
      extHeaterHandler(false, 0, 0);
      humidityCheckError = true; calibrationError = true;  // light the red fault LED
      if (xdataPortMode == 1) {
        xdataSerial.println("[err]: humidity CHECK - sensor boom error during reconditioning");
      }
      return;
    }

    extHeaterHandler(true, 145, extHeaterTemperatureValue);

    if (!reached115 && extHeaterTemperatureValue > 115.0f) {
      reached115 = true;
      reached115Millis = millis();   // start the 30 s reconditioning dwell
    }

    xdataLine("[info]: humidity CHECK reconditioning = ", extHeaterTemperatureValue, " C");

    if (reached115) {
      if (millis() - reached115Millis >= 30000) break;   // 30 s dwell after reaching 115 C
    } else if (millis() - beginMillis >= 60000) {
      break;   // never reached 115 C -> fall through to the failure check below
    }
  }

  // Must have exceeded 115 °C, otherwise the heater/boom is faulty.
  if (!reached115) {
    extHeaterHandler(false, 0, 0);
    if (weatherStationMode && extHeaterTemperatureValue > mainTemperatureValue + 50.0f) return;
    humidityCheckError = true; calibrationError = true;  // light the red fault LED
    if (xdataPortMode == 1) {
      xdataSerial.println("[err]: humidity CHECK FAILED - sensor did not exceed 115C in 60 s");
    }
    return;
  }

  // Hold ~130 C and confirm a dry reading (< 4 %RH). The reading waits until the sensor has cooled down from
  // the reconditioning: between 115 and 135 C the dry capacitance hardly depends on the temperature, above that
  // it rises quickly.
  setStage("23");
  float rhSum = 0; int rhCount = 0;
  unsigned long holdBegin = millis();
  while (rhCount < 5 && millis() - holdBegin < 40000) {
    sensorBoomHandler();
    extHeaterHandler(true, 130, extHeaterTemperatureValue);
    buttonHandlerSimplified();
    interfaceHandler();

    const bool cooled = extHeaterTemperatureValue < 134.0f || millis() - holdBegin > 35000;
    if (extHeaterTemperatureValue > 115.0f && cooled && !sensorBoomHumidityModuleError) {
      rhSum += humidityAtSensor; rhCount++;
    }
    orangeLed(); delay(80); bothLedOff();
  }
  extHeaterHandler(false, 0, 0);

  float dryRH = (rhCount > 0) ? (rhSum / rhCount) : 100.0f;
  if (dryRH > 4.0f) {
    humidityCheckError = true; calibrationError = true;  // light the red fault LED
    xdataLine("[err]: humidity CHECK FAILED - dry reading ", dryRH, " %RH (>4)");
  } else {
    humidityCheckError = false;
    calibrationError = temperatureCheckError;   // a repeated check clears the fault of the previous one
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: humidity CHECK passed");
    }
  }
}
#endif

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void flightHeatingHandler() {
  // Thermal control only needs to run about once a second - the heater/PCB thermal time
  // constants are seconds long. Running it every scheduler loop (~100x/s) did a blocking
  // thermistor read and printed three log lines each time, which flooded the link and
  // slowed the loop enough to starve GPS reads and destabilise the clock.
  static unsigned long _lastHeat = 0;
  if (millis() - _lastHeat < 1000UL) return;
  _lastHeat = millis();

  // After the flight there is nothing left to keep warm and dry, the battery has to last until the sonde is found
  if (hasLanded) {
    referenceHeaterOff();
    extHeaterHandler(false, 0, 0);
    return;
  }

  // Heaters power optimisation (heatersPowerOptimisation) - descent-only stages.
  // Right after burst the sonde falls fast through thin air and the airflow strips heat
  // away faster than the heaters can supply it, so holding full targets only wastes battery:
  //   stage 2 - descent above 18 m/s: reference target -6 C, humidity module heater off
  //   stage 1 - descent above 14 m/s: reference target -3 C
  //   stage 0 - slower descent (or ascent / option off): normal heating, nothing altered
  // Normal heating re-enters automatically as the fall slows; 1 m/s of hysteresis on the
  // way down so GPS vertical-velocity noise does not toggle the stages every second.
  static uint8_t heaterOptStage = 0;
  if (heatersPowerOptimisation && burstDetected) {
    float descentRate = -vVCalc;  // vVCalc is negative while falling
    if (descentRate > 18) {
      heaterOptStage = 2;
    } else if (heaterOptStage == 2 && descentRate < 17) {
      heaterOptStage = (descentRate > 14) ? 1 : 0;
    } else if (heaterOptStage == 0 && descentRate > 14) {
      heaterOptStage = 1;
    } else if (heaterOptStage == 1 && descentRate < 13) {
      heaterOptStage = 0;
    }
  } else {
    heaterOptStage = 0;
  }

  if (referenceHeating) {
    // power optimisation stages lower the target during a fast fall after burst
    referenceHeaterTarget = referenceAreaTargetTemperature - ((heaterOptStage == 2) ? 6.0f : (heaterOptStage == 1) ? 3.0f : 0.0f);
    referenceHeaterControl();

    if (xdataPortMode == 1) {
      xdataSerial.print("[info]: RefHeat T=");
      xdataPrint(readThermistorTemp());
      xdataSerial.print(" power=");
      xdataSerial.print(referenceHeaterStatus);
      xdataSerial.print("/3");
      if (heaterOptStage > 0) {
        xdataSerial.print(" optStage=");
        xdataSerial.print(heaterOptStage);
      }
      xdataSerial.println();
    }
  }

  //humidity module heating algorithm - target is air_temp+offset, more heating only magnifies the sensor's zero error;
  //at power optimisation stage 2 (descent above 18 m/s after burst) the module heater is switched off entirely
  //without a working sensor there is nothing to regulate by, extHeaterHandler() then switches the heater off
  if (humidityModuleHeating) {
    if (heaterOptStage == 2) {
      extHeaterHandler(false, 0, 0);
    } else if (extHeaterTemperatureValue < humidityModuleHeatingTemperatureThreshold) {
      extHeaterHandler(true, mainTemperatureValue + defrostingOffset, extHeaterTemperatureValue);
    } else {
      extHeaterHandler(false, 0, 0);
    }
  }
}

// MCU die temperature from the STM32 internal temperature sensor (both boards).
// The two STM32 families behave very differently, so each is handled correctly:
//   * STM32L4 (RSM4x4): the sensor voltage RISES with temperature (positive slope) and
//     the chip ships with two factory calibration points (TS_CAL1 @30C, TS_CAL2 @130C,
//     both taken at VDDA = 3.0 V). We interpolate between them and normalise the live
//     reading to that 3.0 V reference via VREFINT - this is the accurate, no-guess method.
//   * STM32F1 (RSM4x2): no factory cal; the sensor voltage FALLS with temperature, so we
//     use the classic (V25 - Vsense)/avg_slope formula with cpuTempSensorVoltageAt25degC.
// Falls back to the board-temperature proxy if the internal channel is not exposed.
float readMcuTemperature() {
#if defined(ATEMP)
  float tsRaw = (float)analogRead(ATEMP);
  #if defined(RSM4x4) && defined(TEMPSENSOR_CAL1_ADDR) && defined(TEMPSENSOR_CAL2_ADDR)
    const uint16_t c1 = *TEMPSENSOR_CAL1_ADDR;
    const uint16_t c2 = *TEMPSENSOR_CAL2_ADDR;
    if (c2 == c1) return (float)readAvgIntTemp();
    #if defined(AVREF) && defined(VREFINT_CAL_ADDR)
      uint32_t vrefRaw = analogRead(AVREF);
      if (vrefRaw > 0) tsRaw = tsRaw * (float)(*VREFINT_CAL_ADDR) / (float)vrefRaw;  // normalise to the 3.0 V cal supply
    #endif
    return (float)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) * (tsRaw - (float)c1) / (float)(c2 - c1) + (float)TEMPSENSOR_CAL1_TEMP;
  #else
    float vSense = (tsRaw / 1024.0f) * 3.0f;   // F100: 10-bit ADC, regulated 3.0 V
    return (cpuTempSensorVoltageAt25degC - vSense) / 0.0043f + 25.0f;  // negative slope
  #endif
#else
  return (float)readAvgIntTemp();   // internal channel not exposed by the core for this variant
#endif
}

int readAvgIntTemp() {
  float radioTemp = readRadioTemp();
  float thermistorTemp = readThermistorTemp();

  if (fabsf(radioTemp) > 120) {  //in case of error
    radioTemp = thermistorTemp;
  } else if (fabsf(thermistorTemp) > 150) {
    thermistorTemp = radioTemp;
  }

  float sum = radioTemp + thermistorTemp;
  int count = 2;

  if (pressureMode == 1 && !rpm411Error) {
    sum += rpm411InternalTemperature;
    count++;
  }

#if defined(ATEMP)
  // Include the MCU die temperature in the board-temperature average (it sits in the same
  // enclosure and tracks the PCB closely). Guarded by ATEMP so readMcuTemperature() never
  // falls back to readAvgIntTemp() here, which would recurse.
  float mcuTemp = readMcuTemperature();
  if (fabsf(mcuTemp) < 150) { sum += mcuTemp; count++; }
#endif

  return roundToInt(sum / count);
}

void generateSi4032FmTone(unsigned int toneFrequency, unsigned int lengthMs) {
  // Calculate the tone period in microseconds
  unsigned int tonePeriodMicroseconds = 1000000 / toneFrequency;

  // Get the start time in milliseconds
  unsigned long toneBeginTime = millis();

  // Generate the tone for the specified duration
  while (millis() - toneBeginTime < lengthMs) {
    writeRegister(0x72, 0x00);
    writeRegister(0x73, 0x0F);
    delayMicroseconds(tonePeriodMicroseconds / 2);  //these frequencies will differ slightly according to CPU speed et.c (APRS tone generation has different delays between rsm4x2 and rsm4x4 but here it isn't needed that much)
    writeRegister(0x72, 0x00);
    writeRegister(0x73, 0x00);
    delayMicroseconds(tonePeriodMicroseconds / 2);
    feedWatchdog();
  }
}

void foxHuntMiscHandler() {
  buttonHandlerSimplified();
#ifdef RSM4x4
  xdataCmdDrain();   // the way back from here for Ground Control: the settings
#endif
  float vBat = readBatteryVoltage();
  if (vBat < vBatWarnValue) {
    orangeLed();
    delay(1000);
    bothLedOff();
  } else {
    greenLed();
    delay(50);
    bothLedOff();
  }

  if (batteryEmpty()) hardwarePowerShutdown();
}

void foxHuntModeLoop() {
#ifdef RSM4x4
  sensorBoomEnable = false;   // no commands that measure or heat
#endif
  setRadioPower(foxHuntRadioPower);
  for (;;) {
    foxHuntMiscHandler();

    if (foxHuntFmMelody) {
      setRadioModulation(2);                          //FSK modulation
      setRadioFrequency((foxHuntFrequency - 0.003f));  //its lower due to the deviation in FSK adding 0.002MHz when the signal is in total 10kHz wide
      radioEnableTx();
      for (int i = 0; i < 7; i++) {
        generateSi4032FmTone(330, 750);
        generateSi4032FmTone(392, 750);
        generateSi4032FmTone(523, 750);
        generateSi4032FmTone(784, 1500);

        buttonHandlerSimplified();
      }
      radioDisableTx();
    }

    foxHuntMiscHandler();
    delay(foxHuntTransmissionDelay);  //blocking delay, it doesn't have to be advanced, it justs plays melodies to find it :)
    foxHuntMiscHandler();

    if (foxHuntCwTone) {
      setRadioModulation(0);  // CW modulation
      setRadioFrequency(foxHuntFrequency);
      radioEnableTx();
      delay(10000);
      radioDisableTx();
    }

    foxHuntMiscHandler();
    delay(foxHuntTransmissionDelay);
    foxHuntMiscHandler();

    if (foxHuntMorseMarker) {
      char battery[20];
      snprintf(g_txScratch.text, sizeof(g_txScratch.text), "%s Vb=%s", foxMorseMsg, floatToText(battery, readBatteryVoltage(), 2));

      setRadioModulation(0);
      setRadioFrequency(foxHuntFrequency);
      transmitMorseString(g_txScratch.text, morseUnitTime);
      radioDisableTx();
    }

    foxHuntMiscHandler();
    delay(foxHuntTransmissionDelay);
    foxHuntMiscHandler();

    if (foxHuntLowVoltageAdditionalMarker && readBatteryVoltage() < vBatWarnValue) {
      char battery[20];
      snprintf(g_txScratch.text, sizeof(g_txScratch.text), "%s L_Vb=%s", foxMorseMsgVbat, floatToText(battery, readBatteryVoltage(), 2));  //L_Vb = Low Voltage. Battery voltage =

      setRadioModulation(0);
      setRadioFrequency(foxHuntFrequency);
      transmitMorseString(g_txScratch.text, morseUnitTime);
      radioDisableTx();
    }

    foxHuntMiscHandler();
    delay(foxHuntTransmissionDelay);
    foxHuntMiscHandler();
  }
}

// ---- Weather station mode (Section 10b of CONFIG.h) ----

// Averages the altitude over two minutes of good fixes and switches the receiver off, the station
// does not move. Only the altitude: its error shows in the pressure, 1 hPa per 8 m, while an APRS
// position is not finer than 18 m anyway.
static void stationPosition() {
  static float    altitude = 0;
  static uint16_t fixes = 0;
  static uint32_t since = 0;

  if (gpsOperationMode == 0) return;
  gpsHandler();
  if (gpsDeceived) fixes = 0;                // begin again, two places have no average
  if (gpsDeceived || !gpsAltFresh || !gps.gnssFixOK || gps.fixType != 3 || gpsSats < 5) return;
  if (fixes == 0) since = realMillis();
  altitude += (gpsAlt - altitude) / ++fixes;
  if (realMillis() - since < 120000UL) return;

  gpsAlt = altitude;
  gpsOperationMode = 0;
  shutdownGPS();
}

// Heats the humidity sensor to clean it, if it is time to. Called right after a report, so that
// the boom has the whole interval to cool down.
static void stationCleaning() {
  static uint16_t wet = 0;     // minutes above 97 %RH, those above 102 %RH count six times
  static uint8_t  pause = 1;   // least time to the next attempt to dry the sensor, h

  const float   rh      = stationMinute.rawHumidity.get();
  const uint8_t minutes = min(stationReportInterval / 60, 60);
  if (rh > 97.0f) {
    wet = min(wet + (rh > 102.0f ? 6 * minutes : minutes), 1000);
  } else if (rh < 95.0f) {
    wet = 0;
    pause = 1;
  }

  if (stationReconditioningHours == 0 || !sensorBoomEnable || !humidityModuleEnable || sensorBoomFault || vBatWarn) return;
  const uint32_t hours  = (realMillis() - stationCleanedAt) / 3600000UL;
  const bool     soaked = wet >= 180 && hours >= pause;
  if (!soaked && hours < stationReconditioningHours) return;

  if (soaked && pause < 8) pause *= 2;
  wet = 0;
  if (FACTORY_CAL_ACTIVE) {
    humidityCheck();
  } else {
    const bool before = calibrationError;   // if it fails, the previous zero stays good
    zeroHumidityCheck();
    calibrationError = before;
    keepCalibration();
  }
  stationCleanedAt = realMillis();
}

// Never returns.
void weatherStationLoop() {
  const bool     onCable  = xdataPortMode == 1 || xdataPortMode == 4;      // somebody may be reading: measure all the time
  const uint16_t interval = xdataPortMode == 4 ? xdataListInterval : 3000; // time between two lines or frames, ms
  const uint8_t  passes   = (interval + 999) / 1000;                       // measurements in that time, at least one per second
  const uint32_t started  = realMillis();
  uint32_t random = HAL_GetUIDw0() ^ HAL_GetUIDw1() ^ HAL_GetUIDw2();      // different in every sonde
  uint32_t due = realMillis() + 60000UL;                                   // time of the next report
  uint32_t lastFlash = 0;
  uint8_t  passNum = passes;                                               // the first line at once
  bool     first = true;

  stationCleanedAt = realMillis();           // the start-up check has just done it
  // A station has to work for months with nobody around. Only this loop and the procedures that
  // look at the button feed its watchdog, so it also ends a wait that never finishes.
  startWatchdog();

  for (;;) {
    const uint32_t begin = realMillis();
    const int32_t  left  = due - begin;

    IWDG->KR = 0xAAAA;
    stationPosition();
    setStage(stationPositionKnown() ? "71" : "70");
    if (boomSettled(300)) stationCooling = false;

    if (onCable || left < 120000L) {
      sensorBoomHandler();
      pressureHandler();
      flightHeatingHandler();
      if (left < 60000L) {
        if (airTemperatureValid()) stationMinute.temperature.add(mainTemperatureValue);
        if (pressureMeasured())    stationMinute.pressure.add(pressureValue);
        if (humidityValid()) {
          stationMinute.humidity.add(humidityValue);
          stationMinute.rawHumidity.add(humidityRawValue);
        }
      }
    } else {
      referenceHeaterOff();
      extHeaterHandler(false, 0, 0);
    }

    if (left <= 0) {
      // Indoors or with a jammed GPS the position may never be known: the station does without it then
      if (stationPositionKnown() || begin - started >= stationReportInterval * 1000UL) {
        aprsTx();
        stationCleaning();
        random = random * 1103515245UL + 12345UL;
        due += stationReportInterval * 1000UL + (random >> 8) % (2000UL * stationReportSpread + 1) - 1000UL * stationReportSpread;
        // The first report shows that the radio works, but the boom is still warm from the start-up check.
        // Send the second one as soon as it can be complete.
        const uint32_t complete = stationHeatedAt + 360000UL;
        if (first && stationCooling && (int32_t)(due - complete) > 0) due = complete;
        first = false;
      }
      stationMinute = {};
      if ((int32_t)(due - realMillis()) < 60000L) due = realMillis() + 60000UL;   // a full minute of samples first
    }

    if (++passNum >= passes) {
      passNum = 0;
      interfaceHandler();
    }

    deviceStatusHandler();                   // finds the faults
    if (ledStatusEnable && (lastFlash == 0 || begin - lastFlash >= 30000UL)) {
      lastFlash = begin;
      if (err) redLed();
      else if (stationPositionKnown()) greenLed();
      else orangeLed();
      delay(100);
      bothLedOff();
    }
    powerHandler();
    autoResetHandler();

    do {
      buttonHandler();
      xdataCmdDrain();
      delay(10);
    } while (realMillis() - begin < interval / passes);
  }
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void humidityModuleHeaterPowerControl(unsigned int heaterPower) {  //0 - OFF, 1-255 - only low power heater PWM, 256-500 - low power heater at max and high power heater PWM-controlled
  extHeaterPwmStatus = heaterPower;

  if (xdataPortMode == 1) {
    xdataSerial.print("[info]: extHeater pwr ");
    xdataSerial.print(heaterPower);
    xdataSerial.println("/500");
  }

#ifdef RSM4x4
  NfcPause pause;                 // one of the two outputs below uses the same timer
#endif
  if (heaterPower == 0) {
    analogWrite(HEAT_HUM1, 0);
    analogWrite(HEAT_HUM2, 0);
    digitalWrite(HEAT_HUM1, LOW);
    digitalWrite(HEAT_HUM2, LOW);
  } else if (heaterPower >= 1 && heaterPower <= 255) {
    analogWrite(HEAT_HUM1, 0);
    digitalWrite(HEAT_HUM1, LOW);

    analogWrite(HEAT_HUM2, heaterPower);
  } else if (heaterPower >= 256 && heaterPower < 500) {
    analogWrite(HEAT_HUM1, (heaterPower - 255));

    analogWrite(HEAT_HUM2, 255);
    digitalWrite(HEAT_HUM2, HIGH);
  } else if (heaterPower == 500) {
    analogWrite(HEAT_HUM1, 255);
    analogWrite(HEAT_HUM2, 255);
    digitalWrite(HEAT_HUM1, HIGH);
    digitalWrite(HEAT_HUM2, HIGH);
  } else {
    analogWrite(HEAT_HUM1, 0);
    analogWrite(HEAT_HUM2, 0);
    digitalWrite(HEAT_HUM1, LOW);
    digitalWrite(HEAT_HUM2, LOW);
  }
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void gpsQuietMode() {
#ifdef RSM4x4
    SoundingPause quiet;              // its frames go out whenever the program waits, also here
#endif
    if (xdataPortMode == 1) xdataSerial.println(F("[info]: Entering GPS Quiet Mode"));

    setStage("31");

    unsigned long startQuietMillis = millis();
    unsigned long fixHeldSince = 0;   // millis() when the current continuous fix began (0 = no fix yet)

    // Stay quiet until it is cancelled or the overall silence window elapses. Normally we
    // leave once a fix is acquired (gpsSats >= 4), but improvedGpsHoldAfterFix keeps us
    // quiet for that much longer after the fix so it can settle and gather more satellites
    // before the radio resumes. Losing the fix restarts that hold.
    while ((millis() - startQuietMillis < radioSilenceDuration) && !cancelGpsImprovement) {

        if (gpsSats >= 4) {
            if (fixHeldSince == 0) {
                fixHeldSince = millis();
                if (improvedGpsHoldAfterFix > 0 && xdataPortMode == 1) {
                    xdataSerial.print(F("[info]: fix acquired, holding quiet "));
                    xdataSerial.print(improvedGpsHoldAfterFix / 1000);
                    xdataSerial.println(F("s more"));
                }
            }
            if (millis() - fixHeldSince >= improvedGpsHoldAfterFix) break;   // fix held long enough
        } else {
            fixHeldSince = 0;   // no fix (or lost it) - restart the post-fix hold
        }

        if (sensorBoomFault || calibrationError || rpm411Error || vBatWarn || settingsDamaged()) {
          redLed();
        } else {
          orangeLed();
        }

        // Run handlers to keep system responsive
        gpsHandler();
        ozoneHandler();
        buttonHandler();
        interfaceHandler();
        sensorBoomHandler();
        flightHeatingHandler();
        pressureHandler();
    }

    if (gpsSats >= 4) setStage("32");

    if (xdataPortMode == 1) xdataSerial.println(F("[info]: Exiting GPS Quiet Mode"));
}

static void sch_tickTime() {
  const uint32_t now = realMillis();
  sch_sysMs += now - sch_lastMillis;
  sch_lastMillis = now;
  // It runs on past midnight. Long before it overflows, take the whole days off, at a moment
  // when no slot is due.
  if (sch_sysMs >= 2 * 86400000UL + 2500UL) {
    sch_sysMs %= 86400000UL;
    sch_nextPipMs = sch_nextHorusV3Ms = sch_nextHorusMs =
    sch_nextAprsMs = sch_nextRttyMs = sch_nextMorseMs = 0;
  }
}

static unsigned long sch_nextSlot(unsigned long nowMs, uint16_t periodSec, uint16_t offsetSec) {
  if (periodSec == 0) return 0xFFFFFFFFUL;
  const unsigned long pMs = (unsigned long)periodSec * 1000UL;
  const unsigned long oMs = (unsigned long)offsetSec * 1000UL;
  unsigned long base = (nowMs >= oMs) ? (nowMs - oMs) : 0UL;
  unsigned long next = (base / pMs) * pMs + oMs;
  if (next <= nowMs) next += pMs;
  return next;
}

// NOTE on minimum spacing: after a mode transmits we reschedule it to the plain next
// grid slot (sch_nextSlot). We used to push that slot a whole period forward whenever
// it fell less than half a period after the *current time*, to avoid a double-fire.
// But "current time" is measured after the transmission, so a long TX - or a second
// mode sharing the same slot pushing the clock forward - made a perfectly valid next
// slot look "too close" and got skipped, dropping roughly every other transmission.
// The real double-fire case (a GPS clock jump landing a slot right after a TX) is
// already caught by the millis()-based minimum-interval guard in checkMode below,
// which is immune to clock adjustments, so no schedule-time skipping is needed.

// Milliseconds from now until the nearest enabled scheduled transmission. Returns
// 0xFFFFFFFF when nothing is scheduled. Used by long blocking work (the data recorder)
// to check, with a fresh clock tick, whether a slot is close enough that it should hold
// off / yield rather than overrun it.
unsigned long sch_msToNextTx() {
  sch_tickTime();
  unsigned long nearest = 0xFFFFFFFFUL;
  auto f = [&](bool en, unsigned long nxt) {
    if (en && nxt != 0 && nxt != 0xFFFFFFFFUL && nxt < nearest) nearest = nxt;
  };
  f(pipEnable,     sch_nextPipMs);
  f(horusV3Enable, sch_nextHorusV3Ms);
  #ifdef RSM4x4
  f(horusEnable,   sch_nextHorusMs);
  #endif
  f(aprsEnable,    sch_nextAprsMs);
  #ifdef RSM4x4
  f(rttyEnable,    sch_nextRttyMs);
  #endif
  f(morseEnable,   sch_nextMorseMs);
  if (nearest == 0xFFFFFFFFUL) return 0xFFFFFFFFUL;
  return (nearest > sch_sysMs) ? (nearest - sch_sysMs) : 0UL;
}

static void sch_syncGps() {
  // The clock depends on valid GPS *time*, not on the position sat count: a transmission
  // briefly desensitises the receiver so the first read after it can momentarily show 0
  // sats while the UTC time is still perfectly valid. Keying sync-lost off sat count made
  // that transient drop the clock. So we only drop sync if the time itself goes invalid or
  // stale. Age tolerance is 6 s because one transmission blocks for up to ~4-5 s with no
  // read; the clock free-runs accurately on millis() meanwhile.
  if (!gps.time.isValid() || gps.time.age() > 6000) {
    if (sch_gpsSynced && xdataPortMode == 1)
      xdataSerial.println(F("[sch]: GPS sync lost"));
    sch_gpsSynced = false;
    return;
  }

  // Sub-second-precise GPS time of day, in ms. The whole-second UTC is refined by the
  // NAV-PVT/NAV-TIMEUTC nanosecond fraction, then extrapolated from the fix epoch to NOW
  // by adding the fix age (the fix may be up to a second or two old between reads). This
  // is what makes a genuine sub-second clock lock possible - the old code only had
  // whole-second time, so slots could never land closer than +/-1 s.
  long gpsTodMs =
      (long)gps.time.hour()   * 3600000L +
      (long)gps.time.minute() * 60000L   +
      (long)gps.time.second() * 1000L    +
      gps.timeNano / 1000000L +                  // ns -> ms (signed sub-second fraction)
      (long)gps.time.age();                      // extrapolate from fix epoch to now
  while (gpsTodMs < 0)          gpsTodMs += 86400000L;
  while (gpsTodMs >= 86400000L) gpsTodMs -= 86400000L;

  static long     latest = -86400000L;      // see below
  static uint32_t latestSince = 0;

  if (!sch_everSeeded) {
    // First fix ever: seed the scheduler clock straight to the GPS time-of-day. Seeding
    // absolutely (rather than applying the full diff against the tiny since-boot value)
    // keeps sch_sysMs small and correct. Applying that first diff used to underflow the
    // unsigned counter past zero; because 2^32 ms is not a whole number of days, the
    // time-of-day reading then stayed corrupted and the clock looped forever issuing
    // ~25,000,000 ms "large adj" corrections, wrecking the TX schedule.
    sch_sysMs = gpsTodMs;
    sch_nextPipMs = sch_nextHorusV3Ms = sch_nextHorusMs =
    sch_nextAprsMs = sch_nextRttyMs = sch_nextMorseMs = 0;
    latestSince    = sch_lastMillis;
    sch_everSeeded = true;
    sch_gpsSynced  = true;
    if (xdataPortMode == 1) {
      xdataSerial.print(F("[sch]: GPS synced UTC "));
      if (gps.time.hour()   < 10) xdataSerial.print('0'); xdataSerial.print(gps.time.hour());   xdataSerial.print(':');
      if (gps.time.minute() < 10) xdataSerial.print('0'); xdataSerial.print(gps.time.minute()); xdataSerial.print(':');
      if (gps.time.second() < 10) xdataSerial.print('0'); xdataSerial.println(gps.time.second());
    }
    return;
  }

  // Already seeded once. This path also handles re-acquisition after a GPS loss: while the
  // fix was gone the clock free-ran on the MCU millis() timer, so apply only an incremental
  // correction. sch_sysMs is already large, so it cannot underflow here.
  long diffMs = (long)gpsTodMs - (long)(sch_sysMs % 86400000UL);
  if (diffMs >  43200000L) diffMs -= 86400000L;
  if (diffMs < -43200000L) diffMs += 86400000L;

  // A solution waits in the serial buffer until it is read, up to half a second while the sensors
  // are measured, and its age counts only from then. The time computed above can therefore be late,
  // but never early: the clock is put forward at once, and back only after a minute in which it was
  // ahead of every solution. 'latest' is the most advanced of them, relative to the clock.
  long adjust = 0;
  latest = max(latest, diffMs);
  if (diffMs > 0 || sch_lastMillis - latestSince > 60000UL) {
    adjust      = latest;
    sch_sysMs  += adjust;
    latest      = -86400000L;
    latestSince = sch_lastMillis;
  }

  if (labs(adjust) >= 2000) {
    sch_nextPipMs = sch_nextHorusV3Ms = sch_nextHorusMs =
    sch_nextAprsMs = sch_nextRttyMs = sch_nextMorseMs = 0;
    if (xdataPortMode == 1) {
      xdataSerial.print(F("[sch]: GPS large adj ")); xdataSerial.print(adjust);
      xdataSerial.println(F("ms -> rescheduled"));
    }
  }

  if (!sch_gpsSynced) {
    // GPS came back after a dropout - just note it; the clock kept running on the MCU.
    sch_gpsSynced = true;
    if (xdataPortMode == 1) {
      xdataSerial.print(F("[sch]: GPS resynced UTC "));
      if (gps.time.hour()   < 10) xdataSerial.print('0'); xdataSerial.print(gps.time.hour());   xdataSerial.print(':');
      if (gps.time.minute() < 10) xdataSerial.print('0'); xdataSerial.print(gps.time.minute()); xdataSerial.print(':');
      if (gps.time.second() < 10) xdataSerial.print('0'); xdataSerial.println(gps.time.second());
    }
  }
}

void schedulerInit() {
  sch_lastMillis = realMillis();
  sch_sysMs      = 0;
  sch_gpsSynced  = false;
  sch_everSeeded = false;
  sch_nextPipMs = sch_nextHorusV3Ms = sch_nextHorusMs =
  sch_nextAprsMs = sch_nextRttyMs = sch_nextMorseMs = 0;
  sch_lastSensorBoom = sch_lastPressure = sch_lastInterface = 0;
  sch_lastGps = sch_lastOzone = 0;

  // Select simple fast-TX mode from the shortest enabled DATA-mode interval. Pip is not a
  // data packet (it is a tiny beacon burst), so a short Pip interval alone does not switch
  // the whole sonde into fast mode - but Pip is still sent each cycle when fast mode is on.
  uint16_t fastIv = 0xFFFF;
  if (horusV3Enable && horusV3TimeSyncSeconds < FAST_TX_MIN_SYNC_SECONDS && horusV3TimeSyncSeconds < fastIv) fastIv = horusV3TimeSyncSeconds;
  if (horusEnable   && horusTimeSyncSeconds   < FAST_TX_MIN_SYNC_SECONDS && horusTimeSyncSeconds   < fastIv) fastIv = horusTimeSyncSeconds;
  if (aprsEnable    && aprsTimeSyncSeconds    < FAST_TX_MIN_SYNC_SECONDS && aprsTimeSyncSeconds    < fastIv) fastIv = aprsTimeSyncSeconds;
  if (rttyEnable    && rttyTimeSyncSeconds    < FAST_TX_MIN_SYNC_SECONDS && rttyTimeSyncSeconds    < fastIv) fastIv = rttyTimeSyncSeconds;
  if (morseEnable   && morseTimeSyncSeconds   < FAST_TX_MIN_SYNC_SECONDS && morseTimeSyncSeconds   < fastIv) fastIv = morseTimeSyncSeconds;
  fastTxMode    = (fastIv != 0xFFFF);
  fastTxDelayMs = fastTxMode ? ((unsigned long)fastIv * 1000UL) : 0;

  if (xdataPortMode == 1 && fastTxMode) {
    xdataSerial.print(F("[sch]: simple fast-TX mode - delay "));
    xdataSerial.print(fastTxDelayMs);
    xdataSerial.println(F(" ms between cycles, no GPS-clock sync"));
  }
}

// Power saving of the sensor boom: time for a reading between the transmissions? The heater of the
// humidity module needs one every 30 s to hold its temperature.
static bool boomReadingDue() {
  const unsigned long age = millis() - sch_lastSensorBoom;
  return age >= sensorBoomPowerSavingInterval || (age >= 30000UL && humidityModuleHeating && !hasLanded);
}

void schedulerLoop() {

  if (xdataPortMode == 1) {
    static unsigned long _hbMs = 0;
    if (millis() - _hbMs >= 60000UL) {
      _hbMs = millis();
      xdataSerial.print(F("[info]: up="));
      xdataSerial.print(millis() / 60000UL);
      xdataSerial.print(F("m sats="));
      xdataSerial.print(gpsSats);
      // gpsRd = seconds since the full gpsHandler() last ran (starvation check),
      // tAge = seconds since the last decoded UBX time (data-flow check).
      xdataSerial.print(F(" gpsRd="));
      xdataSerial.print((millis() - sch_lastGps) / 1000UL);
      xdataSerial.print(F(" tAge="));
      xdataSerial.print(gps.time.isValid() ? (gps.time.age() / 1000UL) : 9999UL);
      xdataSerial.print(F(" bat="));
      xdataPrint(readBatteryVoltage());
      xdataSerial.print(F("V T="));
      xdataPrint(mainTemperatureValue, 1);
      xdataSerial.print(F("C H="));
      xdataPrint(humidityValue, 1);
      if (err) {
        xdataSerial.print(F("% ERR"));
        if (sensorBoomFault)  xdataSerial.print(F(" sensorBoom"));
        if (calibrationError) xdataSerial.print(F(" calibration"));
        if (rpm411Error)      xdataSerial.print(F(" rpm411"));
        if (settingsDamaged()) xdataSerial.print(F(" settings"));
        if (vBatWarn)         xdataSerial.print(F(" vBat"));
        xdataSerial.println();
      } else {
        xdataSerial.println(F("% OK"));
      }
      serialStatusHandler();
    }
  }

  sch_tickTime();
  sch_syncGps();

  // Only enter the (blocking) radio-quiet acquisition mode if the sat count stays low for
  // a few seconds - not on the momentary 0-sat glitch right after a transmission, which
  // recovers within a read or two and must not disrupt the schedule.
  static unsigned long _lowSatsSince = 0;
  if (gpsSats < 4) { if (_lowSatsSince == 0) _lowSatsSince = millis(); }
  else _lowSatsSince = 0;
  bool sustainedLowSats = (_lowSatsSince != 0 && (millis() - _lowSatsSince) > 3000UL);

  // Never enter radio-quiet acquisition when the GPS is disabled (mode 0): there is no
  // receiver to acquire, gpsSats simply stays 0, so without this the sonde would sit in
  // quiet mode for the whole radioSilenceDuration - silencing the radio and holding the
  // status LED orange - when it should just run normally and show green (if no errors).
  // When the silence ends without a fix, the sonde transmits for just as long before the next one.
  // It has to be heard even if it never gets a fix (jamming, a broken receiver).
  static bool          _quietFailed = false;
  static unsigned long _quietEnded  = 0;
  if (_quietFailed && millis() - _quietEnded > radioSilenceDuration) _quietFailed = false;

  if (improvedGpsPerformance && gpsOperationMode != 0 && !cancelGpsImprovement && sustainedLowSats && !_quietFailed) {
    gpsQuietMode();
    _quietFailed = gpsSats < 4;
    _quietEnded  = millis();
    sch_tickTime();
  }

#ifdef RSM4x4
  soundingAllowed = true;        // until the other modes transmit
#endif

  // ===== Simple fast-TX mode (no GPS-clock scheduling) =====
  // Refresh GPS + sensors, transmit every enabled mode back-to-back, then wait the
  // configured delay. Chosen when a data mode's interval is set below 5 s (see schedulerInit).
  if (fastTxMode) {
    gpsDropBacklog();                        // piled up during the previous transmissions

    if (sensorBoomEnable) {
      // Every cycle, unless boom power saving is on - then only every its interval.
      if (!sensorBoomPowerSaving || boomReadingDue()) {
        sensorBoomHandler(); sch_lastSensorBoom = millis();
      }
    }
    gpsHandler();        sch_lastGps = millis();   // after the boom, so a new solution is already waiting
    pressureHandler();   sch_lastPressure = millis();
    ozoneHandler();
    interfaceHandler();  sch_lastInterface = millis();   // keep $NFW telemetry / Ground Control alive

    #ifdef RSM4x4
    soundingAllowed = false;
    #endif
    if (pipEnable && pipTimeSyncSeconds > 0) { pipTx(); }
    if (horusV3Enable) { horusV3Tx(); }
    #ifdef RSM4x4
    if (horusEnable)   { horusTx();   }
    #endif
    if (aprsEnable)    { aprsTx();    }
    #ifdef RSM4x4
    if (rttyEnable)    { rttyTx();    }
    #endif
    if (morseEnable)   { morseTx();   }
    #ifdef RSM4x4
    soundingAllowed = true;
    #endif

    // Keep the essential periodic handlers running (same set the normal path runs).
    xdataCmdDrain();
    deviceStatusHandler();
    flightComputing();
    #ifdef RSM4x4
    lowAltitudeFastTx();
    #endif
    buttonHandler();
    powerHandler();
    initRecorderData();
    flightHeatingHandler();
    #ifdef RSM4x4
    ultraPowerSaveHandler();
    #endif
    autoResetHandler();

    if (fastTxDelayMs) delay(fastTxDelayMs);
    return;
  }

  unsigned long nowMs = sch_sysMs;
  if (pipEnable     && sch_nextPipMs     == 0) sch_nextPipMs     = sch_nextSlot(nowMs, pipTimeSyncSeconds,     pipTimeSyncOffsetSeconds);
  if (horusV3Enable && sch_nextHorusV3Ms == 0) sch_nextHorusV3Ms = sch_nextSlot(nowMs, horusV3TimeSyncSeconds, horusV3TimeSyncOffsetSeconds);
  #ifdef RSM4x4
  if (horusEnable   && sch_nextHorusMs   == 0) sch_nextHorusMs   = sch_nextSlot(nowMs, horusTimeSyncSeconds,   horusTimeSyncOffsetSeconds);
  #endif
  if (aprsEnable    && sch_nextAprsMs    == 0) sch_nextAprsMs    = sch_nextSlot(nowMs, aprsTimeSyncSeconds,    aprsTimeSyncOffsetSeconds);
  #ifdef RSM4x4
  if (rttyEnable    && sch_nextRttyMs    == 0) sch_nextRttyMs    = sch_nextSlot(nowMs, rttyTimeSyncSeconds,    rttyTimeSyncOffsetSeconds);
  #endif
  if (morseEnable   && sch_nextMorseMs   == 0) sch_nextMorseMs   = sch_nextSlot(nowMs, morseTimeSyncSeconds,   morseTimeSyncOffsetSeconds);

  unsigned long minToTxMs = 0xFFFFFFFFUL;
  {
    auto track = [&](bool en, unsigned long nxt) {
      if (!en || nxt == 0 || nxt == 0xFFFFFFFFUL) return;
      unsigned long d = (nxt > nowMs) ? (nxt - nowMs) : 0UL;
      if (d < minToTxMs) minToTxMs = d;
    };
    track(pipEnable,     sch_nextPipMs);
    track(horusV3Enable, sch_nextHorusV3Ms);
    #ifdef RSM4x4
    track(horusEnable,   sch_nextHorusMs);
    #endif
    track(aprsEnable,    sch_nextAprsMs);
    #ifdef RSM4x4
    track(rttyEnable,    sch_nextRttyMs);
    #endif
    track(morseEnable,   sch_nextMorseMs);
  }

  {
    unsigned long hw       = millis();
    unsigned long boomAge  = hw - sch_lastSensorBoom;
    unsigned long pressAge = hw - sch_lastPressure;
    unsigned long ifaceAge = hw - sch_lastInterface;

    const bool txImminent = (minToTxMs < 2000UL);
    const bool boomStale  = (boomAge  > 10000UL);
    const bool pressStale = (pressAge > 10000UL);
    const bool ifaceStale = (ifaceAge > 10000UL);

    // Two independent sensor-boom read policies:
    //   power saving OFF - CPU/freshness policy: read whenever there is spare time
    //     (between transmissions, as often as possible). If the scheduler has been too
    //     busy to do that, boomStale forces a read once the data is older than 10s.
    //   power saving ON  - energy policy: once before every slot, in the pre-TX wait below,
    //     and in between only when the data gets too old, see boomReadingDue().
    if (sensorBoomPowerSaving) {
      if (!txImminent && boomReadingDue()) {
        sensorBoomHandler();
        sch_lastSensorBoom = millis();
      }
    } else {
      if (!txImminent || boomStale) {
        sensorBoomHandler();
        sch_lastSensorBoom = millis();
      }
    }

    if (!txImminent || pressStale) {
      pressureHandler();
      sch_lastPressure = millis();
    }

    if ((!txImminent && ifaceAge > 3000UL) || ifaceStale) {
      interfaceHandler();
      sch_lastInterface = millis();
    }
  }

  // GPS (~1.2 s) and ozone (~1.15 s) are the two long blocking reads, and the data
  // recorder burst is even longer. Running any of them right before a scheduled slot is
  // what pushed transmissions a few seconds off time. Gate them like the sensor boom
  // above: while a TX is imminent, skip the long work so the dispatch below hits the
  // slot precisely, but a staleness fallback still forces the read so data never goes
  // cold. GPS keeps a short 2 s freshness floor (it drives the clock sync), and gets its full
  // read after 10 s, when the schedule leaves no free time at all; ozone uses
  // the "every 15 s if there is no spare time" rule, matching the Horus cadence.
  {
    const bool txImminent = (minToTxMs < 2500UL);
    const unsigned long hw2    = millis();
    const unsigned long gpsAge = hw2 - sch_lastGps;
    const unsigned long ozAge  = hw2 - sch_lastOzone;

    // The data recorder is the longest blocking job (several pages + a GPS/boom refresh
    // between each). Only begin a burst when the next scheduled transmission is clearly
    // far off, using a fresh clock tick rather than the stale minToTxMs computed above
    // (the sensor/pressure reads in between have already eaten into it).
    if (sch_msToNextTx() > 5000UL) {
      dataRecorderTx();   // dataRecorder on both boards (RSM4x4 + RSM4x2); self-gated by its own interval
    }

    // The full gpsHandler() is heavy: it runs GPSManagement() (which can send ACK-waited
    // tier/constellation config), polls, an ~800 ms read and a NAV-SAT drain - together
    // easily a few seconds. It must NEVER run right before a slot, or the transmission
    // lands seconds late. So run it only when no TX is imminent. When one is imminent but
    // the fix is getting stale, do only a quick non-blocking UART drain (no config, no
    // ACK waits, no long read) so position/time stay fresh without blocking the slot.
    if (!txImminent || gpsAge > 10000UL) {
      gpsHandler();
      sch_lastGps = millis();
    } else if (gpsOperationMode != 0 && gpsAge > 2000UL) {
      while (gpsSerial.available()) gps.encode((uint8_t)gpsSerial.read());
      // Publish what the drain decoded. Without this, a schedule dense enough to keep
      // txImminent true continuously (e.g. 10 s Horus slots + ~5 s transmissions + an
      // APRS collision shifting the phase) froze every gps* global indefinitely while
      // the parser itself stayed perfectly up to date.
      gpsCommitReadings();
    }

    if (!txImminent || ozAge > 15000UL) {
      ozoneHandler();     // returns immediately when xdataPortMode != 3
      sch_lastOzone = millis();
    }
  }
  xdataCmdDrain();
  deviceStatusHandler();
  flightComputing();
  #ifdef RSM4x4
  lowAltitudeFastTx();
  #endif
  buttonHandler();
  powerHandler();
  initRecorderData();
  flightHeatingHandler();
  #ifdef RSM4x4
  ultraPowerSaveHandler();
  #endif
  autoResetHandler();


  {
    sch_tickTime();
    nowMs = sch_sysMs;

    unsigned long nearestMs = 0xFFFFFFFFUL;
    auto findNearest = [&](bool en, unsigned long nxt) {
      if (!en || nxt == 0 || nxt == 0xFFFFFFFFUL) return;
      if (nxt < nearestMs) nearestMs = nxt;
    };
    findNearest(pipEnable,     sch_nextPipMs);
    findNearest(horusV3Enable, sch_nextHorusV3Ms);
    #ifdef RSM4x4
    findNearest(horusEnable,   sch_nextHorusMs);
    #endif
    findNearest(aprsEnable,    sch_nextAprsMs);
    #ifdef RSM4x4
    findNearest(rttyEnable,    sch_nextRttyMs);
    #endif
    findNearest(morseEnable,   sch_nextMorseMs);

    if (nearestMs != 0xFFFFFFFFUL && nearestMs > nowMs) {
      unsigned long toWait = nearestMs - nowMs;
      // Matches the 2500 ms gating window above: once the long reads are being skipped,
      // busy-wait precisely to the slot so the TX lands on time instead of a loop late.
      if (toWait < 2500UL) {
        if (xdataPortMode == 1) {
          xdataSerial.print(F("[sch]: pre-TX wait ")); xdataSerial.print(toWait); xdataSerial.println(F("ms"));
        }
        const unsigned long waitBegin = millis();
        bool refreshed = false;
        while (sch_sysMs < nearestMs) {
          sch_tickTime();
          if (millis() - waitBegin > toWait + 1500UL) break;
          // Keep draining the GPS UART through the wait so the streamed NAV-PVT keeps
          // gps.time fresh (a byte drain, not the full blocking gpsHandler()).
          if (gpsOperationMode != 0) { while (gpsSerial.available()) gps.encode((uint8_t)gpsSerial.read()); }
          // Do the packet prep DURING the wait, finishing before the slot, so the slot
          // itself just fires the radio. The sensors take about 0.6 s: read them once, as
          // late as that allows, so the dispatch below finds them fresh and the packet
          // carries the newest data. Keep Ground Control
          // alive by sending the $NFW frame (short) up to ~300 ms before the slot - without
          // this the interface froze for the whole wait. sch_tickTime() after each blocking
          // call keeps the slot maths honest.
          if (!refreshed && nearestMs > sch_sysMs + 700UL && nearestMs < sch_sysMs + 1300UL) {
            sensorBoomHandler(); sch_lastSensorBoom = millis();
            pressureHandler();   sch_lastPressure   = millis();
            sch_tickTime();
            refreshed = true;
          }
          if (nearestMs > sch_sysMs + 300UL && (millis() - sch_lastInterface) > 400UL) {
            interfaceHandler(); sch_lastInterface = millis(); sch_tickTime();
          }
          buttonHandler();
          yield();
        }
      }
    }
  }

#ifdef RSM4x4
  soundingAllowed = false;
#endif
  {
    bool anyDone;
    // When several modes share a slot they are sent back to back in this loop. Refresh
    // the sensor boom / pressure only once, before the first of them, instead of before
    // every transmission: a redundant boom read (which briefly disables interrupts) was
    // adding a couple of seconds between, e.g., the Horus and APRS packets of the same
    // slot, so APRS landed noticeably after its window.
    bool burstRefreshed = false;
    // With more to transmit than fits in the schedule, the next mode is already due when one ends.
    // Leave after 10 s in any case, to read the GPS and the sensors and to serve the button.
    const unsigned long burstBegin = millis();
    do {
      anyDone = false;
      sch_tickTime();
      nowMs = sch_sysMs;

      unsigned long pickMs  = 0xFFFFFFFFUL;
      int           pickIdx = -1;  // 0=pip 1=horusV3 2=horus 3=aprs 4=rtty 5=morse

      auto checkMode = [&](bool en, unsigned long &nxt, uint16_t per, uint16_t off, int idx) {
        if (!en || nxt == 0 || nxt == 0xFFFFFFFFUL) return;
        if (nowMs < nxt) return;
        // Minimum-interval guard, measured in millis() so it survives a GPS clock
        // re-alignment: never let a mode fire again less than half its period after its
        // last transmission STARTED (which would double-transmit, e.g. APRS at xx:00 and
        // again ~10 s later). Crucially we HOLD the slot here rather than skip it: leaving
        // nxt untouched lets the mode fire the instant the minimum spacing is met, one
        // loop later, so spacing is enforced without ever dropping a transmission. The
        // old code rescheduled to the next grid slot here, which is what made a mode
        // transmit only every second interval whenever this guard tripped.
        if (sch_lastTxHw[idx] != 0 && (millis() - sch_lastTxHw[idx]) < ((unsigned long)per * 500UL)) {
          return;
        }
        long overdue  = (long)(nowMs - nxt);
        long periodMs = (long)per * 1000L;
        // Two slots in a row are given up, not more: next to a mode that transmits for longer than
        // this one's period, its turn would never come.
        if (overdue >= periodMs && sch_skipped[idx] < 2) {
          sch_skipped[idx]++;
          if (xdataPortMode == 1) {
            xdataSerial.print(F("[sch]: skip (late ")); xdataSerial.print(overdue / 1000); xdataSerial.println(F("s)"));
          }
          nxt = sch_nextSlot(nowMs, per, off);
          anyDone = true;
        } else if (nxt < pickMs) {
          pickMs  = nxt;
          pickIdx = idx;
        }
      };

      checkMode(pipEnable,     sch_nextPipMs,     pipTimeSyncSeconds,     pipTimeSyncOffsetSeconds,     0);
      checkMode(horusV3Enable, sch_nextHorusV3Ms, horusV3TimeSyncSeconds, horusV3TimeSyncOffsetSeconds, 1);
      #ifdef RSM4x4
      checkMode(horusEnable,   sch_nextHorusMs,   horusTimeSyncSeconds,   horusTimeSyncOffsetSeconds,   2);
      #endif
      checkMode(aprsEnable,    sch_nextAprsMs,    aprsTimeSyncSeconds,    aprsTimeSyncOffsetSeconds,    3);
      #ifdef RSM4x4
      checkMode(rttyEnable,    sch_nextRttyMs,    rttyTimeSyncSeconds,    rttyTimeSyncOffsetSeconds,    4);
      #endif
      checkMode(morseEnable,   sch_nextMorseMs,   morseTimeSyncSeconds,   morseTimeSyncOffsetSeconds,   5);

      if (pickIdx >= 0) {
        if (!burstRefreshed) {
          if ((millis() - sch_lastSensorBoom) > 2000UL) {
            sensorBoomHandler(); sch_lastSensorBoom = millis();
          }
          if ((millis() - sch_lastPressure) > 2000UL) {
            pressureHandler(); sch_lastPressure = millis();
          }
          burstRefreshed = true;
        }

        if (xdataPortMode == 1) {
          const char* modeNames[] = {"PIP","HorusV3","HorusV2","APRS","RTTY","Morse"};
          xdataSerial.print(F("[sch]: TX ")); xdataSerial.println(modeNames[pickIdx]);
        }

        // Stamp the minimum-interval guard at the TX *start*, not after it. The guard
        // enforces spacing between transmission starts; stamping after a long TX (~5 s)
        // inflated the effective guard to TX-duration + half-period. With a short period
        // (e.g. 10 s Horus) that is nearly the whole period, so once an APRS collision
        // shifted the phase, every slot fired ~3 s late forever ("phase lock") and the
        // free window the scheduler needs to run the full gpsHandler() never came back -
        // GPS readings froze for good.
        sch_lastTxHw[pickIdx] = millis();
        sch_skipped[pickIdx]  = 0;

        switch (pickIdx) {
          case 0: pipTx();     sch_tickTime(); sch_nextPipMs     = sch_nextSlot(sch_sysMs, pipTimeSyncSeconds,     pipTimeSyncOffsetSeconds);     break;
          case 1: horusV3Tx(); sch_tickTime(); sch_nextHorusV3Ms = sch_nextSlot(sch_sysMs, horusV3TimeSyncSeconds, horusV3TimeSyncOffsetSeconds); break;
          #ifdef RSM4x4
          case 2: horusTx();   sch_tickTime(); sch_nextHorusMs   = sch_nextSlot(sch_sysMs, horusTimeSyncSeconds,   horusTimeSyncOffsetSeconds);   break;
          #endif
          case 3: aprsTx();    sch_tickTime(); sch_nextAprsMs    = sch_nextSlot(sch_sysMs, aprsTimeSyncSeconds,    aprsTimeSyncOffsetSeconds);    break;
          #ifdef RSM4x4
          case 4: rttyTx();    sch_tickTime(); sch_nextRttyMs    = sch_nextSlot(sch_sysMs, rttyTimeSyncSeconds,    rttyTimeSyncOffsetSeconds);    break;
          #endif
          case 5: morseTx();   sch_tickTime(); sch_nextMorseMs   = sch_nextSlot(sch_sysMs, morseTimeSyncSeconds,   morseTimeSyncOffsetSeconds);   break;
        }
        gpsDropBacklog();   // keeps the clock locked: old timestamps made it lurch

        if (xdataPortMode == 1) {
          const char* modeNames[] = {"PIP","HorusV3","HorusV2","APRS","RTTY","Morse"};
          xdataSerial.print(F("[sch]: done ")); xdataSerial.println(modeNames[pickIdx]);
        }
        anyDone = true;
      }

    } while (anyDone && millis() - burstBegin < 10000UL);
  }

#ifdef RSM4x4
  soundingAllowed = true;
#endif
  yield();      // with the sensors and the GPS switched off nothing above waits
}

// Answer to a command. The list of values (mode 4) stays free of any other text.
static void commandReply(const __FlashStringHelper* text) {
  if (xdataPortMode != 4) xdataSerial.println(text);
}

#ifdef RSM4x4
/* ---- The settings over the cable, see settings.h ----
   From Ground Control                          Answer of the sonde
     CMD:CFG?                                   $CFG|INFO|state|count|CRC-32 of all the values
                                                state: 0 = as compiled, 1 = saved ones, 2 = saved ones damaged
     CMD:CFGLIST                                $CFG|INFO..., $CFG|V|name|type|bytes|value|lowest|highest for each, $CFG|END.
                                                $CFG|ERR|BUSY while the humidity sensor is hot, its heater needs all the attention
     CMD:CFGOPEN                                $CFG|OPEN|CRC-32: the sonde stops its work and only takes the lines below.
                                                It ends with a restart, also if nothing comes for 10 s
     CMD:CFGSET|name|position|value*XX          $CFG|OK|name, or $CFG|ERR|name if it is out of the limits
     CMD:CFGSAVE*XX                             $CFG|OK|SAVE and a restart, or $CFG|ERR|name if the settings contradict each other,
                                                or $CFG|ERR|MEMORY if they do not read back as they were written
     CMD:CFGCLEAR*XX                            $CFG|OK|CLEAR and a restart with the settings from the build
   The values are the bytes of the variable in hexadecimal, without the zeros at the end, and the limits
   those of a float. At most 32 bytes per CFGSET, a longer value goes in parts. Every line of the sonde has
   the checksum of the $NFW frame. In flight there is only $CFG|INFO, and $CFG|ERR|FLIGHT for the rest. */
struct ConfigLine {
  uint8_t check = 0;
  explicit ConfigLine(const char* what) { xdataSerial.print('$'); put("CFG"); field(what); }
  ~ConfigLine() {
    const uint8_t sum = check;
    xdataSerial.print('*');
    hex(&sum, 1);
    xdataSerial.println();
  }
  void put(const char* text) { for (; *text; text++) { check ^= (uint8_t)*text; xdataSerial.print(*text); } }
  void field(const char* text) { put("|"); put(text); }
  void number(uint32_t n) { char text[12]; snprintf(text, sizeof(text), "%lu", (unsigned long)n); field(text); }
  void crc() {
    const uint32_t sum = crc32(0xFFFFFFFFUL, settingsImage, settingsRounded);
    put("|");
    hex((const uint8_t*)&sum, 4);
  }
  void limit(float v) { put("|"); hex((const uint8_t*)&v, 4); }
  void hex(const uint8_t* data, uint8_t size) {
    for (; size--; data++) {
      const char text[3] = { "0123456789ABCDEF"[*data >> 4], "0123456789ABCDEF"[*data & 15], 0 };
      put(text);
    }
  }
};

static void settingsInfo() {
  ConfigLine line("INFO");
  line.number(settingsState);
  line.number(settingsCount);
  line.crc();
}

static void settingsPrint() {
  settingsInfo();
  const uint8_t* value = (const uint8_t*)settingsImage;
  for (const Setting& s : settingsList) {
    feedWatchdog();
    const char type[2] = { s.type, 0 };
    uint8_t used = s.size;
    while (used && !value[used - 1]) used--;
    ConfigLine line("V");
    line.field(s.name);
    line.field(type);
    line.number(s.size);
    line.put("|");
    line.hex(value, used);
    if (s.high && s.type != 'b') {
      line.limit(s.low);
      line.limit(s.high);
    }
    value += s.size;
  }
  ConfigLine("END");
}

static void settingsRestart() {
  xdataSerial.flush();
  delay(100);
  NVIC_SystemReset();
}

// CFGSET|name|position|value: puts the bytes into settingsImage
static void settingsSet(char* text) {
  char* place = strchr(text, '|');
  char* hex   = place ? strchr(place + 1, '|') : nullptr;
  if (!hex) { ConfigLine("ERR").field("LINE"); return; }
  *place++ = 0;
  *hex++   = 0;

  uint8_t* value = (uint8_t*)settingsImage;
  for (const Setting& s : settingsList) {
    if (strcmp(s.name, text) != 0) { value += s.size; continue; }

    uint8_t bytes[32];
    const uint32_t position = atoi(place), digits = strlen(hex), size = digits / 2;
    if (!size || digits % 2 || size > sizeof(bytes) || strspn(hex, "0123456789ABCDEF") != digits || position > s.size || size > s.size - position) break;
    for (uint8_t i = 0; i < size; i++) bytes[i] = parseHex(hex + 2 * i, 2);
    if (size == s.size && !settingValid(s, bytes)) {                 // the longer ones are checked before they are saved
      ConfigLine("ERR").field(s.name);
      return;
    }
    memcpy(value + position, bytes, size);
    ConfigLine("OK").field(s.name);
    return;
  }
  ConfigLine("ERR").field(text);
}

// The exchange with Ground Control. Never returns.
static void settingsSession() {
  radioDisableTx();
  referenceHeaterOff();
  humidityModuleHeaterPowerControl(0);
  ConfigLine("OPEN").crc();

  char line[160];
  uint8_t length = 0;
  for (uint32_t last = millis(); millis() - last < 10000UL;) {
    IWDG->KR = 0xAAAA;
    if (!xdataSerial.available()) { yield(); continue; }
    const char c = xdataSerial.read();
    if (c != '\r' && c != '\n') {
      if (length < sizeof(line) - 1) line[length++] = c;             // the checksum finds one that is too long
      continue;
    }
    line[length] = 0;
    length = 0;

    char* cmd = strstr(line, "CMD:CFG");
    char* end = cmd ? strrchr(cmd, '*') : nullptr;
    if (!cmd) continue;
    uint8_t check = 0;
    for (const char* p = cmd; end && p < end; p++) check ^= (uint8_t)*p;
    if (strcmp(cmd, "CMD:CFGOPEN") == 0) {                           // the answer got lost
      ConfigLine("OPEN").crc();
      continue;
    }
    if (!end || strlen(end) != 3 || parseHex(end + 1, 2) != check) {
      ConfigLine("ERR").field("LINE");
      continue;
    }
    *end = 0;
    last = millis();
    if (strncmp(cmd, "CMD:CFGSET|", 11) == 0) {
      settingsSet(cmd + 11);
    } else if (strcmp(cmd, "CMD:CFGSAVE") == 0) {
      const char* fault = settingsFault();
      if (!fault && !settingsWrite(true)) fault = "MEMORY";
      ConfigLine(fault ? "ERR" : "OK").field(fault ? fault : "SAVE");
      if (!fault) settingsRestart();
    } else if (strcmp(cmd, "CMD:CFGCLEAR") == 0) {
      const bool done = settingsWrite(false);
      ConfigLine(done ? "OK" : "ERR").field(done ? "CLEAR" : "MEMORY");
      if (done) settingsRestart();
    } else {
      ConfigLine("ERR").field("LINE");
    }
  }
  settingsRestart();
}

static void settingsCommand(const char* what) {
  if (strcmp(what, "?") == 0) settingsInfo();
  else if (beganFlying && !hasLanded) ConfigLine("ERR").field("FLIGHT");
  else if (strcmp(what, "LIST") == 0 && nfwCurrentStage[0] == '2') ConfigLine("ERR").field("BUSY");
  else if (strcmp(what, "LIST") == 0) settingsPrint();
  else if (strcmp(what, "OPEN") == 0) settingsSession();
}
#endif

// Runs a GCS command found in a line (from "CMD:" onward). Shared by xdataCmdDrain
// (modes 1 and 4) and the ozone parser (mode 3). Returns true if a command matched.
// The commands of the calibration mode that is not active are left out of the build.
bool runXdataCommand(const char* line) {
  const char* cmd = NULL;
  for (const char* p = strstr(line, "CMD:"); p != NULL; p = strstr(p + 1, "CMD:")) cmd = p;   // the last one, an earlier may be cut
  if (cmd == NULL) return false;

#ifdef RSM4x4
  if (strncmp(cmd, "CMD:CFG", 7) == 0) {
    settingsCommand(cmd + 7);
    return true;
  }
#endif

  // The long ones keep reading the port while they work, so another command can arrive inside.
  // Started from there, one after another, they would run out of stack.
  static bool busy = false;
  if (busy && strncmp(cmd, "CMD:REBOOT", 10) != 0 && strncmp(cmd, "CMD:SHUTDOWN", 12) != 0 && strncmp(cmd, "CMD:STOP", 8) != 0) {
    commandReply(F("[warn]: Busy, command ignored."));
    return true;
  }
  const bool wasBusy = busy;
  busy = true;
  char stage[4];
  memcpy(stage, nfwCurrentStage, sizeof(stage));

  if (strncmp(cmd, "CMD:REBOOT", 10) == 0) {
    commandReply(F("[info]: Rebooting on command..."));
    delay(100);
    NVIC_SystemReset();
  } else if (strncmp(cmd, "CMD:SHUTDOWN", 12) == 0) {
    hardwarePowerShutdown();
  } else if (strncmp(cmd, "CMD:RECONDITION", 15) == 0 && sensorBoomEnable) {
    commandReply(F("[info]: Starting reconditioning..."));
    reconditioningPhase();
  } else if (!FACTORY_CAL_ACTIVE && strncmp(cmd, "CMD:ZEROHUM", 11) == 0 && sensorBoomEnable && humidityModuleEnable) {
    commandReply(F("[info]: Starting zero-humidity calibration..."));
    zeroHumidityCheck();
    keepCalibration();
  } else if (!FACTORY_CAL_ACTIVE && strncmp(cmd, "CMD:TEMPCAL", 11) == 0 && sensorBoomEnable) {
    commandReply(F("[info]: Starting temperature calibration..."));
    temperatureCalibration();
    keepCalibration();
  } else if (!FACTORY_CAL_ACTIVE && strncmp(cmd, "CMD:HUMDEBUG", 12) == 0 && sensorBoomEnable) {
    commandReply(F("[info]: Starting humidity range debug..."));
    humidityRangeCalibration(1800000UL);   // the cable may be gone by then, and the sonde does not transmit meanwhile
  // The temperature check is start-up only: by now the humidity check may have heated the boom,
  // so a fresh comparison is invalid.
  } else if (FACTORY_CAL_ACTIVE && strncmp(cmd, "CMD:HUMCHECK", 12) == 0 && sensorBoomEnable && humidityModuleEnable) {
    commandReply(F("[info]: Starting humidity CHECK..."));
    humidityCheck();
  } else if (strncmp(cmd, "CMD:STOP", 8) == 0) {
    _hrdStopRequested = true;
    commandReply(F("[info]: Stop requested."));
  } else {
    cmd = NULL;
  }
  if (!wasBusy) setStage(stage);           // Ground Control sees that it is done
  busy = wasBusy;
  return cmd != NULL;
}

// Command drain of modes 1 and 4 (mode 3 drains the shared RX stream in ozoneHandler instead).
void xdataCmdDrain() {
  if (xdataPortMode != 1 && xdataPortMode != 4) return;
  static char _cmdBuf[40];
  static uint8_t _cmdLen = 0;
  while (xdataSerial.available()) {
    char c = (char)xdataSerial.read();
    if (c == '\n' || c == '\r') {
      if (_cmdLen > 0) {
        _cmdBuf[_cmdLen] = '\0';
        _cmdLen = 0;   // now, because a long command reads the next lines itself
        runXdataCommand(_cmdBuf);
      }
    } else if (_cmdLen < sizeof(_cmdBuf) - 1) {
      _cmdBuf[_cmdLen++] = c;
    } else {
      _cmdLen = 0;
    }
  }
}

// What the sonde is doing, in one word, and its first fault or nullptr. For the list below.
static const char* stateName() {
  if (nfwCurrentStage[0] == '0' && nfwCurrentStage[1] < '4') return "start";
  if (nfwCurrentStage[0] == '1' || nfwCurrentStage[0] == '2') return "check";   // checks, calibration, cleaning: the humidity sensor is hot
  if (weatherStationMode) return !stationPositionKnown() ? "gps" : boomSettled(300) ? "ok" : "cooling";
  return hasLanded ? "landed" : burstDetected ? "descent" : beganFlying ? "ascent" : "ground";
}
static const char* faultName() {
  return sensorBoomFault ? "boom" : calibrationError ? "check" : rpm411Error ? "rpm411" : settingsDamaged() ? "settings" : vBatWarn ? "battery" : nullptr;
}

// Simple list of values (xdataPortMode 4), one line of "name=value" pairs. What is not available at
// the moment is left out. All the names are explained in the Operation Manual.
void valueList() {
  static uint32_t last = 0;
  const uint32_t now = realMillis();
  if (last && now - last < xdataListInterval * 3UL / 4) return;   // a check and the wait for a transmission call this more often
  last = now;

  const char* separator = "";
  auto text = [&](const char* name, const char* value) __attribute__((noinline)) {
    xdataSerial.print(separator);
    xdataSerial.print(name);
    xdataSerial.print(value);
    separator = "; ";
  };
  auto item = [&](const char* name, float value, uint8_t digits, const char* unit) __attribute__((noinline)) {
    char number[20];
    if (isnan(value)) return;
    text(name, floatToText(number, value, digits));
    xdataSerial.print(unit);
  };

  const bool air  = airTemperatureValid(), rh = humidityValid();
  const bool boom = sensorBoomEnable && lastRefFreq750 > 0 && lastRefFreq1100 > 0;
  if (air) item("Tair=", mainTemperatureValue, 2, "C");
  if (boom && !sensorBoomHumidityModuleError) item("Trh=", extHeaterTemperatureValue, 2, "C");
  if (rh) item("RH=", humidityValue, 1, "%");
  if (air && rh) item("Tdew=", dewPoint(mainTemperatureValue, humidityValue), 1, "C");
  if (pressureMeasured()) {
    item("Prpm=", pressureValue, 2, "hPa");
    if (weatherStationMode && gpsOperationMode == 0 && (gpsLat != 0 || gpsAlt != 0)) item("Psea=", altimeterSetting(pressureValue, gpsAlt), 2, "hPa");
    item("Trpm=", rpm411InternalTemperature, 1, "C");
  } else if (pressureMode != 0 && pressureStarted && !weatherStationMode) {
    item("Pgps=", pressureValue, 2, "hPa");          // from the altitude
  }
  item("Tmcu=", readMcuTemperature(), 1, "C");
  item("Tref=", readThermistorTemp(), 1, "C");
  item("refHeatPwr=", referenceHeaterStatus * (100.0f / 3), 0, "%");
  item("humHeatPwr=", extHeaterPwmStatus * 0.2f, 0, "%");
  item("Ubat=", readBatteryVoltage(), 2, "V");
  if (boom && mainTemperatureFrequency > 0)      item("Rair=", getBoomResistance(mainTemperatureFrequency, lastRefFreq750, lastRefFreq1100), 2, "ohm");
  if (boom && extHeaterTemperatureFrequency > 0) item("Rrh=", getBoomResistance(extHeaterTemperatureFrequency, lastRefFreq750, lastRefFreq1100), 2, "ohm");
  if (boom && humidityFrequency > 0)             item("Crh=", humidityCapacitance, 3, "pF");
  if (gpsLat != 0 || gpsLong != 0) {
    item("lat=", gpsLat, 5, "");
    item("lon=", gpsLong, 5, "");
    item("alt=", gpsAlt, 1, "m");
  }
  if (gpsOperationMode != 0) {
    item("sats=", gpsSats, 0, "");
    if (!weatherStationMode) item("climb=", vVCalc, 1, "m/s");
  }
  item("up=", now / 1000, 0, "s");
  text("state=", stateName());
  if (faultName()) text("fault=", faultName());
  xdataSerial.println();
}

#ifdef RSM4x4
/* ---- What a phone reads over NFC, see nfc.h ----
   The same bytes go out with the sounding protocol, 16 in a frame, see soundingData().
   A web address with these bytes after #sonde/. The page of the Sounding Software shows them, see
   static/ui/sonde.js. Numbers with more than one byte begin with the lowest.
     0  u8   1 = this layout             1  u8   version of the firmware
     2  u16  states, see below           4  u8   operation stage, 0x59 for example
     5  u16  minutes since the start     7  u16  battery, mV
     9  i16  air temperature, 0.1 C (0x7FFF = none)
    11  u8   relative humidity, 0.5 % (255 = none)
    12  u16  pressure, 0.1 hPa (0 = none)
    14  i32  latitude, longitude, 0.00001 degrees (both 0 = none)
    22  i24  altitude, m                25  u8   satellites
    26  u16  highest altitude of the flight, m
    28  u32  settings that are switched on, see below
    32  u8   sensorCalibrationMode | pressureMode << 2 | gpsOperationMode << 4 | buttonMode << 6
    33  u8   xdataPortMode              34  u16  horusPayloadId
    36  u8   PDOP, 0.1 (0 = none)       37  u8   satellites of GPS, Galileo, BeiDou, GLONASS
    41  i8   electronics, C             42  i16  humidity sensor, C (0x7FFF = none)
    44  u8   power of its heater, %     45  i8   RPM411, C (127 = none)
    46  u16  minutes from the launch to the landing
    48  u16  minutes since the landing (0xFFFF = none yet)
    50  u16  highest speed, km/h        52  u8   fastest climb and fall, m/s
    54  i8   coldest air, C
    55  u16  ozone, 0.01 mPa (0xFFFF = no OIF411)
    57  u16  current of its cell, nA    59  i8   its pump, C      60  u8  its battery, 0.1 V
    61  u8   number of transmissions, then for each of them
             u8 kind | power << 4, u8 number of frequencies, u24 each of the first four in 100 Hz,
             u16 seconds between two packets, u16 packets sent (0xFFFF = not counted)
        five texts, each with a zero after it: HORUS_V3_CALLSIGN, CALLSIGN, aprsCall with SSID,
        boomSerialNumber, nfwBuildId */
static uint16_t nfcFlightMinutes = 0;

static uint16_t sondeStates() {
  uint16_t states = 0, bit = 1;
  for (bool on : { sensorBoomFault, calibrationError, rpm411Error, vBatWarn, xdataPortMode == 3 && xdataOzoneDiagnostics != 0 && xdataOzoneDiagnostics != 0xFFFF,
                   settingsDamaged(), settingsState == SETTINGS_SAVED, (bool)gpsJamWarning, beganFlying, burstDetected, hasLanded,
                   weatherStationMode, foxHuntMode, !radioEnablePA, pressureMeasured(), privateLandingActive }) {
    if (on) states |= bit;
    bit <<= 1;
  }
  return states;
}

static uint8_t describeSonde(uint8_t (&data)[230]) {
  uint8_t* p = data;
  auto put = [&](int32_t value, uint8_t bytes) __attribute__((noinline)) { while (bytes--) { *p++ = value; value >>= 8; } };
  auto bits = [&](std::initializer_list<bool> list, uint8_t bytes) __attribute__((noinline)) {
    uint32_t all = 0, bit = 1;
    for (bool b : list) { if (b) all |= bit; bit <<= 1; }
    put(all, bytes);
  };
  auto text = [&](const char* s) __attribute__((noinline)) { do *p++ = *s; while (*s++); };
  auto mode = [&](bool on, uint8_t kind, uint8_t power, const float* table, int size, uint16_t seconds, uint16_t sent = 0xFFFF) __attribute__((noinline)) {
    if (!on) return;
    data[61]++;
    put(kind | power << 4, 1);
    const int frequencies = frequencyCount(table, size);
    put(frequencies, 1);
    for (int i = 0; i < min(frequencies, 4); i++) put(roundToInt(table[i] * 10000), 3);
    put(seconds, 2);
    put(sent, 2);
  };

  put(1, 1);
  put(atoi(strchr(NFW_VERSION, 'v') + 1), 1);
  put(sondeStates(), 2);
  put(strtol(nfwCurrentStage, nullptr, 16), 1);
  put(min(realMillis() / 60000UL, 65535UL), 2);
  put(roundToInt(readBatteryVoltage() * 1000), 2);
  put(airTemperatureValid() && !isnan(mainTemperatureValue) ? roundToInt(mainTemperatureValue * 10) : 0x7FFF, 2);
  put(humidityValid() && !isnan(humidityValue) ? roundToInt(humidityValue * 2) : 255, 1);
  put(pressureStarted ? roundToInt(pressureValue * 10) : 0, 2);
  put(roundToInt(gpsLat * 100000), 4);
  put(roundToInt(gpsLong * 100000), 4);
  put(roundToInt(gpsAlt), 3);
  put(gpsSats, 1);
  put(maxAlt, 2);
  bits({ sensorBoomEnable, humidityModuleEnable, factoryTemperatureCheck, factoryHumidityCheck, autoTemperatureCalibration, reconditioningEnabled,
         zeroHumidityCalibration, solarRadiationCorrection, humidityLagCorrection, referenceHeating, humidityModuleHeating, heatersPowerOptimisation,
         sensorBoomPowerSaving, dataRecorderEnable, privateLandingModeEnable, ultraPowerSaveAfterLanding, ledStatusEnable, improvedGpsPerformance,
         gpsSpoofingDetection, autoResetEnable }, 4);
  put(sensorCalibrationMode | pressureMode << 2 | gpsOperationMode << 4 | buttonMode << 6, 1);
  put(xdataPortMode, 1);
  put(horusPayloadId, 2);

  put(constrain(roundToInt(gpsHdop * 10), 0, 255), 1);
  put(gps.satGps, 1);
  put(gps.satGal, 1);
  put(gps.satBds, 1);
  put(gps.satGlo, 1);
  put(roundToInt(readAvgIntTemp()), 1);
  put(humidityValid() ? roundToInt(extHeaterTemperatureValue) : 0x7FFF, 2);
  put(extHeaterPwmStatus / 5, 1);
  put(pressureMode == 1 && !rpm411Error ? constrain(roundToInt(rpm411InternalTemperature), -126, 126) : 127, 1);
  put(nfcFlightMinutes, 2);
  put(hasLanded ? min((realMillis() - landingTimeMillis) / 60000UL, 65534UL) : 0xFFFF, 2);
  put(maxSpeed, 2);
  put(constrain(maxAscentRate, 0, 255), 1);
  put(constrain(-maxDescentRate, 0, 255), 1);
  put(minMainTemperature, 1);
  const bool ozone = xdataPortMode == 3 && ozoneFrameTotal != 0;
  put(ozone ? constrain(roundToInt(xdataOzonePartialPressure * 100), 0, 65534) : 0xFFFF, 2);
  put(constrain(roundToInt(xdataOzoneCurrent * 1000), 0, 65535), 2);
  put(roundToInt(xdataOzonePumpTemperature), 1);
  put(constrain(roundToInt(xdataOzoneBatteryVoltage * 10), 0, 255), 1);

  put(0, 1);
  if (foxHuntMode) {
    mode(true, 6, foxHuntRadioPower, &foxHuntFrequency, 1, 0);
  } else if (weatherStationMode) {
    mode(aprsEnable, 3, aprsRadioPower, aprsFreqTable, 16, stationReportInterval, aprsPacketNum);
  } else {
    mode(pipEnable,     0, pipRadioPower,     &pipFrequencyMhz,   1,  pipTimeSyncSeconds);
    mode(horusV3Enable, 1, horusV3RadioPower, horusV3FreqTable,   16, horusV3TimeSyncSeconds, horusV3PacketCount);
    mode(horusEnable,   2, horusRadioPower,   horusFreqTable,     16, horusTimeSyncSeconds, horusPacketCount);
    mode(aprsEnable,    3, aprsRadioPower,    aprsFreqTable,      16, aprsTimeSyncSeconds, aprsPacketNum);
    mode(rttyEnable,    4, rttyRadioPower,    &rttyFrequencyMhz,  1,  rttyTimeSyncSeconds, rttyFrameCounter);
    mode(morseEnable,   5, morseRadioPower,   &morseFrequencyMhz, 1,  morseTimeSyncSeconds);
    mode(soundingEnable, 7, soundingRadioPower, &soundingFrequencyMhz, 1, soundingInterval / 1000, soundingFrames);
  }

  text(HORUS_V3_CALLSIGN);
  text(CALLSIGN);
  text(aprsCall);
  if (aprsSsid) { p += sprintf((char*)p - 1, "-%u", aprsSsid); }
  text(boomSerialNumber);
  text(nfwBuildId);
  static_assert(62 + 7 * 6 + (3 * 4 + 4) * 3 + sizeof(HORUS_V3_CALLSIGN) + sizeof(CALLSIGN) + sizeof(aprsCall) + 3 + sizeof(boomSerialNumber) + 13 <= sizeof(data) && sizeof(nfwBuildId) <= 13, "too much for the tag");
  return p - data;
}

static void nfcRefresh() {
  uint8_t data[230];
  nfcStore(data, describeSonde(data));
}

// Called by everything that repeats. Listens for a phone, except during the flight: there is none
void nfcHandler() {
  const bool listen = nfcEnable && !(beganFlying && !hasLanded && gpsSats >= 4 && fabsf(vVCalc) > 1);
  static uint32_t last = 0, ground = 0;
  if (beganFlying && !hasLanded) nfcFlightMinutes = min((realMillis() - ground) / 60000UL, 65535UL);
  else                           ground = realMillis();
  const bool due = !last || millis() - last >= 2000;
  if (listen && due) {
    last = millis() | 1;
    nfcRefresh();
  }
  nfcListen(listen);
  if (!due) return;

  static uint32_t shown = 0;
  if (xdataPortMode == 1 && nfcGaps != shown) {
    shown = nfcGaps;
    xdataSerial.print(F("[nfc]: phone near, gaps "));
    xdataSerial.print(nfcGaps);
    xdataSerial.print(F(" requests "));
    xdataSerial.print(nfcFrames);
    xdataSerial.print(F(" damaged "));
    xdataSerial.print(nfcBadFrames);
    xdataSerial.print(F(" answers "));
    xdataSerial.print(nfcAnswers);
    xdataSerial.print(F(" heard itself "));             // the load works: the detector sees it, too
    xdataSerial.println(nfcEchoes);
  }
}

// A reading of the boom stops the interrupts for 30-60 ms at a time, and the phone would get no answer. So
// it may finish first, within 3 s. Not while the humidity sensor is being baked: its heater needs the readings.
void nfcWait() {
  static uint32_t enough = 0;
  if (extHeaterPwmStatus && (nfwCurrentStage[0] == '1' || nfwCurrentStage[0] == '2')) return;
  if (enough && millis() - enough < 10000) return;
  enough = 0;
  for (const uint32_t begin = millis(); nfcReading(); delay(5)) {
    if (millis() - begin > 3000) { enough = millis(); return; }
  }
}

/* ---- What a frame of the sounding protocol carries, see sounding.h ----
   Numbers with more than one byte begin with the lowest. The receiver is static/ui/sounding/frame.js.
     0  u8   1 = this layout             1  u32  number of the sonde, from its processor
     5  u16  number of the frame         7  10 characters: soundingCallsign
    17  u16  states, as for the phone
    19  u8   type of the GPS fix | 8 = usable | 16 = the position is not to be trusted
    20  u16  day of the GPS solution: day | month << 5 | (year - 2024) << 9, 0 = not known
    22  u32  its time in ms since midnight UTC (0xFFFFFFFF = not known)
    26  u16  ms from the GPS solution to this frame (65535 = more, or no solution)
    28  i32  latitude                   32  i32  longitude, 0.0000001 degrees (both 0 = none)
    36  i24  altitude above the sea, cm
    39  u16  ground speed, cm/s         41  u16  its direction, 0.01 degrees
    43  i16  climb, cm/s
    45  u8   satellites in use, then those of GPS, Galileo, BeiDou, GLONASS
    50  u8   PDOP, 0.1
    51  u8   accuracy of the position, 0.1 m    52  of the altitude, 0.1 m    53  of the speed, 0.02 m/s
    54  u8   jamming indicator of the receiver
    55  i16  air temperature, 0.01 C (0x7FFF = none)
    57  u16  relative humidity, 0.01 % (0xFFFF = none)
    59  u24  pressure, 0.001 hPa (0 = none)
    62  u8   age of the temperature, 0.05 s (255 = more)
    63  i16  temperature of the humidity sensor, 0.01 C (0x7FFF = none)
    65  u16  relative humidity at the sensor, which is warmer than the air, 0.01 %
    67  u24  resistance of the temperature sensor, mOhm      70  u24  of the one in the humidity sensor
    73  u16  capacitance of the humidity sensor, 0.0025 pF
    75  u24  pressure as the RPM411 gives it, without corrections, 0.001 hPa (0 = none)
    78  i8   RPM411, C (127 = none)     79  u8   heater of the humidity sensor, %
    80  u16  battery, mV                82  i8   electronics, C
    83  u8   operation stage, 0x59 for example
    84  u16  ozone, 0.001 mPa (0xFFFF = no OIF411)
    86  u16  current of its cell, 0.1 nA    88  i16  its pump, 0.01 C
    90  u8   its battery, 0.1 V         91  u8   current of its pump, 2 mA
    92  u8   number of the part that follows, then how many there are
    94  15 bytes: a part of what a phone would read
        Every fourth frame, those with a number that 4 divides, has this instead. 92 is 255 then:
    93  u8   heater of the reference resistors, 0 to 3 thirds of its power
    94  i16  temperature at the cutout of the board, 0.01 C (0x7FFF = none), 96 of the radio, 98 of the processor
   100  i16  solar radiation correction, already subtracted from the air temperature, 0.001 K
   102  u16  relative humidity without the lag correction and the limits, 0.01 % (0xFFFF = none)
   104  u16  scale of the temperature sensor from the calibration, 0.0001
   106  u16  capacitance of the dry humidity sensor from the calibration, 0.001 pF
   108  u8   power saving of the GPS receiver, see gps.psmState
   109  u16  CRC-16/CCITT-FALSE */
static void soundingData() {
  constexpr uint8_t partBytes = 15;
  static uint8_t  sonde[230];
  static uint8_t  parts = 0, part = 0;
  const bool inner = !(soundingFrames + 1 & 3);           // the state inside instead of a part
  if (!inner && part >= parts) {
    parts = (describeSonde(sonde) + partBytes - 1) / partBytes;
    part  = 0;
  }

  uint8_t *data = soundingFrame + sizeof(soundingSync), *p = data;
  auto put   = [&](int32_t value, uint8_t bytes) __attribute__((noinline)) { while (bytes--) { *p++ = value; value >>= 8; } };
  auto value = [&](float x, float scale, int32_t low, int32_t high, uint8_t bytes) __attribute__((noinline)) {
    put(x * scale > low ? x * scale < high ? roundToInt(x * scale) : high : low, bytes);      // NaN gives the lowest
  };

  put(1, 1);
  put(crc32(0xFFFFFFFFUL, (const void*)UID_BASE, 12), 4);
  put(soundingFrames + 1, 2);
  strncpy((char*)p, soundingCallsign, 10);
  p += 10;
  put(sondeStates(), 2);

  // The position with all its digits, if it is the one in use
  const bool exact = gpsLat == gps.location.fromE7(soundingFix.lat) && gpsLong == gps.location.fromE7(soundingFix.lng);
  const bool fixed = gpsOperationMode != 0 && gps.location.isValid();
  put((gps.fixType & 7) | (gps.gnssFixOK ? 8 : 0) | (gpsDeceived ? 16 : 0), 1);
  put(soundingFix.day, 2);
  put(soundingFix.time, 4);
  uint32_t age = millis() - soundingFix.arrived;
  if (sch_everSeeded && soundingFix.time >= 0 && age < 30000) {  // the clock of the schedule knows better, see sch_syncGps()
    sch_tickTime();
    age = (sch_sysMs % 86400000UL + 86400000UL - soundingFix.time) % 86400000UL;
    if (age > 60000) age = 0;                             // a few ms ahead of the clock
  }
  put(fixed ? min(age, 65535UL) : 65535, 2);
  put(exact ? soundingFix.lat : roundToInt(gpsLat * 1e7f), 4);
  put(exact ? soundingFix.lng : roundToInt(gpsLong * 1e7f), 4);
  value(gpsAlt, 100, -8388607, 8388607, 3);
  value(gpsSpeed, 100, 0, 65535, 2);
  value(soundingFix.heading, 100, 0, 36000, 2);
  value(vVCalc, 100, -32767, 32767, 2);
  put(gpsSats, 1);
  put(gps.satGps, 1);
  put(gps.satGal, 1);
  put(gps.satBds, 1);
  put(gps.satGlo, 1);
  value(gpsHdop, 10, 0, 255, 1);
  put(min(gps.hAccMm / 100, 255UL), 1);
  put(min(gps.vAccMm / 100, 255UL), 1);
  put(min(gps.sAccMmS / 20, 255UL), 1);
  put(gps.jamIndicator, 1);

  const bool air = airTemperatureValid() && !isnan(mainTemperatureValue), humid = humidityValid() && !isnan(humidityValue);
  if (air) value(mainTemperatureValue, 100, -32767, 32766, 2); else put(0x7FFF, 2);
  if (humid) value(humidityValue, 100, 0, 65534, 2); else put(0xFFFF, 2);
  value(pressureStarted ? pressureValue : 0, 1000, 0, 0xFFFFFF, 3);
  put(min((realMillis() - boomReadAt) / 50, 255UL), 1);
  if (humid) value(extHeaterTemperatureValue, 100, -32767, 32766, 2); else put(0x7FFF, 2);
  if (humid) value(humidityAtSensor, 100, 0, 65534, 2); else put(0xFFFF, 2);
  value(sensorBoomEnable ? getBoomResistance(mainTemperatureFrequency, lastRefFreq750, lastRefFreq1100) : 0, 1000, 0, 0xFFFFFF, 3);
  value(sensorBoomEnable ? getBoomResistance(extHeaterTemperatureFrequency, lastRefFreq750, lastRefFreq1100) : 0, 1000, 0, 0xFFFFFF, 3);
  value(sensorBoomEnable ? humidityCapacitance : 0, 400, 0, 65535, 2);
  const bool module = pressureMode == 1 && !rpm411Error;
  value(module ? rpm411Pressure : 0, 1000, 0, 0xFFFFFF, 3);
  put(module ? constrain(roundToInt(rpm411InternalTemperature), -126, 126) : 127, 1);
  put(extHeaterPwmStatus / 5, 1);
  value(readBatteryVoltage(), 1000, 0, 65535, 2);
  put(readAvgIntTemp(), 1);
  put(strtol(nfwCurrentStage, nullptr, 16), 1);
  if (xdataPortMode == 3 && ozoneFrameTotal != 0) value(xdataOzonePartialPressure, 1000, 0, 65534, 2); else put(0xFFFF, 2);
  value(xdataOzoneCurrent, 10000, 0, 65535, 2);
  value(xdataOzonePumpTemperature, 100, -32767, 32767, 2);
  value(xdataOzoneBatteryVoltage, 10, 0, 255, 1);
  value(xdataOzonePumpCurrent, 0.5f, 0, 255, 1);

  if (inner) {
    put(255, 1);
    put(referenceHeaterMean(), 1);
    const float inside[] = {readThermistorTemp(), readRadioTemp(), readMcuTemperature()};
    for (const float t : inside) if (t > -100 && t < 190) value(t, 100, -32767, 32766, 2); else put(0x7FFF, 2);
    value(air ? solarCorrection : 0, 1000, -32767, 32767, 2);
    if (humid) value(humidityRawValue, 100, 0, 65534, 2); else put(0xFFFF, 2);
    value(factoryCalT, 10000, 0, 65535, 2);
    value(FACTORY_CAL_ACTIVE ? factoryCalibU0 : drySensorCapacitance, 1000, 0, 65535, 2);
    put(gps.psmState, 1);
  } else {
    put(part, 1);
    put(parts, 1);
    memset(p, 0, partBytes);
    memcpy(p, sonde + partBytes * part, min((int)partBytes, (int)sizeof(sonde) - partBytes * part));
    part++;
  }
  static_assert(94 + partBytes + 2 == soundingDataBytes, "the parts of the frame do not fit");
}

// Called by everything that waits, see yield(). Sends a frame when it is time for the next one, unless
// another mode is about to transmit: then both the frame and the last reading of the sensors would be late.
// After 10 s without a frame it does not wait any longer, otherwise a full schedule would leave no room at all.
void soundingHandler() {
  static uint32_t last = 0;
  static bool     busy = false;
  if (soundingOnAir) {
    if (soundingSent()) soundingFinish();
    return;
  }
  if (!soundingAllowed || !soundingEnable || !radioEnablePA || radioTransmitting || privateLandingActive || busy) return;

  // On the ground the data hardly change any more, and the battery should last until the sonde is found
  const uint32_t interval = hasLanded ? 10 * soundingInterval : soundingInterval, late = realMillis() - last;
  if (late < interval || nfcReading() || (late < interval + 10000 && sch_msToNextTx() < soundingFrameTime + 1300)) return;
  last = late < interval + 1000 ? last + interval : realMillis();
  busy = true;                           // reading the battery and the temperatures may wait, too
  soundingData();
  soundingStart(soundingFrequencyMhz, soundingRadioPower);
  busy = false;
}

// One frame at once, for the loops that keep the radio busy themselves
void soundingTransmit() {
  if (!soundingEnable || !radioEnablePA || privateLandingActive) return;
  soundingData();
  soundingStart(soundingFrequencyMhz, soundingRadioPower);
  soundingFinish();
}
#endif

void interfaceHandler() {
  xdataCmdDrain();
  if (xdataPortMode == 4) valueList();
  if (xdataPortMode != 1 && xdataPortMode != 3) return;

  // Mode 3: the xdata UART is full-duplex, so NFW frames (GCS link) and the OIF411
  // instrument share it full-time at 9600 baud; the ozone parser runs separately.
  static uint16_t nfw_seq = 0;
  char* buf = g_txScratch.nfwFrame;   // shares g_txScratch (not live during Horus/APRS TX)
  uint16_t pos = 0;
  uint8_t  chk = 0;

  // The one place that writes frame content, so the frame can never outgrow its buffer
  // (long callsigns and comments add up). 5 bytes stay free for "*XX\r\n". A lambda and not
  // a macro body: the check is compiled once instead of ~300 times, which saves flash.
  auto put = [&](const char* p) __attribute__((noinline)) {
    while (*p && pos < sizeof(g_txScratch.nfwFrame) - 5) { buf[pos++] = *p; chk ^= (uint8_t)*p++; }
  };
  // One field each, with the separator in front of it. Functions for the same reason.
  auto fieldS = [&](const char* v) __attribute__((noinline)) {
    put("|");
    for (; *v; v++) { const char c[2] = { *v == '|' || (uint8_t)*v < ' ' ? '?' : *v, 0 }; put(c); }   // comments, frames of an ozone sonde
  };
  auto fieldI = [&](long v) __attribute__((noinline)) { char t[16]; snprintf(t, sizeof(t), "%ld", v); fieldS(t); };
  auto fieldF = [&](float v, uint8_t digits) __attribute__((noinline)) { char t[20]; fieldS(floatToText(t, v, digits)); };

  buf[pos++] = '$';
  put("NFW");
  fieldI(nfw_seq++);
  // 1 - System
  fieldI(rsm4x2);
  fieldI(rsm4x4);
  fieldS(NFW_VERSION);
  fieldI(millis());
  fieldI(autoResetEnable);
  fieldI(buttonMode);
  fieldI(ledStatusEnable);
  fieldI(ledAutoDisableHeight);
  // 2 - GPS
  fieldI(ubloxGpsAirborneMode);
  fieldI(gpsTimeoutWatchdog);
  fieldI(improvedGpsPerformance);
  fieldI(disableGpsImprovementInFlight);
  fieldI(gpsOperationMode);
  fieldF(gpsLat,  6);
  fieldF(gpsLong, 6);
  fieldF(gpsAlt,  2);
  fieldI(gpsSats);
  fieldI(gpsHours);
  fieldI(gpsMinutes);
  fieldI(gpsSeconds);
  fieldF(gpsSpeedKph, 2);
  fieldF(gpsHdop,     2);
  fieldF(vVCalc,      2);
  fieldI(gpsStatus);
  fieldI(gpsJamWarning);
  // 3 - Radio General
  fieldI(radioEnablePA);
  fieldS(CALLSIGN);
  fieldF(readRadioTemp(), 2);
  // 4 - PIP
  fieldI(pipEnable);
  fieldF(pipFrequencyMhz, 3);
  fieldI(pipTimeSyncSeconds);
  fieldI(pipTimeSyncOffsetSeconds);
  fieldI(pipRadioPower);
  // 5 - Horus V2
  fieldI(horusEnable);
  fieldF(horusFreqTable[0], 3);
  fieldI(horusTimeSyncSeconds);
  fieldI(horusTimeSyncOffsetSeconds);
  fieldI(horusPayloadId);
  fieldI(horusRadioPower);
  // 5.1 - Horus V3
  fieldI(horusV3Enable);
  fieldF(horusV3FreqTable[0], 3);
  fieldI(horusV3TimeSyncSeconds);
  fieldI(horusV3TimeSyncOffsetSeconds);
  fieldS(HORUS_V3_CALLSIGN);
  fieldI(horusV3RadioPower);
  // 6 - APRS
  fieldI(aprsEnable);
  fieldF(aprsFreqTable[0], 3);
  fieldI(aprsTimeSyncSeconds);
  fieldI(aprsTimeSyncOffsetSeconds);
  fieldS(aprsCall);
  fieldS(aprsComment);
  fieldI(aprsSsid);
  fieldI(aprsFormat);
  fieldI(aprsRadioPower);
  fieldI(aprsToneCalibrationMode);
  // 7 - RTTY
  fieldI(rttyEnable);
  fieldF(rttyFrequencyMhz, 3);
  fieldI(rttyTimeSyncSeconds);
  fieldI(rttyTimeSyncOffsetSeconds);
  fieldI(rttyRadioPower);
  // 7.1 - Morse
  fieldI(morseEnable);
  fieldF(morseFrequencyMhz, 3);
  fieldI(morseTimeSyncSeconds);
  fieldI(morseTimeSyncOffsetSeconds);
  fieldI(morseRadioPower);
  // 8 - Power
  fieldF(readBatteryVoltage(), 2);
  fieldF(vBatWarnValue,        2);
  fieldF(batteryCutOffVoltage, 2);
  fieldI(ultraPowerSaveAfterLanding);
  // 9 - Flight stats
  fieldI(maxAlt);
  fieldI(maxSpeed);
  fieldI(maxAscentRate);
  fieldI(maxDescentRate);
  fieldI(maxMainTemperature);
  fieldI(minMainTemperature);
  fieldI(maxInternalTemp);
  fieldI(minInternalTemp);
  fieldI(beganFlying);
  fieldI(burstDetected);
  fieldI(hasLanded);
  fieldI(flightStartClimbThreshold);
  fieldI(burstDetectionThreshold);
  fieldI(lowAltitudeFastTxThreshold);
  // 10 - Sensor boom & heating
  fieldI(sensorBoomEnable);
  fieldF(readThermistorTemp(), 2);
  fieldF(mainTemperatureValue, 2);
  fieldF(extHeaterTemperatureValue, 2);
  fieldF(humidityValue, 1);
  fieldF(pressureValue, 2);
  fieldF(factoryCalT, 4);
  fieldF(factoryCalTU, 4);
  fieldI(autoTemperatureCalibration);
  fieldI(autoTemperatureCalibrationMethod);
  fieldF(environmentStartupAirTemperature, 2);
  fieldI(autoHumidityModuleTemperatureCorrection);
  fieldI(humidityModuleEnable);
  fieldI(zeroHumidityCalibration);
  fieldF(measuredRangeScale(), 3);
  fieldF(FACTORY_CAL_ACTIVE ? factoryCalibU0 : drySensorCapacitance, 2);
  fieldI(calibrationError);
  fieldI(extHeaterPwmStatus);
  fieldI(referenceHeaterStatus);
  fieldI(referenceAreaTargetTemperature);
  fieldI(humidityModuleHeating);
  fieldI(sensorBoomMainTempError);
  fieldI(sensorBoomHumidityModuleError);
  // Measurement mode + MCU temperature + factory-mode self-check diagnostics
  fieldI(FACTORY_CAL_ACTIVE ? 2 : 1);   // measurementMode: 1 = NFW, 2 = Vaisala factory
  fieldF(readMcuTemperature(), 1);       // MCU die temperature (°C)
  fieldI(temperatureCheckError);
  fieldI(humidityCheckError);
  fieldS(boomSerialNumber);       // measurement-boom serial (factory mode); empty otherwise
  fieldF(humidityCapacitance, 2);        // kept: used by the NFW humidity-range calibration window
  // Pressure & RPM411
  fieldI(pressureMode);
  fieldF(rpm411InternalTemperature, 2);
  fieldS(RPM411SerialNumber);
  fieldI(rpm411Error);
  fieldF(seaLevelPressure, 2);
  // 12 - Recorder
  fieldI(dataRecorderEnable);
  fieldI(dataRecorderInterval);
  fieldI(dataRecorderFlightNoiseFiltering);
  fieldI(recorderInitialized);
  // 13 - Status + stage  (warn field kept at 0 for frame compatibility; status is only ok/err now)
  fieldI(err);
  fieldI(0);
  fieldI(ok);
  fieldS(nfwCurrentStage);
  // 14 - XDATA / OIF411 ozone
  fieldI(xdataPortMode);
  fieldF(xdataOzonePumpTemperature, 2);
  fieldF(xdataOzoneCurrent,         4);
  fieldF(xdataOzoneBatteryVoltage,  2);
  fieldF(xdataOzonePumpCurrent,     1);
  fieldF(xdataOzoneExtVoltage,      2);
  fieldI(xdataOzoneDiagnostics);
  fieldI(xdataOzoneFwVersion);
  fieldS(xdataOzoneSerial);
  fieldF(xdataOzonePartialPressure, 4);
  fieldF(xdataOzonePpb,             2);
  fieldF(ozone_P0,                  2);
  fieldI(ozoneConnectionError);    // 142 - OIF411 connection timeout flag
  fieldI(ozoneDbgLen);             // 143 - last raw frame length (0=none received yet)
  fieldS(ozoneDbgRaw);             // 144 - last raw xdata= frame content (hex ASCII)
  fieldI(ozoneRxByteTotal);        // 145 - total bytes received on xdata RX
  fieldI(ozoneFrameTotal);         // 146 - OIF411 frames successfully parsed
  // 15 - GPS diagnostics (v68 native UBX). Appended at the end so existing field
  // positions stay put. Keep this list in sync with NFW_FIELDS in the Ground
  // Control page (same order).
  fieldI(gps.fixType);                    // 0 none, 2 2D, 3 3D
  fieldF((float)gps.hAccMm / 1000.0f, 1);  // horizontal accuracy (m)
  fieldF((float)gps.vAccMm / 1000.0f, 1);  // vertical accuracy (m)
  fieldF((float)gps.sAccMmS / 1000.0f, 2); // speed accuracy (m/s)
  fieldI(gps.jamIndicator);               // 0..255 CW jamming indicator
  fieldI(gps.spoofState);                 // 0 unknown,1 none,2 spoofing,3 multiple
  fieldI(gpsCfgNakCount);                 // GPS config messages rejected
  fieldI(gpsUpdateRateHz);
  fieldI(gpsDynamicModel);
  fieldI(gpsTrackingProfile);
  fieldI(gpsSecondaryGnss);   // 0 BeiDou B1C + GLONASS, 1 BeiDou B1I only, 2 GLONASS only
  fieldI(gpsQzssEnable);
  fieldI(gpsSbasEnable);
  // 16 - satellites used per constellation (NAV-SAT) + UBX frame errors. Both
  // BeiDou and GLONASS are sent; the unused one is 0. Keep in sync with NFW_FIELDS.
  fieldI(gps.satGps);
  fieldI(gps.satGal);
  fieldI(gps.satBds);
  fieldI(gps.satGlo);
  fieldI(gps.satSbas);
  fieldI(gps.frameErrors);
  fieldI(simultaneousGnssSetup);   // GPS brought up early (during setup/calibration)
  fieldI(gpsResetCounter);         // GPS module resets (timeout-watchdog recoveries)
  fieldI(gps.psmState);            // M10 power-save state: 0 off,3 tracking,4 power-optimized,5 inactive
  // 17 - Measurement corrections
  fieldF(solarCorrection, 2);      // K, already subtracted from mainTemperatureValue
  fieldF(humidityRawValue, 1);     // %RH without the lag correction and limits
  fieldF(rpm411Pressure, 2);       // hPa, from the RPM411 without the factor and the filter
#ifdef RSM4x4
  // 18 - NFW Sounding Protocol
  fieldI(soundingEnable);
  fieldF(soundingFrequencyMhz, 3);
  fieldI(soundingRadioPower);
  fieldS(soundingCallsign);
#endif

  buf[pos++] = '*';
  buf[pos++] = "0123456789ABCDEF"[chk >> 4];
  buf[pos++] = "0123456789ABCDEF"[chk & 0xF];
  buf[pos++] = '\r';
  buf[pos++] = '\n';
  xdataSerial.write((const uint8_t*)buf, pos);
  xdataCmdDrain();  // process commands that arrived during blocking frame TX
}

// [RS41-NFW-SA] Source-Available Module - NOT under GPL-3.0. See LICENSING.md and LICENSE.source-available.
void extHeaterHandler(bool enable, float targetTemp, float currentTemp) {
  static float heaterPower = 0;
  static float integral = 0;
  static float previousError = 0;
  static unsigned long lastTime = 0;

  if (!enable) {
    humidityModuleHeaterPowerControl(0);
    integral = 0;
    previousError = 0;
    lastTime = 0;
    return;
  }
  if (sensorBoomFault) {                // nothing to regulate by: off, and on from here with the next good reading
    humidityModuleHeaterPowerControl(0);
    return;
  }

  if (weatherStationMode && targetTemp > 100) {   // cleaning, not defrosting
    stationHeatedAt = realMillis();
    stationCooling  = true;
  }

  unsigned long now = millis();
  // The regulator stands still during a transmission. Taking such a minute for a minute of constant error
  // would make the power swing between nothing and far too much, so a single step counts as 5 s at most.
  float dt = (lastTime == 0) ? 5.0f : constrain((now - lastTime) / 1000.0f, 0.001f, 5.0f);
  lastTime = now;

  float error = targetTemp - currentTemp;

  // Integral (more headroom!)
  integral += error * dt;
  if (integral > 1050.0f) integral = 1050.0f;
  if (integral < 0) integral = 0;

  // Derivative only when far
  float derivative = 0;
  if (abs(error) > 15) {
    derivative = (error - previousError) / dt;
  }

  float output = extHeaterProportionalK * error + extHeaterIntegralK * integral + extHeaterDerivativeK * derivative;
  output = constrain(output, 0, 500);

  humidityModuleHeaterPowerControl((int)output);
  previousError = error;
}

// Finds the highest humidity, to be measured in saturated air. The sensor first cools
// down below 40 C (stage 25). Ends with CMD:STOP, with the button (which switches the sonde off) or
// after the given time in ms (0 = no limit).
void humidityRangeCalibration(uint32_t limit) {
  if (!sensorBoomEnable || !humidityModuleEnable) return;
  _hrdStopRequested = false;             // an earlier one, when there was nothing to stop
  setStage("25");
  extHeaterHandler(false, 0, 0);         // a heated sensor sees less than the 100 % around it

  bool cooling = true;
  uint32_t begin = realMillis();
  while (!_hrdStopRequested && (cooling || limit == 0 || realMillis() - begin <= limit)) {
    IWDG->KR = 0xAAAA;                   // delay() does not feed the watchdog of a weather station
    if (cooling) orangeLed(); else greenLed();
    delay(50);
    bothLedOff();

    sensorBoomHandler();

    if (cooling && (!(extHeaterTemperatureValue > 40) || sensorBoomFault || realMillis() - begin > 300000UL)) {
      cooling = false;
      begin = realMillis();
      humidityRangePeak = 0;
      setStage("26");
      if (xdataPortMode == 1) {
        xdataSerial.println("[info]: place at 100%RH, watch humidityRangeScale");
      }
    }

    // Only while the sensor is as warm as the air: on the way into and out of the steam it reads anything
    if (!cooling && !sensorBoomFault && fabsf(extHeaterTemperatureValue - mainTemperatureValue) < 1.0f && humidityRawValue > humidityRangePeak) humidityRangePeak = humidityRawValue;

    if (xdataPortMode == 1) {
      if (cooling) {
        xdataLine("[info]: Cooldown (<40C) T=", extHeaterTemperatureValue, " C");
      } else {
        xdataLine("RH = ", humidityRawValue, "%");
        xdataLine("humidityRangeScale (record this) = ", measuredRangeScale(), "", 3);
      }
    }

    interfaceHandler();
    xdataCmdDrain();   // mode 1: GCS commands (CMD:STOP)
    ozoneHandler();    // mode 3: GCS commands ride the shared OIF411 RX stream

    if (buttonPressed()) {
      setStage("27");
      hardwarePowerShutdown();
    }
  }

  _hrdStopRequested = false;
}

// ---- RPM411 pressure module (RS41-SGP) ----
// Protocol worked out from logic-analyzer captures of the factory firmware (three modules):
//   request   <command> <n> <n data bytes> <CRC-16> 00
//   answer    <n> <n data bytes> <CRC-16>          (the request itself is echoed first)
// Command 1 starts a measurement, 2 reads the result, 3 reads the parameter with the given
// number: 10 version, 30 status, 40 serial number, 100-270 the pressure polynomial. The result
// is 22 bytes: three counts (reference 0 pF, reference 15 pF, pressure sensor; uint32), a status
// word (uint16), temperature [C] and pressure [hPa] (float). Everything is little-endian; the
// CRC is CRC-16/CCITT-FALSE over <n> and the data.
//
// The factory firmware does not use the pressure of the result. It sends the counts to the ground
// station, which computes the pressure from them, and so does this one. The module groups the
// coefficients in another way than they are meant to be, and that spoils the compensation of its
// temperature: near the ground its own pressure is right at 0 C, 1.6 to 7.5 hPa too high at 25 C
// (coefficients of 250 modules).

static float   rpm411Coefficients[18];      // parameters 100, 110 ... 270
static uint8_t rpm411CoefficientCount = 0;  // how many of them have been read
static uint8_t rpm411Attempts = 0;          // sets read that did not fit, 3 = given up, 4 = one that fits

// Number of coefficients that go with t^0, t^1, t^2 and t^3
static const uint8_t rpm411Groups[4] = {6, 6, 4, 1}, rpm411ModuleGroups[4] = {6, 4, 4, 3};

static uint8_t rpm411Transfer(uint8_t value) {
#ifdef RSM4x4
  soundingSpiTaken = true;
#endif
  digitalWrite(CS_SPI, LOW);          // every byte has its own chip select pulse
  delayMicroseconds(100);
  value = SPI_2.transfer(value);
  digitalWrite(CS_SPI, HIGH);
#ifdef RSM4x4
  soundingSpiTaken = false;
#endif
  delayMicroseconds(100);
  return value;
}

// Sends a request and, if n > 0, reads the answer into data. True when exactly n bytes came
// back with a correct checksum.
static bool rpm411Request(uint8_t command, uint16_t parameter, void *data, uint8_t n) {
  uint8_t b[28] = {command, 0, (uint8_t)parameter, (uint8_t)(parameter >> 8)};
  uint8_t len = 2;
  if (parameter) {
    b[1] = 2;
    len = 4;
  }
  uint16_t crc = crc16(b, len);
  b[len++] = crc;
  b[len++] = crc >> 8;
  b[len++] = 0;
  for (uint8_t i = 0; i < len; i++) rpm411Transfer(b[i]);
  if (n == 0) return true;

  // The factory firmware gives the module 465 us to prepare the answer. The module runs on the
  // clock we supply, so on the slower RC oscillator (16 or 8 MHz) it needs up to three times that.
  delayMicroseconds(rpm411ExternalClock ? 450 : 1500);
  for (uint8_t i = 0; i < sizeof(b); i++) b[i] = rpm411Transfer(0);
  crc = crc16(b, n + 1);
  if (b[0] != n || b[n + 1] != (crc & 0xFF) || b[n + 2] != (crc >> 8)) return false;
  memcpy(data, b + 1, n);
  return true;
}

static void rpm411SetError(bool error) {
  if (error != rpm411Error && xdataPortMode == 1) {
    xdataSerial.println(error ? F("[err]: RPM411 connection error") : F("[info]: RPM411 OK"));
  }
  rpm411Error = error;
}

// Looks for the module by reading its serial number.
void initRPM411(uint8_t attempts) {
  uint8_t serial[8];
  bool found = false;
  while (attempts-- && !(found = rpm411Request(3, 40, serial, sizeof(serial)))) delay(60);
  if (found) {
    for (uint8_t i = 0; i < 8; i++) {
      // Only printable characters: the serial number goes into the $NFW frame.
      const char c = (serial[i] > 0x20 && serial[i] < 0x7F && serial[i] != '|') ? serial[i] : '?';
      if (RPM411SerialNumber[i] != c) rpm411CoefficientCount = rpm411Attempts = 0;   // another module
      RPM411SerialNumber[i] = c;
    }
    if (rpm411FactorModule[0] && strcmp(rpm411FactorModule, RPM411SerialNumber)) rpm411PressureFactor = rpm411TypicalFactor;
  }
  rpm411SetError(!found);
}

// Pressure [hPa] from the ratio of the 15 pF reference to the sensor and the temperature t [C].
// Within a group the coefficients belong to the powers of the ratio, from 0 up. The seventh number,
// after the first group, is the scale of the ratio.
static float rpm411Polynomial(const uint8_t *groups, float ratio, float t) {
  const float *c = rpm411Coefficients;
  float pressure = 0, power = 1;
  for (uint8_t i = 0; i < 4; i++) {
    float sum = 0;
    for (uint8_t k = groups[i]; k > 0; k--) sum = sum * ratio + c[k - 1];
    pressure += power * sum;
    power *= t;
    c += groups[i] + (i == 0);
  }
  return pressure;
}

// One complete measurement. A damaged answer leaves the previous values in place; three in a
// row count as a fault.
void readRPM411() {
  static uint8_t failures = 0;
  uint8_t data[22];

  // Once, with the pauses of the factory firmware. After three damaged answers it goes on next time.
  for (uint8_t damaged = 0; rpm411CoefficientCount < 18 && damaged < 3;) {
    delay(60);
    if (rpm411Request(3, 100 + 10 * rpm411CoefficientCount, &rpm411Coefficients[rpm411CoefficientCount], 4)) rpm411CoefficientCount++;
    else damaged++;
  }

  delay(10);                                               // pause after a previous request
  rpm411Request(1, 0, nullptr, 0);
  delay(rpm411ExternalClock ? 200 : 550);                   // the factory firmware waits 167 ms, see above for the RC oscillator
  rpm411FrameValid = rpm411Request(2, 0, data, sizeof(data));

  if (rpm411FrameValid) {
    uint32_t n[3];
    float t, p;
    memcpy(n, data, 12);
    memcpy(&t, data + 14, 4);
    memcpy(&p, data + 18, 4);
    rpm411FrameValid = t > -100.0f && t < 100.0f && p > 0.1f && p < 1200.0f;   // false for NaN too
    if (rpm411FrameValid) {
      if (rpm411CoefficientCount == 18) {
        const float ratio = rpm411Coefficients[6] * (float)(n[1] - n[0]) / (float)(n[2] - n[0]);
        // The same result as in the module proves that the coefficients are right
        if (fabsf(rpm411Polynomial(rpm411ModuleGroups, ratio, t) - p) < 0.1f) {
          p = rpm411Polynomial(rpm411Groups, ratio, t);
          if (rpm411Attempts < 4 && xdataPortMode == 1) xdataSerial.println(F("[info]: RPM411 coefficients OK"));
          rpm411Attempts = 4;
        } else if (rpm411Attempts < 3) {
          rpm411CoefficientCount = 0;
          if (++rpm411Attempts == 3 && xdataPortMode == 1) xdataSerial.println(F("[warn]: RPM411 coefficients do not fit, using its own pressure"));
        } else if (rpm411Attempts == 4) {                   // they used to fit: somebody has changed the module
          rpm411CoefficientCount = rpm411Attempts = 0;
          rpm411SetError(true);
        }
      }
      rpm411InternalTemperature = t;
      rpm411Pressure = p;
      failures = 0;
      return;
    }
  }
  if (++failures >= 3) {
    failures = 0;
    rpm411SetError(true);
  }
}

// Air pressure. Between two calls the value follows the motion of the sonde: a change of
// altitude through air of known temperature changes the pressure by a known factor
// (hypsometric equation). In mode 1 that lets the filter smooth the RPM411 without lagging
// behind a climbing or falling sonde, and keeps the pressure going if the module fails in
// flight. Mode 2 is the same without the sensor, starting from the standard atmosphere.
void pressureHandler() {
  if (pressureMode == 0) return;

  bool measured = false;
  if (pressureMode == 1) {
    if (rpm411Error) initRPM411(1);
    if (!rpm411Error) {
      readRPM411();
      measured = rpm411FrameValid;
    }
  }

  static float lastAltitude = 0, lastOffset = 0;           // of the previous call
  static float lastPressure = 0;                           // at that altitude, 0 = none yet
  static float profile[48];                                // hPa at each full km, from the ground and the way up, 0 = none yet
  static bool  lastKnown = false;                          // that altitude was from the GPS
  static float offset = 0;
  static float    gapSum = 0;                              // of 1 / air temperature, since that altitude
  static uint32_t gapReadings = 0, gapFailures = 0, lastTime = 0;
  checkGps();                                              // there may be a new fix
  const float  age       = gps.altitude.age() * 0.001f;    // s since the last fix, huge if there was none
  const bool   known     = gpsOperationMode == 0 || (gpsUsable() && gps.altitude.updateTime() == gpsTrustedTime);   // not a 2D fix after it
  const bool   followed  = known && lastKnown;
  const bool   inFlight  = sondeInFlight();
  float        altitude  = lastAltitude;
  auto nearestKm = [&]() { return constrain((int)(altitude * 0.001f + 0.5f), 0, 47); };

  // The measured air temperature, kept as a difference from the standard atmosphere: when the boom
  // fails, the last known difference holds much longer than the last temperature would.
  float air = 0;                                           // K, virtual, 0 = not measured
  if (sensorBoomEnable && !sensorBoomMainTempError && mainTemperatureValue > -100 && mainTemperatureValue < 60) {
    air = virtualTemperature(mainTemperatureValue, 0.01f * humidityValue * factoryVaporSatP(mainTemperatureValue),
                             pressureValue > 0 ? pressureValue : 1000.0f);
  }
  auto updateOffset = [&]() {
    // Smoothed, or a single damaged reading right before a failure would count for the rest of the flight.
    // In a different layer, after a gap, the old difference says nothing.
    if (air > 0) offset += (lastPressure > 0 && fabsf(altitude - lastAltitude) < 1000.0f ? 0.2f : 1.0f) * (air - isaTemperature(altitude) - offset);
  };

  if (known) {
    altitude = geopotentialAltitude(gpsOperationMode == 0 ? gpsAlt : (float)gps.altitude.meters() + gps.verticalVelocity * age, gpsLat);
    updateOffset();
    if (pressureMode == 2 && !pressureStarted) {
      pressureValue   = isaPressure(altitude, seaLevelPressure);
      pressureStarted = true;
    } else if (lastPressure > 0 && (inFlight ? followed || !measured : !measured && (pressureMode == 2 || rpm411Error))) {
      // From the last known altitude to this one. The fix may have been lost for kilometres,
      // hence the layers: the temperature changes on the way. On the ground the pressure stands
      // still, so a single damaged reading does not make it follow the noise of the GPS altitude.
      // Without a sensor, begin at the nearest full km if that is closer. The pressure there has hardly changed
      // since the way up, while an error of 0.1 hPa at 30 km would grow to 10 hPa at the ground.
      const int   km    = nearestKm();
      const float level = 1000.0f * km;
      if ((pressureMode == 2 || rpm411Error) && profile[km] > 0 && fabsf(altitude - lastAltitude) > fabsf(altitude - level)) {
        lastAltitude = level;
        lastOffset   = offset;
        lastPressure = profile[km];
        gapReadings  = 0;
      }
      const uint8_t layers = 1 + (uint8_t)min(fabsf(altitude - lastAltitude) * 0.002f, 99.0f);
      const float   layer  = (altitude - lastAltitude) / layers;
      pressureValue = lastPressure;
      // A sonde that has been climbing all the time went through the layer evenly, so the mean of what it has
      // measured on the way is the temperature of that layer. Not for a damaged fix: there and back, the steps
      // have to cancel out.
      const float climbed = gps.verticalVelocity * 0.001f * (millis() - lastTime);
      if (gapReadings > 4 * gapFailures && fabsf(altitude - lastAltitude - climbed) < 0.5f * climbed) {
        pressureValue = hypsometricPressure(pressureValue, lastAltitude, altitude, gapReadings / gapSum);
      } else for (uint8_t i = 0; i < layers; i++) {
        const float middle = i + 0.5f;
        pressureValue = hypsometricPressure(pressureValue, 0, layer, isaTemperature(lastAltitude + middle * layer)
                                                                     + lastOffset + middle / layers * (offset - lastOffset));
      }
    }
  } else if (!measured && pressureMode == 2 && !pressureStarted) {
    pressureValue = seaLevelPressure;                      // no fix yet
  }

  if (measured) {
    // The ground check gives one factor, measured near 1000 hPa. With it the module still reads too low
    // higher up, by 0.36 hPa on average in 23 flights, the more the larger the factor (0.23 hPa per 0.001).
    const float drift = constrain(rpm411PressureFactor - 1.0f, 0.0f, 0.003f);
    float reading = rpm411Pressure * rpm411PressureFactor + drift * (230.0f - 0.23f * rpm411Pressure);
    // On the way down the air presses into the housing, with 0.72 of rho * v^2 / 2 in the same flights: 1 hPa
    // too much at 80 m/s and 10 hPa. For air of -45 C, close enough for such a small correction.
    const float speed = airSpeed();
    if (speed < 0) reading -= reading * 5.5e-6f * speed * speed;

    // On the ground the pressure stands still, so the steps between readings show how noisy this
    // module is (variance, hPa^2). The filter is set to that, up to a noise of 0.5 hPa.
    static float lastReading = 0, scatter = 0;
    const float step = reading - lastReading;
    lastReading = reading;
    if (!inFlight && fabsf(step) < 3.0f) scatter += 0.05f * (0.5f * step * step - scatter);
    const float noise = max(pressureKalmanError, min(scatter, 0.25f));

    // Take the reading as it is when there is nothing to follow: the first one, a sonde moving
    // without GPS, or a difference that noise cannot explain (over 1 hPa and 4 times the noise).
    const float diff = reading - pressureValue;
    if (!pressureStarted || (inFlight && !followed) || !(diff * diff <= max(1.0f, 16.0f * noise))) pressureValue = reading;
    else kalmanFilter(reading, pressureValue, pressureKalmanErrorEst, noise, pressureKalmanQ);
    pressureStarted = true;
  }

  if (!known && measured) {
    // Without a GPS to rely on, the altitude follows from the pressure, as in any other radiosonde.
    // With nothing to begin from, roughly.
    altitude += lastPressure > 0 ? 29.27f * (isaTemperature(altitude) + offset) * logf(lastPressure / pressureValue)
                                 : 7000.0f * logf(1013.25f / pressureValue);
    updateOffset();
    trackAltitude = altitude;
    trackTime     = millis();
  }
  if (known || measured) {
    if (pressureStarted) {
      const int   km    = nearestKm();
      const float level = 1000.0f * km;
      if (altitude >= lastAltitude) profile[km] = hypsometricPressure(pressureValue, altitude, level, isaTemperature(0.5f * (altitude + level)) + offset);
      lastPressure = pressureValue;
    }
    lastAltitude = altitude;
    lastOffset   = offset;
    lastKnown    = known;                                  // the readings cover a gap of the GPS, do not add it again
    lastTime     = millis();
    gapSum       = 0;
    gapReadings  = gapFailures = 0;
  } else if (inFlight) {
    if (air > 0) {
      gapSum += 1.0f / air;
      gapReadings++;
    } else gapFailures++;
  }

  if (xdataPortMode == 1) {
    static unsigned long _lastPresLog = 0;
    if (millis() - _lastPresLog >= 15000UL) {
      _lastPresLog = millis();
      xdataSerial.print(F("[pres]: "));
      xdataPrint(pressureValue, 1);
      xdataSerial.println(F(" hPa"));
    }
  }
}

float kalmanFilter(float measurement, float &est, float &err_est, float err_meas, float q) {
  // 1. Prediction Step
  err_est = err_est + q;

  // 2. Kalman Gain Calculation
  float kalman_gain = err_est / (err_est + err_meas);

  // 3. Update Step
  est = est + kalman_gain * (measurement - est);
  err_est = (1.0f - kalman_gain) * err_est;

  return est;
}

// Safety net: if the MCU ever takes a hard fault it would otherwise spin forever in the
// default handler (a dead sonde). Instead, reset so it recovers on its own.
extern "C" void HardFault_Handler(void) {
  restartSonde();
  while (1) {}
}
// The same for the C++ library. Its own version ends in an endless loop.
extern "C" void abort(void) {
  restartSonde();
  while (1) {}
}
// Nothing is printed through the C library, but the Arduino core would spend 350 bytes on it
extern "C" int _write(int, char*, int length) {
  return length;
}

void setup() {
  // Lets the programmer connect while the processor sleeps, see yield(). This keeps some of the
  // clocks running, so it ends after 15 minutes. Later it may have to connect under reset.
  DBGMCU->CR = DEBUG_ALWAYS | DBGMCU_CR_DBG_SLEEP;
  #ifdef RSM4x4
  DBGMCU->APB1FZR1 = DBGMCU_APB1FZR1_DBG_IWDG_STOP;
  #endif

  // Without measurements the regulator of the heater would see 0 C all the time and give full power
  if (!sensorBoomEnable || !humidityModuleEnable) humidityModuleHeating = false;

  pinMode(RED_LED_PIN, OUTPUT);
  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(PSU_SHUTDOWN_PIN, OUTPUT);
  pinMode(CS_RADIO_SPI, OUTPUT);
  pinMode(CS_SPI, OUTPUT);
  if (heaterPinControlAvail) {
    pinMode(HEAT_REF, OUTPUT);
  }
  pinMode(PULLUP_TM, OUTPUT);
  pinMode(PULLUP_HYG, OUTPUT);
  pinMode(SPST1, OUTPUT);
  pinMode(SPST2, OUTPUT);
  pinMode(SPST3, OUTPUT);
  pinMode(SPST4, OUTPUT);
  pinMode(SPDT1, OUTPUT);
  pinMode(SPDT2, OUTPUT);
  pinMode(SPDT3, OUTPUT);

  pinMode(HEAT_HUM1, OUTPUT);
  pinMode(HEAT_HUM2, OUTPUT);

  pinMode(GPS_RESET_PIN, OUTPUT);

  digitalWrite(PULLUP_TM, LOW);
  digitalWrite(PULLUP_HYG, LOW);
  digitalWrite(SPST1, LOW);
  digitalWrite(SPST2, LOW);
  digitalWrite(SPST3, LOW);
  digitalWrite(SPST4, LOW);
  digitalWrite(CS_SPI, HIGH);
  digitalWrite(CS_RADIO_SPI, HIGH);

  redLed();

  if (xdataPortMode == 1 || xdataPortMode == 4) {
    xdataSerial.begin(115200);
  } else if (xdataPortMode == 3) {
    xdataSerial.begin(9600);
  }

  setStage("01");
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: stage 01 - HW init");
#ifdef RSM4x4
    if (settingsState == SETTINGS_SAVED) xdataSerial.println(F("[info]: Saved settings in use"));
#endif
  }

  if (rsm4x4) {
    gpsSerial.begin(gpsBaudRate);
  } else if (rsm4x2) {
    gpsSerial.begin(gpsBaudRate);
  }

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Serial init ok");
  }

  if (rsm4x4) {
    analogReadResolution(12);
    if (xdataPortMode == 1) {
      xdataSerial.println("[info]: ADC 12bit ok");
    }
  }

  analogWriteResolution(8);    // Set PWM resolution
  analogWriteFrequency(1000);  // Set PWM frequency
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: PWM 8bit 1kHz ok");
  }

  // Clock for the RPM411, on PA8. The module counts its pressure oscillator against this
  // clock, so every wobble of it becomes pressure noise: about 1 hPa with the internal RC
  // oscillator, below 0.1 hPa with the external 24 MHz one, which is what the factory firmware
  // supplies. The RC oscillator is only for builds without the latter (clock_override.cpp).
  rpm411ExternalClock = __HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY);
  if (pressureMode == 1 && !foxHuntMode) {
    HAL_RCC_MCOConfig(RCC_MCO1, rpm411ExternalClock ? RCC_MCO1SOURCE_HSE : RCC_MCO1SOURCE_HSI, RCC_MCODIV_1);
  }
#ifdef RSM4x4
  if (rpm411ExternalClock) __HAL_RCC_HSI_DISABLE();   // was only the backup
#endif

  SPI_2.begin();
  digitalWrite(CS_RADIO_SPI, HIGH);  // Deselect the SI4432 CS pin
  digitalWrite(CS_SPI, HIGH);

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: SPI2 ok");
  }

  setStage("02");
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: stage 02 - GPS/radio init");
  }

  // The GPS is powered up a little further down, AFTER the reference/humidity heaters are
  // switched off - those draw ~180 mA and their switching noise degrades a GPS cold-start
  // fix, so the receiver must acquire with them off. Hold it on reset for now.
  // simultaneousGnssSetup decides whether that power-up happens here (so it acquires during
  // setup and calibration) or only after calibration.
  bool gpsStartEarly = (gpsOperationMode != 0) && simultaneousGnssSetup;
  shutdownGPS();

  digitalWrite(CS_RADIO_SPI, LOW);
  initSi4032();
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Si4032 regs ok");
  }

  setRadioPower(6);
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Si4032 PA=6 (50mW)");
  }

  writeRegister(0x72, 0x05);

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Si4032 dev=0x07");
  }

#ifdef RSM4x4
  nfcBegin();
  nfcHandler();                // the phone that switched the sonde on is still there. Not before the radio works: its temperature is in the data
#endif

  fsk4_bitDuration = (uint32_t)1000000 / horusBdr;  //horus 100baud delay calculation

  // Heaters OFF before the GPS powers up (see the note above). Done here, after the Si4032
  // is initialised, because on RSM4x2 the reference heater is switched through the Si4032.
  referenceHeaterOff();
  extHeaterHandler(false, 0, 0);
  selectSensorBoom(0, 0);      //turn off all sensor boom measurement circuits

  if (!weatherStationMode) startWatchdog();
  if (foxHuntMode) foxHuntModeLoop();   // never returns, and needs neither the GPS nor the sensors

  // Now bring the GPS up (heaters are off). simultaneousGnssSetup: on -> acquire during the
  // rest of setup and calibration; off -> it stays on reset and is started after calibration.
  if (gpsStartEarly) {
    startGPS();
    delay(1000);
    initGPS();
  }

  setStage("03");
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: stage 03 - boom/RPM411 init");
  }

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Boom/RPM411 init...");
  }

  if (pressureMode == 1) initRPM411(10);
  for (uint8_t i = 0; i < 3 && !pressureStarted; i++) pressureHandler();   // the first answer may come damaged

  orangeLed();

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: HW init done");
  }

  // The factory coefficients are absolute, only the NFW calibration has something to measure
  if (sensorBoomEnable && FACTORY_CAL_ACTIVE) {
    // ===== Factory (Vaisala) mode (both board families) =====
    // Optional factory-mode self-checks.
    if (factoryTemperatureCheck) {
      temperatureCheck();
    }
    if (factoryHumidityCheck && humidityModuleEnable) {
      humidityCheck();
    }
  }
  // ===== NFW mode: original startup calibration chain =====
  else if (sensorBoomEnable) {
    loadTypicalCalibration();
    if (restoreCalibration()) {
      if (xdataPortMode == 1) xdataSerial.println(F("[info]: Calibration kept"));
    } else {
      temperatureCalibration();

      if (reconditioningEnabled) {
        reconditioningPhase();
      }

      if (humidityModuleEnable && zeroHumidityCalibration) {
        zeroHumidityCheck();
      }
    }
    keepCalibration();
  }

  if (humidityCalibrationDebug) humidityRangeCalibration(0);

  // Bring the GPS up now if it was deliberately held on reset through calibration
  // (i.e. simultaneousGnssSetup was off, so it was not already started early above).
  if (!gpsStartEarly && gpsOperationMode != 0) {
    startGPS();
    delay(1000);
    initGPS();
  }

  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: Setup done, entering main loop");
  }

  for (int i = 0; i < 5; i++) {
    greenLed();
    delay(50);
    bothLedOff();
    delay(50);
  }

  if (weatherStationMode) weatherStationLoop();

  gpsHandler();

  /*
  if(xdataSerial.available() > 0) {
    xdataSerial.read(); 
    interfaceHandler(); 
    delay(5); 
  }*/

  setStage("04");
  if (xdataPortMode == 1) {
    xdataSerial.println("[info]: stage 04 - main loop start");
  }

  interfaceHandler();
  schedulerInit();

  sensorBoomHandler();

  bothLedOff();
}

void loop() {
  if (!weatherStationMode) schedulerLoop();
}

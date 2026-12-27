// Settings kept in the memory of the sonde. RSM4x4 and RSM4x5 only.
//
// CONFIG.h is compiled into the firmware. On these boards the settings listed below are also
// variables, which Ground Control reads and changes over the cable. The changed values stay in one
// page (2 KB) of the flash memory of the processor, without power as well. They count from the next
// start, and from then on instead of those in CONFIG.h.
//
// The page is a part of the firmware image: nothing else can get there, and new firmware always
// starts with the settings it was built with. It has a checksum. A page that does not agree with it,
// or that the processor cannot read, is not used at all: the sonde works with the settings from
// CONFIG.h, lights the red LED and tells Ground Control.
//
// Included once, after CONFIG.h, which is in the namespace "compiled".

#ifndef NFW_SETTINGS_H
#define NFW_SETTINGS_H

#include <type_traits>

// The two callsigns are macros in CONFIG.h
namespace compiled {
constexpr char callsignText[]        = CALLSIGN;
constexpr char horusV3CallsignText[] = HORUS_V3_CALLSIGN;
}
#undef CALLSIGN
#undef HORUS_V3_CALLSIGN
namespace compiled {
constexpr auto& CALLSIGN          = callsignText;
constexpr auto& HORUS_V3_CALLSIGN = horusV3CallsignText;
}

/* SWITCH (name)                       true or false
   NUMBER (name, lowest, highest)
   TEXT   (name, size)                 with the zero at the end
   TABLE  (name, count, lowest, highest)
   CHANNELS(name, count)               frequencies in MHz, zero after the last one
   The limits also keep the way back open: with a cut-off voltage above that of the batteries, a
   transmission without an end or a closed port no command would get through any more. */
#define NFW_SETTINGS(SWITCH, NUMBER, TEXT, TABLE, CHANNELS) \
  /* Section 2 - timing */ \
  NUMBER(pipTimeSyncSeconds, 0, 65535) \
  NUMBER(pipTimeSyncOffsetSeconds, 0, 65535) \
  NUMBER(horusV3TimeSyncSeconds, 0, 65535) \
  NUMBER(horusV3TimeSyncOffsetSeconds, 0, 65535) \
  NUMBER(horusTimeSyncSeconds, 0, 65535) \
  NUMBER(horusTimeSyncOffsetSeconds, 0, 65535) \
  NUMBER(aprsTimeSyncSeconds, 0, 65535) \
  NUMBER(aprsTimeSyncOffsetSeconds, 0, 65535) \
  NUMBER(rttyTimeSyncSeconds, 0, 65535) \
  NUMBER(rttyTimeSyncOffsetSeconds, 0, 65535) \
  NUMBER(morseTimeSyncSeconds, 0, 65535) \
  NUMBER(morseTimeSyncOffsetSeconds, 0, 65535) \
  /* Sections 3 to 9 - radio */ \
  SWITCH(radioEnablePA) \
  SWITCH(pipEnable) \
  NUMBER(pipFrequencyMhz, 240, 930) \
  NUMBER(pipLengthMs, 1, 10000) \
  NUMBER(pipRepeat, 1, 100) \
  NUMBER(pipRadioPower, 0, 7) \
  SWITCH(horusV3Enable) \
  CHANNELS(horusV3FreqTable, 16) \
  TEXT(HORUS_V3_CALLSIGN, 16) \
  NUMBER(horusV3RadioPower, 0, 7) \
  SWITCH(horusV3ExtraSensorsEnable) \
  NUMBER(horusBdr, 1, 65535) \
  NUMBER(horusPreambleLength, 1, 127) \
  SWITCH(horusEnable) \
  CHANNELS(horusFreqTable, 16) \
  NUMBER(horusPayloadId, 0, 65535) \
  NUMBER(horusRadioPower, 0, 7) \
  SWITCH(aprsEnable) \
  CHANNELS(aprsFreqTable, 16) \
  TEXT(aprsCall, 7) \
  TEXT(aprsComment, 201) \
  NUMBER(aprsSsid, 0, 15) \
  TEXT(aprsDigi, 7) \
  NUMBER(aprsDigiSsid, 0, 15) \
  NUMBER(aprsSymbolOverlay, 33, 126) \
  NUMBER(aprsSymTable, 33, 126) \
  NUMBER(aprsOperationMode, 1, 2) \
  NUMBER(aprsRadioPower, 0, 7) \
  TEXT(CALLSIGN, 17) \
  SWITCH(rttyEnable) \
  NUMBER(rttyFrequencyMhz, 240, 930) \
  NUMBER(rttyBitDelay, 1, 65535) \
  NUMBER(rttyRadioPower, 0, 7) \
  SWITCH(morseEnable) \
  NUMBER(morseFrequencyMhz, 240, 930) \
  NUMBER(morseUnitTime, 1, 1000) \
  NUMBER(morseRadioPower, 0, 7) \
  SWITCH(morseBeaconMode) \
  TEXT(morseBeaconText, 201) \
  NUMBER(morseBeaconRepeat, 1, 255) \
  SWITCH(soundingEnable) \
  NUMBER(soundingFrequencyMhz, 240, 930) \
  NUMBER(soundingRadioPower, 0, 7) \
  TEXT(soundingCallsign, 11) \
  /* Sections 10 and 10b - fox hunt, weather station */ \
  SWITCH(foxHuntMode) \
  SWITCH(foxHuntFmMelody) \
  SWITCH(foxHuntCwTone) \
  SWITCH(foxHuntMorseMarker) \
  TEXT(foxMorseMsg, 201) \
  SWITCH(foxHuntLowVoltageAdditionalMarker) \
  TEXT(foxMorseMsgVbat, 201) \
  NUMBER(foxHuntFrequency, 240, 930) \
  NUMBER(foxHuntTransmissionDelay, 0, 65535) \
  NUMBER(foxHuntRadioPower, 0, 7) \
  SWITCH(weatherStationMode) \
  NUMBER(stationReportInterval, 60, 65535) \
  NUMBER(stationReportSpread, 0, 32767) \
  NUMBER(stationReconditioningHours, 0, 65535) \
  /* Sections 11 to 13 - LEDs, port, power */ \
  SWITCH(ledStatusEnable) \
  NUMBER(ledAutoDisableHeight, -32768, 32767) \
  NUMBER(xdataPortMode, 1, 4) \
  NUMBER(xdataListInterval, 100, 65535) \
  NUMBER(ozonePumpTime, 1, 120) \
  NUMBER(ozoneBackgroundCurrent, 0, 1) \
  NUMBER(vBatWarnValue, 0, 10) \
  NUMBER(batteryCutOffVoltage, 0, 3) \
  SWITCH(ultraPowerSaveAfterLanding) \
  /* Section 14 - GNSS */ \
  NUMBER(gpsOperationMode, 0, 2) \
  SWITCH(m10ConstellationOptimization) \
  SWITCH(m10AggressiveOpt) \
  SWITCH(m10CyclicTracking) \
  NUMBER(m10CyclicPeriodSec, 2, 120) \
  SWITCH(m10SuperS) \
  SWITCH(ubloxGpsAirborneMode) \
  NUMBER(gpsUpdateRateHz, 1, 4) \
  NUMBER(gpsDynamicModel, 0, 8) \
  NUMBER(gpsSecondaryGnss, 0, 2) \
  SWITCH(gpsQzssEnable) \
  SWITCH(gpsSbasEnable) \
  SWITCH(gpsAssistNowAutonomous) \
  SWITCH(gpsSpoofingDetection) \
  SWITCH(gpsHardwareJammingMonitor) \
  NUMBER(gpsTrackingProfile, 0, 2) \
  NUMBER(gpsTimeoutWatchdog, 0, 4e9) \
  SWITCH(improvedGpsPerformance) \
  SWITCH(disableGpsImprovementInFlight) \
  NUMBER(improvedGpsHoldAfterFix, 0, 4e9) \
  SWITCH(simultaneousGnssSetup) \
  NUMBER(gpsLat, -90, 90) \
  NUMBER(gpsLong, -180, 180) \
  NUMBER(gpsAlt, -1000, 100000) \
  /* Sections 15 and 15b - sensor boom, factory calibration */ \
  SWITCH(sensorBoomEnable) \
  SWITCH(sensorBoomPowerSaving) \
  NUMBER(sensorBoomPowerSavingInterval, 1000, 4e9) \
  NUMBER(sensorCalibrationMode, 1, 2) \
  NUMBER(factoryRefResistorLow, 1, 1e6) \
  NUMBER(factoryRefResistorHigh, 1, 1e6) \
  NUMBER(factoryRefCapLow, 0, 1000) \
  NUMBER(factoryRefCapHigh, 1, 1000) \
  NUMBER(factoryTaylorT0, -1e30, 1e30) \
  NUMBER(factoryTaylorT1, -1e30, 1e30) \
  NUMBER(factoryTaylorT2, -1e30, 1e30) \
  NUMBER(factoryCalT, -1e30, 1e30) \
  NUMBER(factoryPolyT0, -1e30, 1e30) \
  NUMBER(factoryPolyT1, -1e30, 1e30) \
  NUMBER(factoryTaylorTU0, -1e30, 1e30) \
  NUMBER(factoryTaylorTU1, -1e30, 1e30) \
  NUMBER(factoryTaylorTU2, -1e30, 1e30) \
  NUMBER(factoryCalTU, -1e30, 1e30) \
  NUMBER(factoryPolyTrh0, -1e30, 1e30) \
  NUMBER(factoryPolyTrh1, -1e30, 1e30) \
  NUMBER(factoryCalibU0, -1e30, 1e30) \
  NUMBER(factoryCalibU1, -1e30, 1e30) \
  TABLE(factoryMatrixU, 42, -1e30, 1e30) \
  TABLE(factoryCorHp, 3, -1e30, 1e30) \
  TABLE(factoryCorHt, 12, -1e30, 1e30) \
  SWITCH(factoryTemperatureCheck) \
  SWITCH(factoryHumidityCheck) \
  TEXT(boomSerialNumber, 17) \
  NUMBER(cpuTempSensorVoltageAt25degC, 0, 5) \
  SWITCH(solarRadiationCorrection) \
  SWITCH(humidityLagCorrection) \
  /* Sections 16 to 18 - NFW calibration, pressure */ \
  NUMBER(mainTemperatureScale, 0.5, 2) \
  NUMBER(extHeaterTemperatureScale, 0.5, 2) \
  SWITCH(autoHumidityModuleTemperatureCorrection) \
  SWITCH(autoTemperatureCalibration) \
  NUMBER(autoTemperatureCalibrationMethod, 1, 2) \
  NUMBER(environmentStartupAirTemperature, -100, 100) \
  SWITCH(humidityModuleEnable) \
  SWITCH(reconditioningEnabled) \
  NUMBER(reconditioningTemperature, 0, 160) \
  SWITCH(zeroHumidityCalibration) \
  NUMBER(drySensorCapacitance, 0, 100) \
  NUMBER(humidityRangeScale, 0.5, 2) \
  SWITCH(humidityCalibrationDebug) \
  NUMBER(pressureMode, 0, 2) \
  NUMBER(seaLevelPressure, 500, 1200) \
  NUMBER(rpm411PressureFactor, 0.9, 1.1) \
  TEXT(rpm411FactorModule, 17) \
  /* Sections 19 to 24 - heating, flight, system */ \
  SWITCH(referenceHeating) \
  NUMBER(referenceAreaTargetTemperature, -40, 40) \
  SWITCH(humidityModuleHeating) \
  SWITCH(heatersPowerOptimisation) \
  NUMBER(lowAltitudeFastTxThreshold, 0, 65535) \
  SWITCH(privateLandingModeEnable) \
  NUMBER(privateLandingAltitudeThreshold, 0, 65535) \
  NUMBER(pipPrivateFreq, 240, 930) \
  NUMBER(horusV3PrivateFreq, 240, 930) \
  NUMBER(horusPrivateFreq, 240, 930) \
  NUMBER(aprsPrivateFreq, 240, 930) \
  NUMBER(rttyPrivateFreq, 240, 930) \
  NUMBER(morsePrivateFreq, 240, 930) \
  NUMBER(flightStartClimbThreshold, 1, 65535) \
  NUMBER(flightBaselineSettleTime, 0, 65535) \
  NUMBER(burstDetectionThreshold, 1, 65535) \
  SWITCH(autoResetEnable) \
  NUMBER(buttonMode, 0, 2) \
  SWITCH(nfcEnable) \
  SWITCH(dataRecorderEnable) \
  NUMBER(dataRecorderInterval, 1000, 4e9) \
  SWITCH(dataRecorderFlightNoiseFiltering)

// The rest of CONFIG.h stays as it was compiled
using compiled::rttyBits;
using compiled::rttyStopBits;
using compiled::gpsSatsWarnValue;
using compiled::gpsPowerSaveDebounce;
using compiled::radioSilenceDuration;
using compiled::humidityCalibrationTimeout;
using compiled::humidityCalibrationMeasurementTemperature;
using compiled::rpm411TypicalFactor;
using compiled::defrostingOffset;
using compiled::humidityModuleHeatingTemperatureThreshold;
using compiled::lowAltitudeFastTxDuration;
using compiled::lowAltitudeFastTxInterval;
using compiled::aprsToneCalibrationMode;
using compiled::aprsDest;
using compiled::pressureKalmanError;
using compiled::pressureKalmanQ;
using compiled::pressureKalmanErrorEst;
using compiled::extHeaterProportionalK;
using compiled::extHeaterIntegralK;
using compiled::extHeaterDerivativeK;
using compiled::nfwBuildId;

// ---- The variables ------------------------------------------------------------------------------
#define NFW_SWITCH(name)              bool name;
#define NFW_NUMBER(name, low, high)   std::remove_cv_t<decltype(compiled::name)> name;
#define NFW_TEXT(name, size)          char name[size]; \
                                      static_assert(sizeof(compiled::name) <= size, #name " is too long");
#define NFW_TABLE(name, count, low, high) float name[count]; \
                                      static_assert(sizeof(compiled::name) == sizeof(name), #name " has a wrong number of values");
#define NFW_CHANNELS(name, count)     float name[count]; \
                                      static_assert(sizeof(compiled::name) <= sizeof(name), #name " has too many frequencies");
NFW_SETTINGS(NFW_SWITCH, NFW_NUMBER, NFW_TEXT, NFW_TABLE, NFW_CHANNELS)
#undef NFW_SWITCH
#undef NFW_NUMBER
#undef NFW_TEXT
#undef NFW_TABLE
#undef NFW_CHANNELS

// ---- The list of them ---------------------------------------------------------------------------
struct Setting {
  const char* name;
  void*       value;
  const void* fromConfig;          // the value in CONFIG.h
  float       low, high;
  uint8_t     size, configSize;    // bytes. A text or a list of frequencies in CONFIG.h can be shorter
  char        type;                // b = switch, B H L = unsigned 8, 16, 32 bits, a h = signed 8, 16 bits, f = float, s = text, q = frequencies
};

constexpr char settingType(const bool&)          { return 'b'; }
constexpr char settingType(const char&)          { return 'B'; }
constexpr char settingType(const uint8_t&)       { return 'B'; }
constexpr char settingType(const uint16_t&)      { return 'H'; }
constexpr char settingType(const unsigned int&)  { return 'L'; }
constexpr char settingType(const unsigned long&) { return 'L'; }
constexpr char settingType(const int8_t&)        { return 'a'; }
constexpr char settingType(const int16_t&)       { return 'h'; }
constexpr char settingType(const float&)         { return 'f'; }

#define NFW_ROW(name, low, high, type) { #name, &name, &compiled::name, low, high, sizeof(name), sizeof(compiled::name), type },
#define NFW_SWITCH(name)                  NFW_ROW(name, 0, 1, 'b')
#define NFW_NUMBER(name, low, high)       NFW_ROW(name, low, high, settingType(name))
#define NFW_TEXT(name, size)              NFW_ROW(name, 0, 0, 's')
#define NFW_TABLE(name, count, low, high) NFW_ROW(name, low, high, 'f')
#define NFW_CHANNELS(name, count)         NFW_ROW(name, 240, 930, 'q')     // the range of the Si4032
static const Setting settingsList[] = { NFW_SETTINGS(NFW_SWITCH, NFW_NUMBER, NFW_TEXT, NFW_TABLE, NFW_CHANNELS) };
#undef NFW_SWITCH
#undef NFW_NUMBER
#undef NFW_TEXT
#undef NFW_TABLE
#undef NFW_CHANNELS
#undef NFW_ROW

constexpr uint16_t settingsCount = sizeof(settingsList) / sizeof(settingsList[0]);

#define NFW_SWITCH(name)                  + sizeof(name)
#define NFW_NUMBER(name, low, high)       + sizeof(name)
#define NFW_TEXT(name, size)              + sizeof(name)
#define NFW_TABLE(name, count, low, high) + sizeof(name)
#define NFW_CHANNELS(name, count)         + sizeof(name)
constexpr uint32_t settingsBytes = 0 NFW_SETTINGS(NFW_SWITCH, NFW_NUMBER, NFW_TEXT, NFW_TABLE, NFW_CHANNELS);
#undef NFW_SWITCH
#undef NFW_NUMBER
#undef NFW_TEXT
#undef NFW_TABLE
#undef NFW_CHANNELS

// ---- The page in the flash memory ---------------------------------------------------------------
constexpr uint32_t settingsPageBytes = 2048;
constexpr uint32_t settingsMagic     = 0x4357464E;     // "NFWC"

struct SettingsHeader {
  uint32_t magic;
  uint32_t layout;                 // checksum of the list above: names, types and sizes
  uint32_t bytes;                  // = settingsBytes
  uint32_t check;                  // CRC-32 of the values
};
constexpr uint32_t settingsRounded = (settingsBytes + 7) / 8 * 8;   // the memory is written 8 bytes at a time
static_assert(sizeof(SettingsHeader) + settingsRounded <= settingsPageBytes, "The settings do not fit in one page");

struct SettingsPage {
  uint8_t bytes[settingsPageBytes];
  constexpr SettingsPage() : bytes() { for (uint8_t& b : bytes) b = 0xFF; }     // erased memory
};
static const SettingsPage settingsPage __attribute__((used, aligned(2048)));

// Its content is not known to the compiler, it changes while the sonde works
static const volatile uint32_t* settingsFlash() { return reinterpret_cast<const volatile uint32_t*>(&settingsPage); }

// The values one after another in the order of the list: those that count since the start, then with
// the changes from Ground Control. The variables themselves can change in use, gpsLat for example.
static uint32_t settingsImage[settingsRounded / 4];

enum SettingsState : uint8_t { SETTINGS_COMPILED, SETTINGS_SAVED, SETTINGS_DAMAGED };
static SettingsState settingsState = SETTINGS_COMPILED;

/* The flash memory corrects one wrong bit in 8 bytes and reports two. A page whose writing was cut
   short by a loss of power can be like that, and to read it calls this handler. The one of the Arduino
   core never returns, so the sonde would restart for ever. */
static volatile bool flashUnreadable = false;
extern "C" void NMI_Handler(void) {
  if (FLASH->ECCR & FLASH_ECCR_ECCD) {
    FLASH->ECCR |= FLASH_ECCR_ECCD;            // writing 1 clears it
    flashUnreadable = true;
    return;
  }
  NVIC_SystemReset();
}

static uint32_t crc32(uint32_t crc, const void* data, uint32_t size) {
  for (const uint8_t* p = (const uint8_t*)data; size--; p++) {
    crc ^= *p;
    for (uint8_t i = 0; i < 8; i++) crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320UL : 0);
  }
  return crc;
}

static uint32_t settingsLayout() {
  uint32_t crc = 0xFFFFFFFFUL;
  for (const Setting& s : settingsList) {
    crc = crc32(crc, s.name, strlen(s.name));
    crc = crc32(crc, &s.size, 1);
    crc = crc32(crc, &s.type, 1);
  }
  return crc;
}

static void settingsFromConfig() {
  for (const Setting& s : settingsList) {
    memset(s.value, 0, s.size);
    memcpy(s.value, s.fromConfig, s.configSize);
  }
}
static void settingsToImage() {
  uint8_t* p = (uint8_t*)settingsImage;
  for (const Setting& s : settingsList) { memcpy(p, s.value, s.size); p += s.size; }
}
static void settingsFromImage() {
  const uint8_t* p = (const uint8_t*)settingsImage;
  for (const Setting& s : settingsList) { memcpy(s.value, p, s.size); p += s.size; }
}

static bool settingValid(const Setting& s, const uint8_t* bytes) {
  if (s.type == 's') {
    for (uint8_t i = 0; i < s.size; i++) {
      if (!bytes[i]) return true;
      if (bytes[i] < ' ' || bytes[i] == 127) return false;
    }
    return false;                              // no end
  }
  const uint8_t width = s.type == 'f' || s.type == 'q' || s.type == 'L' ? 4 : s.type == 'H' || s.type == 'h' ? 2 : 1;
  for (uint8_t i = 0; i < s.size; i += width) {
    float v;
    switch (s.type) {
      case 'f': case 'q': memcpy(&v, bytes + i, 4); break;
      case 'L': { uint32_t n; memcpy(&n, bytes + i, 4); v = n; break; }
      case 'H': { uint16_t n; memcpy(&n, bytes + i, 2); v = n; break; }
      case 'h': { int16_t  n; memcpy(&n, bytes + i, 2); v = n; break; }
      case 'a': v = (int8_t)bytes[i]; break;
      default:  v = bytes[i];
    }
    if (s.type == 'q' && i && v == 0) return true;
    if (!(v >= s.low && v <= s.high)) return false;                  // NaN as well
  }
  return true;
}

// The first setting with a value that cannot be, or that does not go with the others. nullptr = none
static const char* settingsFault() {
  const uint8_t* p = (const uint8_t*)settingsImage;
  for (const Setting& s : settingsList) {
    if (!settingValid(s, p)) return s.name;
    p += s.size;
  }
  settingsFromImage();
  if (weatherStationMode && foxHuntMode) return "foxHuntMode";
  if (stationReportSpread > stationReportInterval / 2) return "stationReportSpread";
  if (xdataPortMode == 2 || (xdataPortMode == 3 && (weatherStationMode || foxHuntMode))) return "xdataPortMode";
  if (foxHuntMode && !foxHuntFmMelody && !foxHuntCwTone && !foxHuntMorseMarker) return "foxHuntFmMelody";
  if (horusV3Enable && !horusV3CallsignOk(HORUS_V3_CALLSIGN)) return "HORUS_V3_CALLSIGN";
  return nullptr;
}

static bool settingsPageErased() {
  const volatile uint32_t* p = settingsFlash();
  for (uint32_t i = 0; i < settingsPageBytes / 4; i++) if (p[i] != 0xFFFFFFFFUL) return false;
  return !flashUnreadable;
}

// Before setup() and before any variable that is computed from a setting
static void __attribute__((constructor(102))) settingsLoad() {
  settingsFromConfig();
  settingsToImage();
  if (settingsPageErased()) return;

  SettingsHeader header;
  uint32_t* h = (uint32_t*)&header;
  const volatile uint32_t* p = settingsFlash();
  for (uint32_t i = 0; i < sizeof(header) / 4; i++) h[i] = *p++;
  if (header.magic == settingsMagic && header.layout == settingsLayout() && header.bytes == settingsBytes) {
    for (uint32_t& word : settingsImage) word = *p++;
    if (!flashUnreadable && crc32(0xFFFFFFFFUL, settingsImage, settingsRounded) == header.check && !settingsFault()) {
      settingsState = SETTINGS_SAVED;          // settingsFault() has already put them in place
      return;
    }
  }
  flashUnreadable = false;
  settingsState = SETTINGS_DAMAGED;
  settingsFromConfig();
  settingsToImage();
}

// Erases the page and writes the image into it, or only erases it. True if it reads back as it should.
static bool settingsWrite(bool values) {
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);                     // an old one would stop the work below
  FLASH_EraseInitTypeDef erase;
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks     = FLASH_BANK_1;
  erase.Page      = ((uint32_t)&settingsPage - FLASH_BASE) / settingsPageBytes;
  erase.NbPages   = 1;
  uint32_t failedPage;
  bool done = HAL_FLASHEx_Erase(&erase, &failedPage) == HAL_OK;

  SettingsHeader header = { settingsMagic, settingsLayout(), settingsBytes, crc32(0xFFFFFFFFUL, settingsImage, settingsRounded) };
  if (values) {
    auto write = [&done](uint32_t offset, const void* data, uint32_t size) {
      for (uint32_t i = 0; done && i < size; i += 8) {
        uint64_t part;
        memcpy(&part, (const uint8_t*)data + i, 8);
        done = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)&settingsPage + offset + i, part) == HAL_OK;
      }
    };
    write(sizeof(header), settingsImage, settingsRounded);
    write(0, &header, sizeof(header));         // last: without it the page does not count
  }
  HAL_FLASH_Lock();

  // Read the memory itself and not what the processor remembers of it
  __HAL_FLASH_DATA_CACHE_DISABLE();
  __HAL_FLASH_DATA_CACHE_RESET();
  __HAL_FLASH_DATA_CACHE_ENABLE();
  flashUnreadable = false;
  if (!values) return settingsPageErased();
  const volatile uint32_t* p = settingsFlash();
  for (uint32_t i = 0; i < sizeof(header) / 4; i++) done = done && *p++ == ((const uint32_t*)&header)[i];
  for (uint32_t word : settingsImage) done = done && *p++ == word;
  return done && !flashUnreadable;
}

#endif  // NFW_SETTINGS_H

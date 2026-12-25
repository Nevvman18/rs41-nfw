#ifndef __ATMOSPHERE_H
#define __ATMOSPHERE_H

// ------------------------------------------------------------------------
// [RS41-NFW-SA] Source-Available Module - this ENTIRE file is NOT under GPL-3.0.
// It is covered by the RS41-NFW Source-Available License. See LICENSING.md and
// LICENSE.source-available.
//
// Atmospheric physics used by the measurement chain. Pure single-precision functions
// with no hardware access, so the very same code can be run and checked on a PC.
// ------------------------------------------------------------------------

#include <stdint.h>

// Geometric GPS altitude [m] -> geopotential altitude [m], the height used by every
// barometric formula. The difference is about 140 m at 30 km.
float geopotentialAltitude(float altitude, float latitudeDeg);

// ICAO standard atmosphere at a geopotential altitude [m].
float isaTemperature(float altitude);                            // K
float isaPressure(float altitude, float seaLevelPressure);       // hPa

// Pressure after moving from geopotential altitude h1 to h2 through air of mean virtual
// temperature tvMean [K] (hypsometric equation).
float hypsometricPressure(float p1, float h1, float h2, float tvMean);

// Pressure reduced to sea level [hPa]: the altimeter setting (QNH), which is what weather networks
// exchange. From the pressure [hPa] at a station and its altitude [m].
float altimeterSetting(float pressureHpa, float altitude);

// Dew point over water [C] from air temperature [C] and relative humidity [%].
float dewPoint(float tempC, float humidity);

// Virtual temperature [K] from air temperature [C], vapour pressure [Pa] and pressure [hPa].
float virtualTemperature(float tempC, float vapourPressurePa, float pressureHpa);

// Sine of the solar elevation. utcSeconds = seconds since 00:00 UTC of the given date.
float solarElevationSin(uint16_t year, uint8_t month, uint8_t day, uint32_t utcSeconds,
                        float latitudeDeg, float longitudeDeg);

// How much the sun overheats the RS41 temperature sensor at a given irradiance [W/m2]
// absorbed at normal incidence. Lee et al., AMT 15, 1107 (2022), eq. 11.
float solarSensorHeating(float tempC, float pressureHpa, float ventilation, float irradiance);

// Effective irradiance [W/m2] on the sensor of a rotating sonde: attenuated direct sunlight
// plus light reflected by the ground and clouds.
float solarEffectiveIrradiance(float elevationSin, float pressureHpa, float altitude);

#endif

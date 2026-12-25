// ------------------------------------------------------------------------
// [RS41-NFW-SA] Source-Available Module - this ENTIRE file is NOT under GPL-3.0.
// It is covered by the RS41-NFW Source-Available License. See LICENSING.md and
// LICENSE.source-available.
//
// See atmosphere.h. Sources:
//   [KRISS]  Lee et al., Atmos. Meas. Tech. 15, 1107-1121 (2022): RS41 radiation error
//            measured in a climate chamber, https://doi.org/10.5194/amt-15-1107-2022
//   [GRUAN]  von Rohden et al., Atmos. Meas. Tech. 15, 383-405 (2022): independent
//            measurement and radiation model, https://doi.org/10.5194/amt-15-383-2022
// ------------------------------------------------------------------------

#include "atmosphere.h"
#include <math.h>

static const float G_OVER_R      = 0.0341632f;   // g0 / Rd for dry air [K/m]
static const float DEG           = 0.01745329f;  // degrees -> radians
static const float SOLAR_CONST   = 1361.0f;      // W/m2 at the top of the atmosphere
static const float GROUND_ALBEDO = 0.30f;        // mean reflectivity of Earth with clouds

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Small stand-ins for sinf, cosf and sqrtf. The library versions take 5 KB of flash, too much
// for the RSM4x2; these are accurate to 0.0001 degrees and 1 ppm, and faster.
static float sinDeg(float x) {
  x -= 360.0f * (float)(int32_t)(x / 360.0f + (x < 0.0f ? -0.5f : 0.5f));   // to -180..180
  if (x > 90.0f) x = 180.0f - x;
  else if (x < -90.0f) x = -180.0f - x;
  x *= DEG;
  float x2 = x * x;
  return x * (0.9999966f + x2 * (-0.16664824f + x2 * (0.00830629f - 0.00018363f * x2)));
}
static float cosDeg(float x) { return sinDeg(x + 90.0f); }
static float squareRoot(float x) { return x > 0.0f ? expf(0.5f * logf(x)) : 0.0f; }

float geopotentialAltitude(float altitude, float latitudeDeg) {
  const float R = 6371000.0f;
  float gRatio = 1.0f - 0.0026373f * cosDeg(2.0f * latitudeDeg);   // gravity at this latitude / g0
  return gRatio * altitude * (R / (R + altitude));
}

float isaTemperature(float h) {
  if (h < 11000.0f) return 288.15f - 0.0065f * h;
  if (h < 20000.0f) return 216.65f;
  if (h < 32000.0f) return 216.65f + 0.0010f * (h - 20000.0f);
  return 228.65f + 0.0028f * (h - 32000.0f);
}

float isaPressure(float h, float p0) {
  float pb, tb, lapse, hb;
  if (h < 11000.0f)      { pb = 1.0f;         tb = 288.15f; lapse = -0.0065f; hb = 0.0f;     }
  else if (h < 20000.0f) { pb = 0.22336105f;  tb = 216.65f; lapse = 0.0f;     hb = 11000.0f; }
  else if (h < 32000.0f) { pb = 0.05403293f;  tb = 216.65f; lapse = 0.0010f;  hb = 20000.0f; }
  else                   { pb = 0.008566672f; tb = 228.65f; lapse = 0.0028f;  hb = 32000.0f; }
  float exponent;
  if (lapse == 0.0f) exponent = -G_OVER_R * (h - hb) / tb;
  else               exponent = -G_OVER_R / lapse * logf(1.0f + lapse * (h - hb) / tb);
  return p0 * pb * expf(exponent);
}

float hypsometricPressure(float p1, float h1, float h2, float tvMean) {
  return p1 * expf(-G_OVER_R * (h2 - h1) / tvMean);
}

float altimeterSetting(float p, float altitude) {
  const float n = 0.190263f;                                           // R * lapse / g of the standard atmosphere
  return expf(logf(expf(n * logf(p)) + 8.41727e-5f * altitude) / n);   // 1013.25^n * 0.0065 / 288.15
}

float dewPoint(float t, float rh) {
  float g = logf(0.01f * rh) + 17.625f * t / (243.04f + t);            // Magnus formula, Alduchov and Eskridge 1996
  return 243.04f * g / (17.625f - g);
}

float virtualTemperature(float tempC, float vapourPressurePa, float pressureHpa) {
  // vapour pressure in Pa / (100 * hPa) is the mole fraction of water
  return (tempC + 273.15f) / (1.0f - 0.378f * vapourPressurePa / (100.0f * pressureHpa));
}

float solarElevationSin(uint16_t year, uint8_t month, uint8_t day, uint32_t utcSeconds,
                        float lat, float lon) {
  // Low-precision solar position from the Astronomical Almanac (good to ~0.02 degrees).
  // Days since 2000-01-01 12:00 UTC, whole days kept as an integer to preserve float precision.
  int32_t y = year, m = month;
  int32_t jdn = (1461L * (y + 4800 + (m - 14) / 12)) / 4 + (367L * (m - 2 - 12 * ((m - 14) / 12))) / 12
              - (3L * ((y + 4900 + (m - 14) / 12) / 100)) / 4 + day - 32075L;
  float dayFraction = (float)((int32_t)utcSeconds - 43200L) / 86400.0f;
  float n = (float)(jdn - 2451545L) + dayFraction;

  float meanLongitude = 280.460f + 0.9856474f * n;                     // degrees
  float g      = 357.528f + 0.9856003f * n;                            // mean anomaly
  float centre = 1.915f * sinDeg(g) + 0.020f * sinDeg(2.0f * g);       // degrees
  float lambda = meanLongitude + centre;                               // ecliptic longitude
  float sinDecl = 0.397777f * sinDeg(lambda);
  float cosDecl = squareRoot(1.0f - sinDecl * sinDecl);
  float eqOfTime = -centre + 2.466f * sinDeg(2.0f * lambda) - 0.053f * sinDeg(4.0f * lambda);   // degrees

  float hourAngle = dayFraction * 360.0f + lon + eqOfTime;
  return sinDeg(lat) * sinDecl + cosDeg(lat) * cosDecl * cosDeg(hourAngle);
}

float solarEffectiveIrradiance(float s, float p, float altitude) {
  // From altitude the sun stays visible below the horizontal, down to the dip of the
  // horizon (0.0321 deg * sqrt(h), [GRUAN] eq. 7). Fade out over that range.
  float visible = 1.0f;
  if (s < 0.0f) {
    float dipSin = 5.603e-4f * squareRoot(altitude);
    if (dipSin <= 0.0f || -s >= dipSin) return 0.0f;                   // night
    visible = 1.0f + s / dipSin;
    s = 0.0f;
  }

  // Direct beam: clear-sky transmission (Meinel) through the air still above the sonde.
  const float r = 708.0f;                                              // Earth radius / scale height
  float airMass = squareRoot(r * r * s * s + 2.0f * r + 1.0f) - r * s;
  float direct  = SOLAR_CONST * expf(-0.35667f * expf(0.678f * logf(airMass * p / 1013.25f)));
  // In the troposphere take the mean of a clear and an overcast sky, as GRUAN does.
  direct *= 1.0f - 0.5f * clampf((p - 200.0f) / 500.0f, 0.0f, 1.0f);

  // Share of the beam caught by the 45 deg tilted boom averaged over the sonde's rotation:
  // [KRISS] eq. 18. Its exact integral is s*cos45 above 45 deg; below, this fit is within 0.5 %.
  float s2 = s * s;
  float exposure = 0.70711f * ((s < 0.70711f) ? 0.63662f + 0.564f * s2 * s2 * s2 : s);

  float reflected = GROUND_ALBEDO * SOLAR_CONST * s;
  return visible * (direct * exposure + reflected);
}

float solarSensorHeating(float t, float p, float v, float irradiance) {
  // The fit was measured over -67..20 C, 5..500 hPa and 4..7 m/s; hold it at the edges
  // instead of extrapolating (up to 1000 hPa it still agrees with the maker's own table).
  t = clampf(t, -75.0f, 25.0f);
  float logP = 0.4342945f * logf(clampf(p, 4.0f, 1050.0f));
  float a = -3.69e-3f * t + 1.25f;
  float b =  2.84e-3f * t - 0.598f;
  float c = -5.38e-4f * t + 0.0866f;
  float dT = a + (b + c * logP) * logP - 0.027f * (clampf(v, 4.0f, 7.0f) - 5.0f);
  if (dT <= 0.0f) return 0.0f;
  if (v > 7.0f) dT *= squareRoot(7.0f / v);                                 // forced convection grows with sqrt(v)
  return dT * irradiance / 980.0f;
}

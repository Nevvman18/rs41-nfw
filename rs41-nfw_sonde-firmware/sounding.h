// NFW Sounding Protocol: everything the sonde measures, every second. RSM4x4 and RSM4x5 only.
//
// Made like the signal of a radiosonde: GFSK with 4800 bits per second, and so much error correction that
// a sixth of the frame can be wrong. The Sounding Software receives it with an RTL-SDR stick.
//
//   40 bytes   0xAA, as many as an RS41 sends: a short tone that can be heard on any radio. The last four of
//              them are what the receiver finds the signal with
//   6 bytes    soundingSync
//   111 bytes  data, see soundingData() in the main file. The last two are the CRC-16 of the others
//   64 bytes   Reed-Solomon code over the data: 32 wrong bytes are corrected anywhere in the 175
//
// The first bit is the highest one of a byte. Data and code are XORed with a pseudo-random sequence (PN9),
// otherwise a run of equal bits would leave the receiver without anything to follow.
//
// A frame takes 0.37 s, and the sonde does not wait for it: the radio sends from its own memory of 64 bytes,
// which is filled up every few milliseconds by soundingFeed(). Meanwhile everything else goes on, except
// the reading of the sensor boom, which a transmission would disturb.

#ifndef NFW_SOUNDING_H
#define NFW_SOUNDING_H

constexpr uint32_t soundingInterval   = 1000;             // ms from one frame to the next
constexpr uint16_t soundingBaud       = 4800;
constexpr uint8_t  soundingSync[]     = {0xAA, 0xAA, 0xAA, 0xAA, 0xC0, 0xEC, 0x40, 0xDB, 0xE7, 0x5D};
constexpr uint8_t  soundingDataBytes  = 111;
constexpr uint8_t  soundingCodeBytes  = 64;
constexpr uint8_t  soundingFrameBytes = sizeof(soundingSync) + soundingDataBytes + soundingCodeBytes;
constexpr uint8_t  soundingToneBytes  = 36;               // sent before soundingFrame, 40 with those of soundingSync
constexpr uint8_t  soundingAirBytes   = soundingToneBytes + soundingFrameBytes;
constexpr uint32_t soundingFrameTime  = soundingAirBytes * 8000UL / soundingBaud + 20;   // ms, with the radio starting and stopping

static uint8_t           soundingFrame[soundingFrameBytes];
static volatile bool     soundingOnAir = false;           // the radio belongs to a frame
static volatile bool     soundingSpiTaken = false;        // the RPM411 is on the same bus
static volatile uint8_t  soundingFed = 0;                 // bytes that the radio has got, of soundingAirBytes
static uint32_t          soundingBegan = 0;               // HAL_GetTick()
static bool              soundingAllowed = false;         // the loop is where a frame disturbs nobody
static uint32_t          soundingFrames = 0;              // since the start

// What belongs to the position in use, taken over together with it in gpsCommitReadings(). The receiver
// module can have a newer solution already.
static struct {
  uint16_t day;                                           // as in the frame
  int32_t  time;                                          // ms since midnight UTC, -1 = not known
  int32_t  lat, lng;                                      // 0.0000001 degrees
  uint32_t arrived;                                       // millis()
  float    heading;
} soundingFix = { 0, -1, 0, 0, 0, 0 };

/* ---- Reed-Solomon code --------------------------------------------------------------------------
   RS(255, 191), shortened. GF(256) with x^8 + x^4 + x^3 + x^2 + 1, the generator has the roots a^0 ... a^63. */
static uint8_t gfPower[255], gfLog[256];

static uint8_t gfTimes(uint8_t a, uint8_t b) { return a && b ? gfPower[(gfLog[a] + gfLog[b]) % 255] : 0; }

static void soundingProtect(uint8_t* data) {
  static uint8_t generator[soundingCodeBytes];            // without the highest coefficient, which is 1
  if (!gfPower[0]) {
    uint16_t x = 1;
    for (uint8_t i = 0; i < 255; i++) {
      gfPower[i] = x;
      gfLog[x] = i;
      x <<= 1;
      if (x & 0x100) x ^= 0x11D;
    }
    generator[soundingCodeBytes - 1] = 1;
    for (uint8_t root = 0; root < soundingCodeBytes; root++)
      for (uint8_t i = 0; i < soundingCodeBytes; i++)
        generator[i] = gfTimes(generator[i], gfPower[root]) ^ (i + 1 < soundingCodeBytes ? generator[i + 1] : 0);
  }
  uint8_t* code = data + soundingDataBytes;
  memset(code, 0, soundingCodeBytes);
  for (uint8_t i = 0; i < soundingDataBytes; i++) {
    const uint8_t factor = data[i] ^ code[0];
    for (uint8_t k = 0; k < soundingCodeBytes; k++)
      code[k] = (k + 1 < soundingCodeBytes ? code[k + 1] : 0) ^ gfTimes(factor, generator[k]);
  }
}

static uint16_t soundingCrc(const uint8_t* data, uint8_t size) {   // CRC-16/CCITT-FALSE
  uint16_t crc = 0xFFFF;
  while (size--) {
    crc ^= *data++ << 8;
    for (uint8_t bit = 0; bit < 8; bit++) crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
  }
  return crc;
}

// Everything around the data, which is in soundingFrame already
static void soundingPack() {
  memcpy(soundingFrame, soundingSync, sizeof(soundingSync));
  uint8_t* data = soundingFrame + sizeof(soundingSync);
  const uint16_t crc = soundingCrc(data, soundingDataBytes - 2);
  data[soundingDataBytes - 2] = crc;
  data[soundingDataBytes - 1] = crc >> 8;
  soundingProtect(data);
  uint16_t noise = 0x1FF;                                 // x^9 + x^5 + 1
  for (uint8_t i = 0; i < soundingDataBytes + soundingCodeBytes; i++) {
    data[i] ^= noise;
    for (uint8_t bit = 0; bit < 8; bit++) noise = noise >> 1 | ((noise ^ noise >> 5) & 1) << 8;
  }
}

/* ---- The radio ---------------------------------------------------------------------------------- */
static void soundingWrite(uint8_t address, uint8_t value) {
  digitalWrite(CS_RADIO_SPI, LOW);
  SPI_2.transfer(address | 0x80);
  SPI_2.transfer(value);
  digitalWrite(CS_RADIO_SPI, HIGH);
}

static uint8_t soundingRead(uint8_t address) {
  digitalWrite(CS_RADIO_SPI, LOW);
  SPI_2.transfer(address);
  const uint8_t value = SPI_2.transfer(0);
  digitalWrite(CS_RADIO_SPI, HIGH);
  return value;
}

// Puts the next bytes into the memory of the radio
static void soundingFill(uint8_t bytes) {
  bytes = min(bytes, (uint8_t)(soundingAirBytes - soundingFed));
  if (!bytes) return;
  digitalWrite(CS_RADIO_SPI, LOW);
  SPI_2.transfer(0x7F | 0x80);
  for (uint8_t i = soundingFed; i < soundingFed + bytes; i++) SPI_2.transfer(i < soundingToneBytes ? 0xAA : soundingFrame[i - soundingToneBytes]);
  digitalWrite(CS_RADIO_SPI, HIGH);
  soundingFed += bytes;
}

// Called every millisecond by the tick of the processor. With 40 bytes in the memory of the radio there are
// 65 ms to the next call, so nothing that stops the interrupts for a while does any harm. Eight bytes at a
// time take 0.05 ms, less than the GPS receiver needs to send one.
static void soundingFeed() {
  if (!soundingOnAir || soundingSpiTaken || soundingFed == soundingAirBytes) return;
  const uint32_t sent = (HAL_GetTick() - soundingBegan) * soundingBaud / 8000;
  if (soundingFed <= sent + 48) soundingFill(8);
}

// Is the last frame out? The radio stops by itself when its memory is empty.
static bool soundingSent() {
  return !soundingOnAir || HAL_GetTick() - soundingBegan >= soundingFrameTime;
}

// The registers that a frame changes, and what the other modes expect to find there
constexpr uint8_t soundingRegisters[] = {0x30, 0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77};
static uint8_t    soundingKept[sizeof(soundingRegisters)];

// Gives the radio back. Waits for the end of the frame, which can take 0.4 s.
static void soundingFinish() {
  if (!soundingOnAir) return;
  while (!soundingSent()) __WFI();                        // sleeps to the next tick, the watchdog has 26 s
  soundingWrite(0x07, 0x40);                              // as in radioDisableTx()
  for (uint8_t i = 0; i < sizeof(soundingRegisters); i++) soundingWrite(soundingRegisters[i], soundingKept[i]);
  soundingOnAir = false;
  radioTransmitting = false;
}

// Sends the data in soundingFrame
static void soundingStart(float megahertz, uint8_t power) {
  soundingPack();
  for (uint8_t i = 0; i < sizeof(soundingRegisters); i++) soundingKept[i] = soundingRead(soundingRegisters[i]);

  // The datasheet is for a crystal of 30 MHz. The one of the sonde has 26 MHz, everything is slower by that much
  constexpr uint16_t rate = (uint16_t)(soundingBaud * (30.0f / SI4032_CLOCK) * 2.097152f + 0.5f);
  soundingWrite(0x6E, rate >> 8);
  soundingWrite(0x6F, rate & 0xFF);
  soundingWrite(0x70, 0x20);                              // below 30 kbit/s, no Manchester code, no whitening of its own
  soundingWrite(0x71, 0x23);                              // GFSK, from the memory
  soundingWrite(0x72, 3);                                 // deviation in steps of 542 Hz: +-1625 Hz, the best for this speed
  soundingWrite(0x73, 0);
  soundingWrite(0x74, 0);
  soundingWrite(0x30, 0x00);                              // sends what is in the memory and nothing else
  setRadioFrequency(megahertz);
  soundingWrite(0x6D, power & 7);
  soundingWrite(0x07, 0x43);                              // crystal and synthesizer on
  soundingWrite(0x08, 0x01);                              // empties the memory
  soundingWrite(0x08, 0x00);

  soundingFed = 0;
  soundingFill(56);
  radioTransmitting = true;
  soundingWrite(0x07, 0x4B);
  soundingBegan = HAL_GetTick();
  soundingOnAir = true;
  soundingFrames++;
}

// No frames as long as one of these exists. Waits for the end of the present one
struct SoundingPause {
  const bool before = soundingAllowed;
  SoundingPause()  { soundingAllowed = false; soundingFinish(); }
  ~SoundingPause() { soundingAllowed = before; }
};

#endif

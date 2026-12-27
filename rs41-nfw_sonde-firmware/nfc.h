// The sonde as an NFC tag that a phone can read. RSM4x4 and RSM4x5 only.
//
// The coil at the edge of the board works at 13.56 MHz, like the NFC of a phone. There is no NFC chip
// behind it. A detector turns the gaps in the field of the phone into pulses on PA11, and PA10 opens a
// transistor that loads the coil, which the phone notices. Everything in between is done here: the
// sonde answers like a read-only NFC Forum Type 5 tag (ISO/IEC 15693) with one web address in it.
//
//   phone -> sonde  gaps of 9.44 us. A symbol takes 75.52 us and carries two bits: the place of the gap.
//   sonde -> phone  the load switched at 423.75 kHz. A bit takes 37.76 us: with 8 periods in its first half
//                   it is a 0, in its second half a 1.
//
// The answer has to begin 320.9 us after the request, at most 2.3 us off. Interrupts take the request
// apart, and a timer with two DMA channels sends the answer, so the rest of the firmware goes on.
//
// All the times below are in ticks of a timer with 10 MHz. The clock of the processor is off by up to 1 %,
// which adds up to a whole bit within an answer. So every request also tells how fast the clock runs: its
// length is known exactly, and the answer follows the rhythm of the phone.

#ifndef NFW_NFC_H
#define NFW_NFC_H

constexpr uint8_t  nfcBlockBytes = 4;
constexpr uint8_t  nfcBlocks     = 96;                  // 384 bytes
constexpr uint8_t  nfcMaxRequest = 32;                  // bytes. Longer ones only write, and there is nothing to be written
constexpr uint8_t  nfcMaxAnswer  = 1 + nfcBlocks + 2;   // the longest: the state of all blocks
constexpr uint32_t nfcSlotTime   = 94395;               // 128 periods of 13.56 MHz, in thousandths of a tick

static uint8_t          nfcMemory[nfcBlocks * nfcBlockBytes];
static uint8_t          nfcUid[8];                      // the last byte first, as it is sent
static uint8_t          nfcWave[8 + 16 * nfcMaxAnswer + 7];   // the load in every half of a bit: on (nfcLoad) or off
static volatile uint32_t nfcGapAt = 0, nfcRequestAt = 0;      // millis() of the last gap and of the last valid request
static volatile uint32_t nfcGaps = 0, nfcFrames = 0, nfcBadFrames = 0, nfcAnswers = 0, nfcEchoes = 0;   // since the start, for the log

// CRC of ISO/IEC 13239: with the CRC of a frame included it gives 0xF0B8
static uint16_t nfcCrc(const uint8_t* data, uint8_t size) {
  uint16_t crc = 0xFFFF;
  while (size--) {
    uint8_t d = *data++ ^ crc;                          // eight steps in one
    d ^= d << 4;
    crc = crc >> 8 ^ d << 8 ^ d << 3 ^ d >> 4;
  }
  return crc;
}

/* ---- The tag ------------------------------------------------------------------------------------
   Takes a request without its CRC and writes the answer, also without CRC. Returns its length, 0 = no answer. */
static bool    nfcQuiet = false, nfcSelected = false;
static uint8_t nfcSlot = 0xFF, nfcOwnSlot = 0;          // inventory in 16 steps: the present one (0xFF = none) and the one of this sonde

static uint8_t nfcInventory(uint8_t* answer) {
  answer[0] = 0;                                        // no error
  answer[1] = 0;                                        // DSFID: nothing special
  memcpy(answer + 2, nfcUid, 8);
  return 10;
}

static uint8_t nfcError(uint8_t* answer, uint8_t code) {
  answer[0] = 1;
  answer[1] = code;
  return 2;
}

static uint8_t nfcRequest(const uint8_t* request, uint8_t size, uint8_t* answer) {
  nfcSlot = 0xFF;
  if (size < 2) return 0;
  const uint8_t flags = request[0], command = request[1];
  if ((flags & 0x03) != 0x02) return 0;                 // answers only with one subcarrier and at the high data rate, as phones want it
  const uint8_t* p = request + 2;
  uint8_t left = size - 2;

  if (flags & 0x04) {                                   // inventory: which tags are there?
    if (command != 0x01 || nfcQuiet) return 0;
    if (flags & 0x10) {                                 // only those of one application
      if (!left || *p != 0) return 0;
      p++; left--;
    }
    if (!left) return 0;
    const uint8_t bits = *p++; left--;                  // whose number ends with these bits
    const bool steps = !(flags & 0x20);
    if (bits > (steps ? 60 : 64) || left != (bits + 7) / 8) return 0;
    for (uint8_t i = 0; i < bits; i++) if ((p[i / 8] ^ nfcUid[i / 8]) >> i % 8 & 1) return 0;
    if (steps) {                                        // 16 steps: the next 4 bits tell in which one to answer
      nfcOwnSlot = 0;
      for (uint8_t i = 0; i < 4; i++) nfcOwnSlot |= (nfcUid[(bits + i) / 8] >> (bits + i) % 8 & 1) << i;
      nfcSlot = 0;
      if (nfcOwnSlot != 0) return 0;
    }
    return nfcInventory(answer);
  }

  const bool addressed = flags & 0x20;
  if (addressed) {
    if (left < 8) return 0;
    if (memcmp(p, nfcUid, 8) != 0) {
      if (command == 0x25) nfcSelected = false;         // another tag was selected
      return 0;
    }
    p += 8; left -= 8;
  } else if (flags & 0x10) {
    if (!nfcSelected) return 0;
  } else if (nfcQuiet) {
    return 0;
  }
  const bool option = flags & 0x40;

  switch (command) {
    case 0x02:                                          // stay quiet
      if (addressed) { nfcQuiet = true; nfcSelected = false; }
      return 0;
    case 0x25:                                          // select
      if (!addressed) return 0;
      nfcSelected = true; nfcQuiet = false;
      answer[0] = 0;
      return 1;
    case 0x26:                                          // reset to ready
      nfcQuiet = nfcSelected = false;
      answer[0] = 0;
      return 1;

    case 0x20:                                          // read one block
    case 0x23: {                                        // read several
      const uint8_t several = command == 0x23;
      if (left != 1 + several) return nfcError(answer, 0x0F);
      const uint16_t first = p[0], count = several ? p[1] + 1 : 1;
      if (first + count > nfcBlocks) return nfcError(answer, 0x10);        // no such block
      if (1 + count * (nfcBlockBytes + option) > nfcMaxAnswer - 2) return nfcError(answer, 0x0F);
      uint8_t* out = answer;
      *out++ = 0;
      for (uint8_t i = 0; i < count; i++) {
        if (option) *out++ = 1;                         // locked
        memcpy(out, nfcMemory + (first + i) * nfcBlockBytes, nfcBlockBytes);
        out += nfcBlockBytes;
      }
      return out - answer;
    }
    case 0x2B: {                                        // what kind of tag is it
      const uint8_t about[5] = { 0, 0, nfcBlocks - 1, nfcBlockBytes - 1, 0 };   // DSFID, application, size, type of the chip
      answer[0] = 0;
      answer[1] = 0x0F;                                 // all of them are there
      memcpy(answer + 2, nfcUid, 8);
      memcpy(answer + 10, about, 5);
      return 15;
    }
    case 0x2C: {                                        // which blocks are locked: all
      if (left != 2) return nfcError(answer, 0x0F);
      const uint16_t first = p[0], count = p[1] + 1;
      if (first + count > nfcBlocks) return nfcError(answer, 0x10);
      answer[0] = 0;
      memset(answer + 1, 1, count);
      return 1 + count;
    }
    case 0x21: case 0x22: case 0x24: case 0x27: case 0x28: case 0x29: case 0x2A:
      return nfcError(answer, 0x12);                    // to write: locked
    default:
      return addressed ? nfcError(answer, 0x01) : 0;    // not known
  }
}

// The load during the answer, one byte for each half of a bit. Returns their number.
constexpr uint8_t nfcLoad = 94;                         // half of a period of 423.75 kHz
static uint16_t nfcEncode(uint8_t* answer, uint8_t size) {
  const uint16_t crc = ~nfcCrc(answer, size);
  answer[size++] = crc;
  answer[size++] = crc >> 8;

  constexpr uint8_t begin[8] = { 0, 0, 0, nfcLoad, nfcLoad, nfcLoad, 0, nfcLoad };
  constexpr uint8_t end[7]   = { nfcLoad, 0, nfcLoad, nfcLoad, nfcLoad, 0, 0 };        // the load stays off
  uint8_t* w = nfcWave;
  memcpy(w, begin, sizeof(begin));
  w += sizeof(begin);
  for (const uint8_t* p = answer; p < answer + size; p++) {                  // quick: there are 300 us for the longest answer
    uint32_t bits = *p;
    for (uint8_t i = 0; i < 8; i++, bits >>= 1, w += 2) {
      const uint16_t halves = bits & 1 ? nfcLoad << 8 : nfcLoad;             // the first half is the lower byte
      memcpy(w, &halves, 2);
    }
  }
  memcpy(w, end, sizeof(end));
  return w + sizeof(end) - nfcWave;
}

/* ---- The timers ---------------------------------------------------------------------------------
   TIM15 measures the time between the gaps. TIM1 makes the 423.75 kHz: every 8 periods, which is half of
   a bit, one DMA channel gives it the next load and another the next length of a period (about 188.8 periods
   of the processor clock). TIM1 also heats the humidity module at more than half power: the
   answer takes it over and gives it back. */
static uint8_t  nfcPeriods[128];                        // one less, as the timer wants it. After the last one it starts over
static int32_t  nfcAnswerAfter = 3204;                  // from the end of the last gap of the request to the answer
static uint32_t nfcTook = 0, nfcSlots = 0;              // of the latest requests together: ticks, and slots of 9.44 us

// A request with this many slots took so many ticks. A period of the load is a quarter of a slot. From the end of the last gap
// to the answer it is 34 slots, and the detector notices the end about 0.5 us late. The gaps are known to 0.1 us or so, which
// is little for a request and much for an answer that is ten times longer: hence the average.
static void nfcFollow(uint32_t took, uint32_t slots, bool afresh) {
  if (afresh) nfcTook = nfcSlots = 0;
  nfcTook  += took;
  nfcSlots += slots;
  if (nfcSlots > 8192) {
    if (nfcSlots & 1) { nfcTook -= nfcTook / nfcSlots; nfcSlots--; }   // half a slot lost would already be too much
    nfcTook /= 2; nfcSlots /= 2;
  }
  nfcAnswerAfter = nfcTook * 34 / nfcSlots - 5;
  const uint32_t steps = nfcTook * 2, whole = steps / nfcSlots, rest = steps % nfcSlots;
  uint32_t part = nfcSlots / 2;
  for (uint8_t& period : nfcPeriods) {
    period = whole - 1;
    part += rest;
    if (part >= nfcSlots) { part -= nfcSlots; period++; }
  }
}

// Ticks since the start. TIM15 has 16 bits: 6.5 ms, a request is shorter
static uint32_t nfcTime() {
  static uint32_t ticks = 0;
  return ticks += (uint16_t)(TIM15->CNT - ticks);
}

static volatile bool nfcOn = false, nfcSending = false;
static volatile uint32_t nfcNoiseAt = 0;                // millis() when the listening stopped because of noise
static uint32_t      nfcSendFrom = 0;                   // when the answer begins
static uint32_t      nfcSaved[10];

static void nfcMask(bool masked) {
  if (masked) { EXTI->IMR1 &= ~EXTI_IMR1_IM11; return; }
  EXTI->PR1   = EXTI_PR1_PIF11;
  EXTI->IMR1 |= EXTI_IMR1_IM11;
}

static void nfcStop() {
  TIM1->CR1 = 0;
  TIM1->DIER = 0;
  DMA1_Channel2->CCR = 0;
  DMA1_Channel6->CCR = 0;
  DMA1->IFCR = DMA_IFCR_CGIF2 | DMA_IFCR_CGIF6;
  TIM1->CCER  = 0;
  TIM1->CR2   = nfcSaved[1];
  TIM1->CCMR1 = nfcSaved[2];
  TIM1->CCMR2 = nfcSaved[3];
  TIM1->PSC   = nfcSaved[4];
  TIM1->ARR   = nfcSaved[5];
  TIM1->RCR   = nfcSaved[6];
  TIM1->CCR1  = nfcSaved[7];
  TIM1->BDTR  = nfcSaved[8];
  TIM1->CCER  = nfcSaved[9];
  TIM1->EGR   = TIM_EGR_UG;
  TIM1->SR    = 0;
  TIM1->CR1   = nfcSaved[0];
  nfcSending  = false;
  nfcMask(!nfcOn);
}

// Sends nfcWave from the given time on
static void nfcSend(uint16_t halves, uint32_t from) {
  RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
  (void)RCC->APB2ENR;
  nfcSaved[0] = TIM1->CR1;
  nfcSaved[1] = TIM1->CR2;
  nfcSaved[2] = TIM1->CCMR1;
  nfcSaved[3] = TIM1->CCMR2;
  nfcSaved[4] = TIM1->PSC;
  nfcSaved[5] = TIM1->ARR;
  nfcSaved[6] = TIM1->RCR;
  nfcSaved[7] = TIM1->CCR1;
  nfcSaved[8] = TIM1->BDTR;
  nfcSaved[9] = TIM1->CCER;

  TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_URS;
  TIM1->DIER  = 0;
  TIM1->CR2   = TIM_CR2_CCDS;                           // both DMA channels run with the update
  TIM1->CCMR1 = 0;
  TIM1->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE;
  TIM1->CCER  = TIM_CCER_CC3E;
  TIM1->BDTR  = TIM_BDTR_MOE;
  TIM1->PSC   = 0;
  TIM1->RCR   = 0;
  TIM1->CCR3  = 0;

  DMA1_Channel2->CCR   = 0;
  DMA1_Channel2->CPAR  = (uint32_t)(uintptr_t)&TIM1->ARR;
  DMA1_Channel2->CMAR  = (uint32_t)(uintptr_t)nfcPeriods;
  DMA1_Channel2->CNDTR = sizeof(nfcPeriods);
  DMA1_Channel2->CCR   = DMA_CCR_PL_1 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_CIRC | DMA_CCR_EN;
  DMA1_Channel6->CCR   = 0;
  DMA1->IFCR = DMA_IFCR_CGIF2 | DMA_IFCR_CGIF6;
  DMA1_Channel6->CPAR  = (uint32_t)(uintptr_t)&TIM1->CCR3;
  DMA1_Channel6->CMAR  = (uint32_t)(uintptr_t)(nfcWave + 1);
  DMA1_Channel6->CNDTR = halves - 1;
  DMA1_Channel6->CCR   = DMA_CCR_PL_1 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_TCIE | DMA_CCR_EN;

  nfcSendFrom = from;
  nfcSending  = true;
  const int32_t wait = (int32_t)(from - nfcTime());
  if (wait < 20 || wait > 8000) { nfcStop(); return; }  // too late, the phone will ask again
  TIM1->ARR  = wait * 8 - 50;                           // the first period is the wait. What follows here takes about 50 steps of the clock
  TIM1->EGR  = TIM_EGR_UG;
  TIM1->SR   = 0;
  TIM1->ARR  = nfcPeriods[sizeof(nfcPeriods) - 1];      // these come after it, the DMA brings the rest
  TIM1->RCR  = 7;
  TIM1->CCR3 = nfcWave[0];
  TIM1->DIER = TIM_DIER_UDE | TIM_DIER_CC1DE;
  TIM1->CR1  = TIM_CR1_ARPE | TIM_CR1_URS | TIM_CR1_CEN;
  nfcAnswers++;
}

extern "C" void DMA1_Channel6_IRQHandler(void) { nfcStop(); }

/* ---- The request -------------------------------------------------------------------------------- */
static uint8_t  nfcData[nfcMaxRequest];
static uint32_t nfcFirst   = 0, nfcFirstEnd = 0;        // the first gap of the frame
static uint32_t nfcLast    = 0, nfcLastPlace = 0;       // the latest one, and in which 9.44 us of the frame it was
static uint8_t  nfcSymbols = 0;
static enum : uint8_t { NFC_IDLE, NFC_START, NFC_DATA } nfcState = NFC_IDLE;

// The end of the gap that began just now. The stronger the field, the later the detector notices the beginning: 2 us with one
// phone, 6 us with another. The end is always sharp, and the phone counts from it as well.
static uint32_t nfcGapEnd(uint32_t now) {
  uint32_t end;
  do end = nfcTime(); while (!(GPIOA->IDR & GPIO_IDR_ID11) && end - now < 130);
  return end;
}

static void nfcReply(uint32_t end, uint8_t* answer, uint8_t size) {
  if (size) nfcSend(nfcEncode(answer, size), end + nfcAnswerAfter);
}

// A gap in the field of the phone
static void nfcGap(uint32_t now) {
  uint8_t answer[nfcMaxAnswer];
  if (nfcSending) {
    if ((int32_t)(now - nfcSendFrom) > 500) {           // that is the load of the sonde itself. Not until it is done
      nfcMask(true);
      nfcEchoes++;
      return;
    }
    nfcStop();                                          // it was not the last gap yet
  }

  // Counted from gap to gap. From the start of the frame, the error of the clock would add up
  const uint32_t passed = now - nfcFirst, since = now - nfcLast;
  const uint32_t slot   = since < 125000UL ? nfcLastPlace + (since * 1000 + nfcSlotTime / 2) / nfcSlotTime : 0xFFFF;
  nfcLast      = now;
  nfcLastPlace = slot;
  if (nfcState == NFC_START && slot == 5) {             // a frame starts with gaps in the slots 0 and 5
    nfcState   = NFC_DATA;
    nfcSymbols = 0;
    nfcSlot    = 0xFF;
    return;
  }
  if (nfcState == NFC_DATA) {
    const uint32_t place = slot - 8 * (nfcSymbols + 1UL);
    if (place < 8 && place & 1 && nfcSymbols < nfcMaxRequest * 4) {
      uint8_t& byte = nfcData[nfcSymbols++ / 4];
      byte = byte >> 2 | (place >> 1) << 6;
      return;
    }
    if (place == 2 && nfcSymbols && nfcSymbols % 4 == 0) {      // the end
      const uint32_t end = nfcGapEnd(now);
      const uint8_t size = nfcSymbols / 4;
      nfcState = NFC_IDLE;
      if (size < 3 || nfcCrc(nfcData, size) != 0xF0B8) { nfcBadFrames++; return; }
      const uint32_t ms = HAL_GetTick();
      nfcFollow(end - nfcFirstEnd, slot, !nfcFrames || ms - nfcRequestAt > 10000);      // the clock changes with the temperature, slowly
      nfcFrames++;
      nfcRequestAt = ms;
      nfcReply(end, answer, nfcRequest(nfcData, size - 2, answer));
      return;
    }
    if (nfcSymbols > 8) nfcBadFrames++;
  }

  // The first gap of a frame. Alone after an inventory it means the next of the 16 steps.
  const uint32_t end = nfcGapEnd(now);
  if (nfcSlot < 15 && passed > 4000 && passed < 125000UL) {
    if (++nfcSlot == nfcOwnSlot) nfcReply(end, answer, nfcInventory(answer));
  } else {
    nfcSlot = 0xFF;
  }
  nfcFirst     = now;
  nfcFirstEnd  = end;
  nfcLastPlace = 0;
  nfcState     = NFC_START;
}

static void nfcInterrupt() {
  const uint32_t now = nfcTime(), ms = HAL_GetTick();
  EXTI->PR1 = EXTI_PR1_PIF11;

  // A phone makes a few hundred gaps in a row at most. More than that is noise: listen again in 2 s, see nfcListen()
  static uint32_t window = 0;
  static uint16_t gaps = 0;
  if (ms >> 4 != window) { window = ms >> 4; gaps = 0; }
  if (++gaps > 4000) { nfcMask(true); nfcOn = false; nfcNoiseAt = ms | 1; return; }

  if (ms - nfcGapAt > 5) nfcState = NFC_IDLE, nfcSlot = 0xFF;                // nfcTime() has lost count
  if (ms - nfcGapAt > 500) nfcQuiet = nfcSelected = false;                   // the phone was away
  nfcGapAt = ms;
  nfcGaps++;
  nfcGap(now);
}

/* ---- For the rest of the firmware ---------------------------------------------------------------- */
// A phone is reading the sonde, or did a moment ago
static bool nfcReading() { return nfcFrames && HAL_GetTick() - nfcRequestAt < 700; }

constexpr char nfcPage[] = "nfw.flada.ovh/#sonde/";     // of the Sounding Software, the data of the sonde follow

// Puts the data into the address, as Base64 without + and /
static void nfcStore(const uint8_t* data, uint16_t size) {
  static uint8_t tag[sizeof(nfcMemory)];
  uint8_t* p = tag;
  const uint16_t letters = (size * 8 + 5) / 6, payload = 1 + sizeof(nfcPage) - 1 + letters;
  // Both lengths have a short form, and it is the only one allowed for what fits into it. An iPhone is strict about that
  const bool brief = payload < 256;
  const uint16_t record = (brief ? 4 : 7) + payload;
  if (4 + 4 + record + 1 > (int)sizeof(tag)) return;
  const uint8_t about[] = { 0xE1, 0x43, sizeof(nfcMemory) / 8 - 1, 0 };      // NFC Forum Type 5, version 1, never writable, size of the memory after these 4 bytes
  memcpy(p, about, sizeof(about));
  p += sizeof(about);
  *p++ = 0x03;                                          // an NDEF message
  if (record >= 255) { *p++ = 0xFF; *p++ = record >> 8; }
  *p++ = record;
  *p++ = brief ? 0xD1 : 0xC1;                           // with one record, whose type has one letter
  *p++ = 1;
  if (!brief) { *p++ = 0; *p++ = 0; *p++ = payload >> 8; }
  *p++ = payload;
  *p++ = 'U';                                           // an address
  *p++ = 4;                                             // with "https://" in front
  memcpy(p, nfcPage, sizeof(nfcPage) - 1);
  p += sizeof(nfcPage) - 1;
  for (uint16_t i = 0; i < letters; i++) {
    const uint16_t bit = i * 6, pair = data[bit / 8] << 8 | (bit / 8 + 1 < size ? data[bit / 8 + 1] : 0);
    *p++ = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_"[pair >> (10 - bit % 8) & 63];
  }
  *p++ = 0xFE;                                          // the end
  memset(p, 0, tag + sizeof(tag) - p);

  NVIC_DisableIRQ(EXTI15_10_IRQn);
  if (!nfcMemory[0] || !nfcReading()) memcpy(nfcMemory, tag, sizeof(tag));   // not while a phone reads: it would get one half of each
  NVIC_EnableIRQ(EXTI15_10_IRQn);
}

// A phone is so near that its field reaches the sonde
static bool nfcNear() { return nfcGapAt && HAL_GetTick() - nfcGapAt < 2500; }

static void nfcBegin() {
  const uint32_t number = crc32(0xFFFFFFFFUL, (const void*)UID_BASE, 12);    // of this processor
  const uint16_t more   = nfcCrc((const uint8_t*)UID_BASE, 12);
  memcpy(nfcUid, &number, 4);
  memcpy(nfcUid + 4, &more, 2);
  nfcUid[6] = 0;                                        // the maker of the chip: none
  nfcUid[7] = 0xE0;

  RCC->APB2ENR |= RCC_APB2ENR_TIM15EN | RCC_APB2ENR_SYSCFGEN;
  RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
  RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
  (void)RCC->AHB2ENR;

  GPIOA->PUPDR  = (GPIOA->PUPDR & ~(GPIO_PUPDR_PUPD10 | GPIO_PUPDR_PUPD11)) | GPIO_PUPDR_PUPD10_1;   // the load is off as long as nobody drives it
  GPIOA->AFR[1] = (GPIOA->AFR[1] & ~GPIO_AFRH_AFSEL10) | GPIO_AFRH_AFSEL10_0;                       // TIM1_CH3
  GPIOA->MODER  = (GPIOA->MODER & ~(GPIO_MODER_MODE10 | GPIO_MODER_MODE11)) | GPIO_MODER_MODE10_1;

  TIM15->PSC = 7;
  TIM15->ARR = 0xFFFF;
  TIM15->EGR = TIM_EGR_UG;
  TIM15->CR1 = TIM_CR1_CEN;

  DMA1_CSELR->CSELR = (DMA1_CSELR->CSELR & ~(DMA_CSELR_C2S | DMA_CSELR_C6S)) | 7UL << DMA_CSELR_C2S_Pos | 7UL << DMA_CSELR_C6S_Pos;   // TIM1_CH1, TIM1_UP

  // The Arduino core already has a handler of this interrupt, a slow one. So the list of the handlers moves to the
  // RAM, with nfcInterrupt() in its place.
  alignas(512) static uint32_t vectors[16 + CRS_IRQn + 1];
  memcpy(vectors, (const void*)(uintptr_t)SCB->VTOR, sizeof(vectors));
  vectors[16 + EXTI15_10_IRQn] = (uint32_t)(uintptr_t)nfcInterrupt;
  __DSB();
  SCB->VTOR = (uint32_t)(uintptr_t)vectors;
  __DSB();

  SYSCFG->EXTICR[2] &= ~SYSCFG_EXTICR3_EXTI11;          // PA11
  EXTI->FTSR1 |= EXTI_FTSR1_FT11;
  NVIC_SetPriority(EXTI15_10_IRQn, 0);
  NVIC_SetPriority(DMA1_Channel6_IRQn, 0);
  NVIC_EnableIRQ(DMA1_Channel6_IRQn);
}

// Switches the listening on or off
static void nfcListen(bool on) {
  if (!on) {
    nfcOn = false;
    if (!nfcSending) nfcMask(true);
  } else if (!nfcOn && (!nfcNoiseAt || HAL_GetTick() - nfcNoiseAt >= 2000)) {
    nfcOn = true;
    nfcNoiseAt = 0;
    if (!nfcSending) nfcMask(false);
  }
}

// For the time in which somebody else sets up TIM1: the heater of the humidity module
struct NfcPause {
  NfcPause()  { NVIC_DisableIRQ(EXTI15_10_IRQn); while (nfcSending) {} }
  ~NfcPause() { NVIC_EnableIRQ(EXTI15_10_IRQn); }
};

#endif

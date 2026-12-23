#pragma once
// ===========================================================================
//  The transceiver chip behind the radio
// ---------------------------------------------------------------------------
//  The T1000-E carries an LR1110, the X1 an LR2021. The library drives both
//  with methods of the same names, but they are separate classes with their
//  own constants, and each board wires its chip differently: the LR1110 needs
//  its antenna switch table and runs from its switching regulator, the LR2021
//  has neither. ChipDriver is the narrow interface Radio needs, and the two
//  implementations live in radio_chip.cpp.
// ===========================================================================

#include <Arduino.h>
#include <RadioLib.h>

#include "board.h"

struct LoraSettings {
  float    frequencyMhz;
  float    bandwidthKhz;
  uint8_t  spreadingFactor;
  uint8_t  codingRate;        // 5 for 4/5
  uint8_t  syncWord;
  uint16_t preamble;
};

struct FskSettings {
  float          frequencyMhz;
  float          bitrateKbps;
  float          deviationKhz;
  float          rxBandwidthKhz;
  uint16_t       preambleBits;
  const uint8_t *syncWord;
  uint8_t        syncBytes;
  uint8_t        airBytes;    // fixed frame length
  uint8_t        shaping;     // Gaussian filter, RADIOLIB_SHAPING_*
};

class ChipDriver {
 public:
  virtual ~ChipDriver() = default;

  // Resets and calibrates the chip and leaves it configured for LoRa. The
  // slow part, a third of a second, done once.
  virtual int16_t begin(const LoraSettings &lora, int8_t power, float tcxoVoltage) = 0;

  // Switch to a modem and set every one of its parameters: a change of packet
  // type resets the modulation and packet settings inside the chip.
  virtual int16_t applyLora(const LoraSettings &lora, int8_t power) = 0;
  virtual int16_t applyFsk(const FskSettings &fsk, int8_t power) = 0;

  virtual int16_t standby() = 0;
  virtual int16_t transmit(const uint8_t *data, size_t len) = 0;
  virtual int16_t startReceive() = 0;
  virtual float   instantRssi() = 0;     // in receive mode, stays there

  virtual bool    frameReceived() = 0;   // after the IRQ line went high
  virtual size_t  frameLength() = 0;
  virtual int16_t readFrame(uint8_t *buf, size_t len) = 0;
  virtual float   frameRssi() = 0;
  virtual float   fskSyncRssi() = 0;     // of an FSK frame, at its sync word
  virtual void    clearIrq() = 0;
  virtual uint32_t irqFlags() = 0;       // raw, for diagnosis

  // Lowest power state: oscillator supply released, no retention.
  virtual void sleep() = 0;
};

// The driver for the radio this board carries.
ChipDriver *makeChipDriver(RadioChip chip, Module *module);

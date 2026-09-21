// Arduino Wire implementation of the two I2C entry points the Melexis API uses.
//
// Adafruit's bundled MLX90640_I2C_Driver.cpp is the mbed reference version and
// is no use here; their working ESP32 implementation lives as private methods
// on their class. This is the same approach rewritten against Wire directly.
//
// The only subtlety is chunking. A full EEPROM dump or frame read is 832 words
// (1664 bytes), far beyond the ESP32 Wire buffer, so the read is split and the
// register address re-sent for each chunk. 32 words per chunk is 64 bytes,
// comfortably inside the default 128-byte buffer, and costs about 8% in
// per-chunk overhead at 1 MHz.

#include <Arduino.h>
#include <Wire.h>
#include "MLX90640_API.h"

static const uint16_t CHUNK_WORDS = 64;

void MLX90640_I2CInit(void) {}

void MLX90640_I2CFreqSet(int freq) {
  Wire.setClock((uint32_t)freq * 1000);
}

int MLX90640_I2CRead(uint8_t slaveAddr, uint16_t startAddress,
                     uint16_t nMemAddressRead, uint16_t *data) {
  while (nMemAddressRead > 0) {
    const uint16_t n = (nMemAddressRead < CHUNK_WORDS) ? nMemAddressRead
                                                       : CHUNK_WORDS;

    Wire.beginTransmission(slaveAddr);
    Wire.write((uint8_t)(startAddress >> 8));
    Wire.write((uint8_t)(startAddress & 0x00FF));
    if (Wire.endTransmission(false) != 0) return -1;   // repeated START

    const uint16_t want = n * 2;
    if (Wire.requestFrom((int)slaveAddr, (int)want) != (int)want) return -1;

    for (uint16_t i = 0; i < n; i++) {
      const uint16_t hi = (uint8_t)Wire.read();
      const uint16_t lo = (uint8_t)Wire.read();
      data[i] = (uint16_t)((hi << 8) | lo);        // device is big-endian
    }

    data           += n;
    startAddress   += n;
    nMemAddressRead -= n;
  }
  return 0;
}

int MLX90640_I2CWrite(uint8_t slaveAddr, uint16_t writeAddress, uint16_t data) {
  Wire.beginTransmission(slaveAddr);
  Wire.write((uint8_t)(writeAddress >> 8));
  Wire.write((uint8_t)(writeAddress & 0x00FF));
  Wire.write((uint8_t)(data >> 8));
  Wire.write((uint8_t)(data & 0x00FF));
  if (Wire.endTransmission(true) != 0) return -1;

  delay(1);

  // The datasheet asks for a read-back check on control-register writes.
  uint16_t echo = 0;
  if (MLX90640_I2CRead(slaveAddr, writeAddress, 1, &echo) != 0) return -1;
  return (echo != data) ? -2 : 0;
}

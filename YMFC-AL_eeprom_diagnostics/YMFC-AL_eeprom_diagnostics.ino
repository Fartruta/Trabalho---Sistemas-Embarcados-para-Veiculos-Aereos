#include <EEPROM.h>

// Diagnóstico independente dos 36 bytes de calibração gravados pelo YMFC-AL_setup.
// A saída serial indica em quais campos há inconsistências.

namespace {
constexpr uint8_t kChannelCount = 4;
constexpr uint8_t kAxisCount = 3;
constexpr uint8_t kCenterOffset = 0;
constexpr uint8_t kHighOffset = 8;
constexpr uint8_t kLowOffset = 16;
constexpr uint8_t kReceiverMapOffset = 24;
constexpr uint8_t kGyroMapOffset = 28;
constexpr uint8_t kGyroTypeOffset = 31;
constexpr uint8_t kGyroAddressOffset = 32;
constexpr uint8_t kSignatureOffset = 33;
constexpr uint8_t kRecordSize = 36;
constexpr uint8_t kInverted = 0x80;

uint16_t readPulse(const uint8_t *record, uint8_t offset) {
  return uint16_t(record[offset]) | (uint16_t(record[offset + 1]) << 8);
}

bool reportReceiverRanges(const uint8_t *record) {
  bool valid = true;
  for (uint8_t channel = 0; channel < kChannelCount; ++channel) {
    const uint8_t offset = 2 * channel;
    const uint16_t low = readPulse(record, kLowOffset + offset);
    const uint16_t center = readPulse(record, kCenterOffset + offset);
    const uint16_t high = readPulse(record, kHighOffset + offset);

    // No código da base, o pulso é lido como int de 16 bits com sinal.
    const bool ordered = low > 0 && low < center && center < high && high <= INT16_MAX;
    valid &= ordered;

    Serial.print(F("Canal "));
    Serial.print(channel + 1);
    Serial.print(F(" (min/centro/max, us): "));
    Serial.print(low);
    Serial.print('/');
    Serial.print(center);
    Serial.print('/');
    Serial.print(high);
    Serial.println(ordered ? F(" OK") : F(" INVALIDO"));
  }
  return valid;
}

bool reportMapping(const __FlashStringHelper *label, const uint8_t *entries, uint8_t count) {
  uint8_t seen = 0;
  bool valid = true;
  for (uint8_t i = 0; i < count; ++i) {
    // O bit 7 indica inversão. A máscara deixa apenas os bits do índice.
    const uint8_t index = entries[i] & 0x7F;

    Serial.print(label);
    Serial.print(' ');
    Serial.print(i + 1);
    Serial.print(F(" -> "));
    Serial.print(index);

    if (index == 0 || index > count) {
      Serial.println(F(" INVALIDO"));
      valid = false;
      continue;
    }

    const uint8_t bit = 1U << (index - 1);
    const bool repeated = (seen & bit) != 0;
    seen |= bit;
    valid &= !repeated;

    if (entries[i] & kInverted) Serial.print(F(" invertido"));
    Serial.println(repeated ? F(" REPETIDO") : F(" OK"));
  }
  return valid;
}

bool reportGyroscope(const uint8_t *record) {
  const uint8_t type = record[kGyroTypeOffset];
  const uint8_t address = record[kGyroAddressOffset];
  const bool knownType = type >= 1 && type <= 3;
  const uint8_t firstAddress = type == 3 ? 0x6A : 0x68;
  const bool valid = knownType && (address == firstAddress || address == firstAddress + 1);

  Serial.print(F("Giroscopio tipo "));
  Serial.print(type);
  Serial.print(F(", endereco 0x"));
  Serial.print(address, HEX);
  Serial.println(valid ? F(" OK") : F(" INVALIDO"));
  return valid;
}
}  // namespace

void setup() {
  Serial.begin(57600);
  Serial.println(F("Diagnostico da EEPROM YMFC-AL"));

  uint8_t record[kRecordSize];
  for (uint8_t i = 0; i < kRecordSize; ++i) {
    record[i] = EEPROM.read(i);
  }

  if (record[kSignatureOffset] != 'J' || record[kSignatureOffset + 1] != 'M' ||
      record[kSignatureOffset + 2] != 'B') {
    Serial.println(F("Resultado: assinatura JMB ausente ou invalida"));
    return;
  }

  const bool rangesValid = reportReceiverRanges(record);
  const bool receiverMapValid = reportMapping(F("Funcao RC"), record + kReceiverMapOffset, kChannelCount);
  const bool gyroMapValid = reportMapping(F("Eixo do giro"), record + kGyroMapOffset, kAxisCount);
  const bool gyroValid = reportGyroscope(record);

  if (!rangesValid || !receiverMapValid || !gyroMapValid || !gyroValid) {
    Serial.println(F("Resultado: registro inconsistente"));
  } else if (record[kGyroTypeOffset] != 1) {
    Serial.println(F("Resultado: registro coerente, sensor diferente do MPU-6050"));
  } else {
    Serial.println(F("Resultado: registro coerente para MPU-6050"));
  }
}

void loop() {}

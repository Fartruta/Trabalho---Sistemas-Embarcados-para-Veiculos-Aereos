#include "AttitudeFilters.h"

// Ensaio independente dos filtros de rolagem e arfagem.
// As amostras simuladas permitem comparar as estimativas com ângulos conhecidos.

namespace {
constexpr float kDegreesPerRadian = 180.0f / PI;
constexpr uint16_t kDisturbanceStartMs = 2000;
constexpr uint16_t kDisturbanceEndMs = 3000;
// A janela de recuperação cobre pelo menos 250 ms entre a primeira e a última amostra.
constexpr uint16_t kRecoverySamples = 1 + (250 + kSamplePeriodMs - 1) / kSamplePeriodMs;

enum class Scenario : uint8_t { GyroBias, KnownTilt, LinearAcceleration };

class BenchmarkMetrics {
 public:
  void record(Angles estimate, Angles reference, uint16_t timeMs, uint32_t costUs,
              bool trackRecovery) {
    const float rollError = estimate.roll - reference.roll;
    const float pitchError = estimate.pitch - reference.pitch;
    const float peak = max(fabsf(rollError), fabsf(pitchError));
    squaredError_ += rollError * rollError + pitchError * pitchError;
    peakError_ = max(peakError_, peak);
    totalCostUs_ += costUs;
    peakCostUs_ = max(peakCostUs_, costUs);
    ++samples_;

    if (trackRecovery && timeMs >= kDisturbanceEndMs && recoveryMs_ < 0) {
      consecutiveSamples_ = peak < 1.0f ? consecutiveSamples_ + 1 : 0;
      if (consecutiveSamples_ == kRecoverySamples) {
        recoveryMs_ = timeMs - kDisturbanceEndMs - (kRecoverySamples - 1) * kSamplePeriodMs;
      }
    }
  }

  void print(const __FlashStringHelper *name, bool trackRecovery) const {
    Serial.print(name);
    Serial.print(F(" | RMSE="));
    Serial.print(sqrtf(squaredError_ / (2.0f * samples_)), 3);
    Serial.print(F(" graus | pico="));
    Serial.print(peakError_, 3);
    Serial.print(F(" graus | tempo medio="));
    Serial.print(static_cast<float>(totalCostUs_) / samples_, 1);
    Serial.print(F(" us | maior tempo="));
    Serial.print(peakCostUs_);
    Serial.print(F(" us"));
    if (trackRecovery) {
      Serial.print(F(" | recuperacao="));
      if (recoveryMs_ >= 0) {
        Serial.print(recoveryMs_);
        Serial.print(F(" ms"));
      } else {
        Serial.print(F("fora da janela"));
      }
    }
    Serial.println();
  }

 private:
  float squaredError_ = 0.0f;
  float peakError_ = 0.0f;
  uint32_t totalCostUs_ = 0;
  uint32_t peakCostUs_ = 0;
  uint16_t samples_ = 0;
  uint16_t consecutiveSamples_ = 0;
  int16_t recoveryMs_ = -1;
};

class SimulatedImu {
 public:
  ImuMeasurement sample(Angles reference, Angles previous, Scenario scenario, uint16_t timeMs) {
    // Projeção da gravidade nos eixos do sensor a partir dos ângulos de referência.
    float x = -sinf(reference.roll / kDegreesPerRadian);
    float y = sinf(reference.pitch / kDegreesPerRadian);
    float z = sqrtf(1.0f - x * x - y * y);
    if (scenario == Scenario::LinearAcceleration && timeMs >= kDisturbanceStartMs &&
        timeMs < kDisturbanceEndMs) {
      x += 0.35f;
      y -= 0.17f;
      z += 0.20f;
    }
    x += noise(0.002f);
    y += noise(0.002f);
    z += noise(0.002f);

    Angles rate = {(reference.roll - previous.roll) / kSamplePeriodSeconds,
                   (reference.pitch - previous.pitch) / kSamplePeriodSeconds};
    if (scenario == Scenario::GyroBias) {
      // Simula o viés que pode sobrar depois da calibração.
      rate.roll += 1.2f;
      rate.pitch -= 0.7f;
    }
    rate.roll += noise(0.12f);
    rate.pitch += noise(0.12f);

    const float magnitude = sqrtf(x * x + y * y + z * z);
    return {rate,
            {-asinf(x / magnitude) * kDegreesPerRadian,
             asinf(y / magnitude) * kDegreesPerRadian},
            magnitude};
  }

 private:
  float noise(float amplitude) {
    seed_ = 1664525UL * seed_ + 1013904223UL;
    const uint8_t value = seed_ >> 24;
    return amplitude * (value * (2.0f / 255.0f) - 1.0f);
  }

  uint32_t seed_ = 1;
};

float tiltProfile(float seconds, float upStart, float downStart) {
  const float rise = constrain(seconds - upStart, 0.0f, 1.0f);
  const float fall = constrain(seconds - downStart, 0.0f, 1.0f);
  return rise - fall;
}

Angles referenceTilt(Scenario scenario, uint16_t timeMs) {
  if (scenario == Scenario::KnownTilt) {
    const float seconds = timeMs / 1000.0f;
    return {25.0f * tiltProfile(seconds, 0.5f, 2.0f),
            -18.0f * tiltProfile(seconds, 3.0f, 4.5f)};
  }
  return {};
}

template <typename Filter>
uint32_t timeUpdate(Filter &filter, const ImuMeasurement &measurement) {
  // Cronometra só o filtro. As barreiras mantêm a atualização entre as leituras do relógio.
  const uint32_t start = micros();
  asm volatile("" ::: "memory");
  filter.update(measurement);
  asm volatile("" : : "m"(filter) : "memory");
  return micros() - start;
}

void runScenario(Scenario scenario, uint16_t durationMs, const __FlashStringHelper *title) {
  SimulatedImu imu;
  ComplementaryFilter complementary;
  AdaptiveKalmanFilter kalman;
  BenchmarkMetrics complementaryMetrics;
  BenchmarkMetrics kalmanMetrics;
  Angles previous{};
  const bool trackRecovery = scenario == Scenario::LinearAcceleration;

  Serial.println(title);
  Serial.flush();
  for (uint16_t timeMs = kSamplePeriodMs; timeMs <= durationMs; timeMs += kSamplePeriodMs) {
    const Angles reference = referenceTilt(scenario, timeMs);
    // A mesma amostra é usada nas duas atualizações.
    const ImuMeasurement measurement = imu.sample(reference, previous, scenario, timeMs);
    previous = reference;

    const uint32_t complementaryCost = timeUpdate(complementary, measurement);
    complementaryMetrics.record(complementary.estimate(), reference, timeMs, complementaryCost,
                                trackRecovery);

    const uint32_t kalmanCost = timeUpdate(kalman, measurement);
    kalmanMetrics.record(kalman.estimate(), reference, timeMs, kalmanCost, trackRecovery);
  }
  complementaryMetrics.print(F("Complementar"), trackRecovery);
  kalmanMetrics.print(F("Kalman adaptativo"), trackRecovery);
  Serial.println();
}
}  // namespace

void setup() {
  Serial.begin(57600);
  Serial.println(F("Comparacao de atitude YMFC-AL | dados sinteticos a 250 Hz"));
  // A aceleração linear é testada com inclinação fixa para isolar o erro do acelerômetro.
  runScenario(Scenario::GyroBias, 8000, F("Placa parada com vies no giroscopio"));
  runScenario(Scenario::KnownTilt, 6000, F("Inclinacao conhecida em rolagem e arfagem"));
  runScenario(Scenario::LinearAcceleration, 6000, F("Aceleracao linear com angulo fixo"));
  Serial.println(F("Fim da comparacao"));
}

void loop() {}

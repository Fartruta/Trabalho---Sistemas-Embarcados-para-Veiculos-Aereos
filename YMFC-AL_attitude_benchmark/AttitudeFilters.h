#pragma once

#include <math.h>
#include <stdint.h>

constexpr uint16_t kSamplePeriodMs = 4;
constexpr float kSamplePeriodSeconds = kSamplePeriodMs / 1000.0f;

struct Angles {
  float roll;
  float pitch;
};

struct ImuMeasurement {
  Angles gyroRate;
  Angles accelerometerTilt;
  float accelerationMagnitude;
};

// Uma alternativa para outro ensaio é ajustar o peso do acelerômetro pela
// norma da aceleração e estimar o viés pela média do giroscópio em repouso.
// A proposta dispensa o cálculo da matriz de covariância do Kalman.

// Usa os pesos do controlador YMFC-AL como referência para o ensaio.
class ComplementaryFilter {
 public:
  void update(const ImuMeasurement &sample) {
    estimate_.roll = blend(estimate_.roll, sample.gyroRate.roll, sample.accelerometerTilt.roll);
    estimate_.pitch = blend(estimate_.pitch, sample.gyroRate.pitch, sample.accelerometerTilt.pitch);
  }

  Angles estimate() const { return estimate_; }

 private:
  static float blend(float angle, float rate, float accelerometerTilt) {
    const float predicted = angle + rate * kSamplePeriodSeconds;
    return 0.9996f * predicted + 0.0004f * accelerometerTilt;
  }

  Angles estimate_{};
};

// Estima o viés do giroscópio porque um erro fixo na velocidade angular
// se acumula na integração mesmo com a placa parada.
class AdaptiveKalmanFilter {
 public:
  void update(const ImuMeasurement &sample) {
    // O desvio em relação a 1 g aumenta a variância atribuída ao acelerômetro.
    const float departure = sample.accelerationMagnitude - 1.0f;
    const float measurementVariance = 0.25f + 6400.0f * departure * departure;
    roll_.update(sample.gyroRate.roll, sample.accelerometerTilt.roll, measurementVariance);
    pitch_.update(sample.gyroRate.pitch, sample.accelerometerTilt.pitch, measurementVariance);
  }

  Angles estimate() const { return {roll_.angle, pitch_.angle}; }

 private:
  struct Axis {
    float angle = 0.0f;
    float bias = 0.0f;

    void update(float rate, float accelerometerTilt, float measurementVariance) {
      constexpr float dt = kSamplePeriodSeconds;
      constexpr float angleProcessVariancePerSecond = 0.0025f;
      constexpr float biasProcessVariancePerSecond = 0.005f;

      // Para o estado [ângulo, viés], a transição F é [[1, -dt], [0, 1]].
      angle += dt * (rate - bias);
      const float predictedAngleVariance =
          angleVariance - 2.0f * dt * angleBiasCovariance + dt * dt * biasVariance +
          angleProcessVariancePerSecond * dt;
      const float predictedCovariance = angleBiasCovariance - dt * biasVariance;
      const float predictedBiasVariance = biasVariance + biasProcessVariancePerSecond * dt;

      // A diferença entre o ângulo medido e o previsto corrige o ângulo e o viés.
      const float innovation = accelerometerTilt - angle;
      const float inverseInnovationVariance =
          1.0f / (predictedAngleVariance + measurementVariance);
      const float angleGain = predictedAngleVariance * inverseInnovationVariance;
      const float biasGain = predictedCovariance * inverseInnovationVariance;
      angle += angleGain * innovation;
      bias += biasGain * innovation;

      const float remainingAngleUncertainty = measurementVariance * inverseInnovationVariance;
      angleVariance = remainingAngleUncertainty * predictedAngleVariance;
      angleBiasCovariance = remainingAngleUncertainty * predictedCovariance;
      biasVariance = predictedBiasVariance - biasGain * predictedCovariance;
    }

   private:
    float angleVariance = 1.0f;
    float angleBiasCovariance = 0.0f;
    float biasVariance = 4.0f;
  };

  Axis roll_;
  Axis pitch_;
};

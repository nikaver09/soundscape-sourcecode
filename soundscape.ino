#include <Arduino.h>
#include <BluetoothSerial.h>
#include <ESP_I2S.h>
#include <math.h>

namespace {

constexpr int kMicClockPin = 26;
constexpr int kMicFramePin = 32;
constexpr int kMicDataPin  = 33;
constexpr int kBuzzerPin   = 25;
constexpr int kRedLedPin   = 18;
constexpr int kGreenLedPin = 19;

constexpr unsigned kBuzzerToneHz = 4000;
constexpr unsigned kBeepOnMs     = 400;

constexpr uint32_t kSampleRate       = 16000;
constexpr uint32_t kReportIntervalMs = 500;
constexpr size_t kSamplesPerBuffer   = 256;
constexpr char kBluetoothName[]      = "Sound-Monitor";

constexpr double kReferenceRms        = 297286.08;
constexpr double kReferenceMeanSquare = kReferenceRms * kReferenceRms;
constexpr double kCalibrationOffsetDb = 0.0;
constexpr double kAlarmOnDb           = 100.0;
constexpr double kAlarmOffDb          = 97.0;
constexpr double kFastTimeAlpha       = 0.000499875;

struct Biquad {
  double b0, b1, b2, a1, a2;
  double z1 = 0.0;
  double z2 = 0.0;

  double process(double x) {
    const double y = b0 * x + z1;

    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;

    return y;
  }
};

struct AWeightingFilter {
  static constexpr double kGain = 0.529092;

  Biquad stage1{1.0, -2.0, 1.0, -1.98388676, 0.98395167};
  Biquad stage2{1.0, -2.0, 1.0, -1.70550963, 0.71598757};
  Biquad stage3{1.0,  2.0, 1.0,  0.82156376, 0.16874175};

  double process(double x) {
    double y = x * kGain;

    y = stage1.process(y);
    y = stage2.process(y);
    y = stage3.process(y);

    return y;
  }
};

AWeightingFilter aFilter;

double fastMeanSquare = 1.0;

int32_t minimumSample = INT32_MAX;
int32_t maximumSample = INT32_MIN;

bool hasSamples      = false;
bool alarmActive     = false;
bool microphoneReady = false;

BluetoothSerial phone;
I2SClass mic;

uint32_t lastReportMs = 0;

void resetPeakWindow() {
  minimumSample = INT32_MAX;
  maximumSample = INT32_MIN;
  hasSamples    = false;
}

void initializeOutputs() {
  pinMode(kRedLedPin, OUTPUT);
  pinMode(kGreenLedPin, OUTPUT);

  digitalWrite(kRedLedPin, LOW);
  digitalWrite(kGreenLedPin, HIGH);

  ledcAttach(kBuzzerPin, kBuzzerToneHz, 8);
  ledcWriteTone(kBuzzerPin, 0);
}

bool initializeMicrophone() {
  mic.setPins(kMicClockPin, kMicFramePin, -1, kMicDataPin);

  return mic.begin(
    I2S_MODE_STD,
    kSampleRate,
    I2S_DATA_BIT_WIDTH_32BIT,
    I2S_SLOT_MODE_MONO,
    I2S_STD_SLOT_LEFT
  );
}

void collectSoundSamples() {
  if (mic.available() < static_cast<int>(sizeof(int32_t))) {
    return;
  }

  int32_t samples[kSamplesPerBuffer];

  const size_t bytesRead = mic.readBytes(
    reinterpret_cast<char*>(samples),
    sizeof(samples)
  );

  const size_t wordCount = bytesRead / sizeof(samples[0]);

  for (size_t i = 0; i < wordCount; ++i) {
    const int32_t raw24 = samples[i] >> 8;

    const double weighted = aFilter.process(
      static_cast<double>(raw24)
    );

    fastMeanSquare += kFastTimeAlpha *
                      ((weighted * weighted) - fastMeanSquare);

    const int32_t weightedInt = static_cast<int32_t>(weighted);

    if (weightedInt < minimumSample) {
      minimumSample = weightedInt;
    }

    if (weightedInt > maximumSample) {
      maximumSample = weightedInt;
    }

    hasSamples = true;
  }
}

void reportSoundLevel() {
  const uint32_t now = millis();

  if (now - lastReportMs < kReportIntervalMs || !hasSamples) {
    return;
  }

  lastReportMs = now;

  const double safeMeanSquare = fmax(fastMeanSquare, 1.0);

  const double estimatedDba =
    94.0 + 10.0 * log10(safeMeanSquare / kReferenceMeanSquare)
    + kCalibrationOffsetDb;

  if (estimatedDba >= kAlarmOnDb) {
    alarmActive = true;
  } else if (estimatedDba < kAlarmOffDb) {
    alarmActive = false;
  }

  digitalWrite(kRedLedPin, alarmActive ? HIGH : LOW);
  digitalWrite(kGreenLedPin, alarmActive ? LOW : HIGH);

  char payload[96];

  const long peakToPeak =
    static_cast<long>(maximumSample - minimumSample);

  snprintf(
    payload,
    sizeof(payload),
    "sound_peak_to_peak=%ld\nsound_db_estimate=%.1f\n",
    peakToPeak,
    estimatedDba
  );

  Serial.print(payload);

  if (phone.hasClient()) {
    phone.print(payload);
  }

  resetPeakWindow();
}

}

void setup() {
  Serial.begin(115200);

  initializeOutputs();

  if (!phone.begin(kBluetoothName)) {
    Serial.println("Bluetooth initialization failed");
  }

  microphoneReady = initializeMicrophone();

  if (!microphoneReady) {
    Serial.println("Microphone initialization failed");

    digitalWrite(kGreenLedPin, LOW);
    digitalWrite(kRedLedPin, HIGH);
  }

  delay(100);
}

void loop() {
  if (!microphoneReady) {
    delay(100);
    return;
  }

  collectSoundSamples();
  reportSoundLevel();

  ledcWriteTone(
    kBuzzerPin,
    alarmActive && (millis() % 1000 < kBeepOnMs)
      ? kBuzzerToneHz
      : 0
  );
}

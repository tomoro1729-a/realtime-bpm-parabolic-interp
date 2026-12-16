#include <arduinoFFT.h>
#include <math.h>

// =====================================================
// SF Autocorrelation w/ Mean Subtraction + Parabolic Interpolation
// =====================================================
const int SAMPLE_RATE = 22050;
const int FFT_SIZE = 512;

float vReal[FFT_SIZE];
float vImag[FFT_SIZE];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, FFT_SIZE, SAMPLE_RATE, true);
int sampleIndex = 0;

// =====================================================
// Spectral Flux
// =====================================================
const int SPECTRUM_SIZE = FFT_SIZE / 2;
float previousSpectrum[SPECTRUM_SIZE];
bool firstFrame = true;

// =====================================================
// 動的閾値
// =====================================================
const float FRAME_INTERVAL = (float)FFT_SIZE / SAMPLE_RATE;

const float AVERAGE_TAU = 0.5;
const float AVERAGE_ALPHA = FRAME_INTERVAL / (AVERAGE_TAU + FRAME_INTERVAL);
const float THRESHOLD_FACTOR = 1.8;
float averageFlux = 0.0;

// =====================================================
// Onset
// =====================================================
bool aboveThreshold = false;
const unsigned long REFRACTORY_TIME = 200;
unsigned long lastOnsetTime = 0;

// =====================================================
// LED
// =====================================================
const unsigned long LED_ON_TIME = 20;
unsigned long ledOnTime = 0;
bool ledIsOn = false;

// =====================================================
// SF自己相関
// =====================================================
// 約8秒分 (344 × 23.22 ms ≒ 8.0 s)
const int SF_BUFFER_SIZE = 344;
const int MIN_CORRELATION_SAMPLES = 80;

float sfBuffer[SF_BUFFER_SIZE];
int sfWriteIndex = 0;
int sfDataCount = 0;

// -----------------------------------------------------
// BPM探索範囲: 60～200 BPM → lag ≒ 13～43
// 放物線補間のため、計算・格納範囲は両隣1サンプル拡張 (12～44)
// -----------------------------------------------------
const int MIN_LAG = 13;
const int MAX_LAG = 43;
const int CALC_MIN_LAG = MIN_LAG - 1;
const int CALC_MAX_LAG = MAX_LAG + 1;

float correlation[CALC_MAX_LAG + 1];

// -----------------------------------------------------
// 推定結果
// -----------------------------------------------------
int dominantLag = 0;
float refinedLag = 0.0f;
float correlationIOI = 0.0;
float correlationBPM = 0.0;

// =====================================================
// Serial返送
// =====================================================
const int REPORT_INTERVAL = 1;
int reportCounter = 0;

const unsigned long CORRELATION_INTERVAL = 2000;
unsigned long lastCorrelationTime = millis();

// =====================================================
// 無受信時の自動リセット
// =====================================================
const unsigned long SERIAL_TIMEOUT = 2000;
unsigned long lastReceiveTime = 0;
bool receiving = false;

// =====================================================
// LED更新
// =====================================================
void updateLED() {
  if (ledIsOn && millis() - ledOnTime >= LED_ON_TIME) {
    digitalWrite(LED_BUILTIN, LOW);
    ledIsOn = false;
  }
}

// =====================================================
// 相関処理タイミング
// =====================================================
void updateCorrelation() {
  if (!receiving) {
    return;
  }

  if (millis() - lastCorrelationTime >= CORRELATION_INTERVAL) {
    lastCorrelationTime = millis();
    if (sfDataCount < MIN_CORRELATION_SAMPLES) {
      return;
    }
    calculateCorrelation();
    sendCorrelation();
  }
}

// =====================================================
// setup()
// =====================================================
void setup() {
  Serial.begin(230400);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  for (int k = 0; k < SPECTRUM_SIZE; k++) {
    previousSpectrum[k] = 0.0;
  }
  for (int i = 0; i < SF_BUFFER_SIZE; i++) {
    sfBuffer[i] = 0.0;
  }
  for (int lag = 0; lag <= CALC_MAX_LAG; lag++) {
    correlation[lag] = 0.0;
  }
}

// =====================================================
// loop()
// =====================================================
void loop() {
  updateLED();

  if (receiving && millis() - lastReceiveTime >= SERIAL_TIMEOUT) {
    resetAnalysisState();
    receiving = false;
  }
  updateCorrelation();

  while (Serial.available() > 0) {
    updateLED();
    updateCorrelation();

    int receivedByte = Serial.read();
    lastReceiveTime = millis();
    receiving = true;

    int sample1 = (receivedByte >> 4) & 0x0F;
    int sample2 = receivedByte & 0x0F;

    if (sample1 >= 8) {
      sample1 -= 16;
    }
    if (sample2 >= 8) {
      sample2 -= 16;
    }
    addSample(sample1);
    addSample(sample2);
  }
}

// =====================================================
// FFT bufferへ追加
// =====================================================
void addSample(int sample) {
  vReal[sampleIndex] = (float)sample;
  vImag[sampleIndex] = 0.0;

  sampleIndex++;

  if (sampleIndex >= FFT_SIZE) {
    processFFT();
    sampleIndex = 0;
  }
}

// =====================================================
// FFT / SF / Onset
// =====================================================
void processFFT() {
  float mean = 0.0;
  for (int i = 0; i < FFT_SIZE; i++) {
    mean += vReal[i];
  }
  mean /= FFT_SIZE;
  for (int i = 0; i < FFT_SIZE; i++) {
    vReal[i] -= mean;
  }

  FFT.windowing(FFTWindow::Hann, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  float spectralFlux = 0.0;
  for (int k = 1; k < SPECTRUM_SIZE; k++) {
    float currentSpectrum = vReal[k];
    float diff = currentSpectrum - previousSpectrum[k];

    if (diff > 0.0) {
      spectralFlux += diff;
    }
    previousSpectrum[k] = currentSpectrum;
  }

  if (firstFrame) {
    firstFrame = false;
    return;
  }

  averageFlux = averageFlux + AVERAGE_ALPHA * (spectralFlux - averageFlux);
  float residualFlux = spectralFlux - averageFlux;
  addSpectralFlux(residualFlux);

  float threshold = THRESHOLD_FACTOR * averageFlux;

  int onset = 0;
  unsigned long now = millis();
  bool risingEdge = !aboveThreshold && spectralFlux > threshold;
  aboveThreshold = (spectralFlux > threshold);

  if (risingEdge && now - lastOnsetTime >= REFRACTORY_TIME) {
    onset = 1;
    lastOnsetTime = now;

    digitalWrite(LED_BUILTIN, HIGH);
    ledOnTime = now;
    ledIsOn = true;
  }

  reportCounter++;
  if (reportCounter >= REPORT_INTERVAL || onset == 1) {
    Serial.print("D,");
    Serial.print(spectralFlux, 1);
    Serial.print(',');
    Serial.print(threshold, 1);
    Serial.print(',');
    Serial.print(onset);
    Serial.print(',');
    Serial.println(correlationBPM, 1);
    reportCounter = 0;
  }
}

// =====================================================
// SFリングバッファへ追加
// =====================================================
void addSpectralFlux(float spectralFlux) {
  sfBuffer[sfWriteIndex] = spectralFlux;
  sfWriteIndex++;

  if (sfWriteIndex >= SF_BUFFER_SIZE) {
    sfWriteIndex = 0;
  }

  if (sfDataCount < SF_BUFFER_SIZE) {
    sfDataCount++;
  }
}

// =====================================================
// SFを古い順に取得 (offset=0 : 最古)
// =====================================================
float getSpectralFlux(int offset) {
  int start = sfWriteIndex - sfDataCount;

  if (start < 0) {
    start += SF_BUFFER_SIZE;
  }

  int index = (start + offset) % SF_BUFFER_SIZE;
  return sfBuffer[index];
}

// =====================================================
// 放物線補間によるピーク位置のサブフレーム推定
// 戻り値: bestLag からの変位 delta (-0.5 ～ +0.5)
// =====================================================
float parabolicInterpolation(int lag) {
  if (lag <= CALC_MIN_LAG || lag >= CALC_MAX_LAG) {
    return 0.0f;
  }

  float ym1 = correlation[lag - 1];
  float y0  = correlation[lag];
  float yp1 = correlation[lag + 1];

  float denom = ym1 - 2.0f * y0 + yp1;
  // 上に凸（denom < 0）かつゼロ除算回避
  if (denom >= -1e-9f) {
    return 0.0f;
  }

  float delta = 0.5f * (ym1 - yp1) / denom;
  if (isnan(delta) || isinf(delta) || delta < -0.5f || delta > 0.5f) {
    return 0.0f;
  }

  return delta;
}

// =====================================================
// SF自己相関 + 放物線補間
// =====================================================
void calculateCorrelation() {
  if (sfDataCount <= CALC_MAX_LAG) {
    return;
  }

  float bestValue = -1.0e30;
  int bestLag = 0;

  // 補間用に CALC_MIN_LAG ～ CALC_MAX_LAG まで相関を計算
  for (int lag = CALC_MIN_LAG; lag <= CALC_MAX_LAG; lag++) {
    float sum = 0.0;

    for (int n = lag; n < sfDataCount; n++) {
      float x1 = getSpectralFlux(n);
      float x2 = getSpectralFlux(n - lag);
      sum += x1 * x2;
    }

    int count = sfDataCount - lag;
    float value = (float)(sum / count);
    correlation[lag] = value;

    // ピーク探索は本来の探索範囲 MIN_LAG ～ MAX_LAG に限定
    if (lag >= MIN_LAG && lag <= MAX_LAG && value > bestValue) {
      bestValue = value;
      bestLag = lag;
    }
  }

  if (bestLag >= MIN_LAG && bestValue > 0.0f) {
    dominantLag = bestLag;
    float delta = parabolicInterpolation(bestLag);
    refinedLag = (float)bestLag + delta;

    correlationIOI = refinedLag * FRAME_INTERVAL * 1000.0f;
    correlationBPM = 60000.0f / correlationIOI;
  } else {
    dominantLag = 0;
    refinedLag = 0.0f;
    correlationIOI = 0.0f;
    correlationBPM = 0.0f;
  }
}

// =====================================================
// 相関配列をProcessingへ
// C,dominantLag,refinedLag,correlationIOI,correlationBPM,corr13,...,corr43
// =====================================================
void sendCorrelation() {
  Serial.print("C,");
  Serial.print(dominantLag);

  Serial.print(',');
  Serial.print(refinedLag, 2);

  Serial.print(',');
  Serial.print(correlationIOI, 1);

  Serial.print(',');
  Serial.print(correlationBPM, 1);

  for (int lag = MIN_LAG; lag <= MAX_LAG; lag++) {
    Serial.print(',');
    Serial.print(correlation[lag], 2);
  }
  Serial.println();
}

void resetAnalysisState() {
  sampleIndex = 0;

  for (int i = 0; i < FFT_SIZE; i++) {
    vReal[i] = 0.0;
    vImag[i] = 0.0;
  }

  for (int k = 0; k < SPECTRUM_SIZE; k++) {
    previousSpectrum[k] = 0.0;
  }

  firstFrame = true;
  averageFlux = 0.0;

  aboveThreshold = false;
  lastOnsetTime = 0;

  for (int i = 0; i < SF_BUFFER_SIZE; i++) {
    sfBuffer[i] = 0.0;
  }
  sfWriteIndex = 0;
  sfDataCount = 0;

  for (int lag = 0; lag <= CALC_MAX_LAG; lag++) {
    correlation[lag] = 0.0;
  }

  dominantLag = 0;
  refinedLag = 0.0f;
  correlationIOI = 0.0;
  correlationBPM = 0.0;

  reportCounter = 0;
  lastCorrelationTime = millis();

  digitalWrite(LED_BUILTIN, LOW);
  ledIsOn = false;
}
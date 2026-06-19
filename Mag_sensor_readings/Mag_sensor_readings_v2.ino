#include <Wire.h>
#include <Arduino.h>
#include <Adafruit_MLX90393.h>
#include <math.h>

// =====================================================
// CONTINUUM MAGNETIC CONTROLLER (SUSTAINED TOUCH MODEL)
// =====================================================

// ----------------------------
// SENSOR SETUP
// ----------------------------

Adafruit_MLX90393 sensor[4];

// physical positions (mm)
float sensorPos[4] = {0.0, 52.0, 104.0, 156.0};

// I2C buses + addresses
TwoWire* bus[4] = {&Wire, &Wire1, &Wire2, &Wire2};
uint8_t addr[4] = {0x18, 0x18, 0x18, 0x19};

// ----------------------------
// BASELINE SYSTEM
// ----------------------------

float baseline[4][3];
float baselineDir[4][3];

// filtered sensor signal
float filtered[4] = {0, 0, 0, 0};

// ----------------------------
// CONTINUUM STATE
// ----------------------------

bool touchActive = false;
bool noteOn = false;

// envelope (IMPORTANT: stabilizes “pressure feel”)
float signalEnvelope = 0;

// last time we saw meaningful touch energy
unsigned long lastTouchTime = 0;

// ----------------------------
// TUNING PARAMETERS
// ----------------------------

const float TOUCH_ON  = 2.8;
const float TOUCH_OFF = 1.6;

// how long signal must remain low before release (ms)
const unsigned long RELEASE_TIME_MS = 120;

// smoothing for projection signal
const float SMOOTHING = 0.25;

// strip length
const float STRIP_LEN = 156.0;

// MIDI note
const int MIDI_NOTE = 60;

// =====================================================
// SENSOR INIT
// =====================================================

void initSensor(int i, const char* name)
{
  if (!sensor[i].begin_I2C(addr[i], bus[i]))
  {
    Serial.print(name);
    Serial.println(" NOT FOUND");
    while (1) delay(10);
  }

  sensor[i].setGain(MLX90393_GAIN_1X);
  sensor[i].setResolution(MLX90393_X, MLX90393_RES_17);
  sensor[i].setResolution(MLX90393_Y, MLX90393_RES_17);
  sensor[i].setResolution(MLX90393_Z, MLX90393_RES_16);
  sensor[i].setOversampling(MLX90393_OSR_3);
  sensor[i].setFilter(MLX90393_FILTER_5);

  Serial.print(name);
  Serial.println(" READY");
}

// =====================================================
// BASELINE CAPTURE
// =====================================================

void captureBaseline()
{
  Serial.println("Capturing baseline... DO NOT TOUCH");
  delay(2000);

  for (int s = 0; s < 4; s++)
  {
    float sx = 0, sy = 0, sz = 0;

    for (int i = 0; i < 80; i++)
    {
      float x, y, z;
      sensor[s].readData(&x, &y, &z);

      sx += x;
      sy += y;
      sz += z;

      delay(2);
    }

    baseline[s][0] = sx / 80.0;
    baseline[s][1] = sy / 80.0;
    baseline[s][2] = sz / 80.0;

    float mag =
      sqrt(
        baseline[s][0]*baseline[s][0] +
        baseline[s][1]*baseline[s][1] +
        baseline[s][2]*baseline[s][2]
      );

    if (mag < 1e-6) mag = 1.0;

    baselineDir[s][0] = baseline[s][0] / mag;
    baselineDir[s][1] = baseline[s][1] / mag;
    baselineDir[s][2] = baseline[s][2] / mag;
  }

  Serial.println("Baseline complete");
}

// =====================================================
// SENSOR READ (PROJECTION MODEL)
// =====================================================

void readSensors()
{
  for (int s = 0; s < 4; s++)
  {
    float x, y, z;
    sensor[s].readData(&x, &y, &z);

    float dx = x - baseline[s][0];
    float dy = y - baseline[s][1];
    float dz = z - baseline[s][2];

    float projection =
      dx * baselineDir[s][0] +
      dy * baselineDir[s][1] +
      dz * baselineDir[s][2];

    if (projection < 0)
      projection = 0;

    // stable smoothing (no attack/release bias)
    filtered[s] =
      (1.0 - SMOOTHING) * filtered[s] +
      SMOOTHING * projection;
  }
}

// =====================================================
// POSITION ESTIMATION
// =====================================================

float estimatePosition()
{
  float weighted = 0;
  float total = 0;

  for (int i = 0; i < 4; i++)
  {
    weighted += sensorPos[i] * filtered[i];
    total += filtered[i];
  }

  if (total < TOUCH_ON)
    return -1;

  if (total <= 1e-6)
    return -1;

  float pos = weighted / total;

  if (pos < 0) pos = 0;
  if (pos > STRIP_LEN) pos = STRIP_LEN;

  return pos;
}

// =====================================================
// MIDI OUTPUT
// =====================================================

void sendPitchBend(float pos)
{
  float norm = pos / STRIP_LEN;

  if (norm < 0) norm = 0;
  if (norm > 1) norm = 1;

  int value = (int)(norm * 16383);

  usbMIDI.sendPitchBend(value, 1);
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
  Serial.begin(115200);
  while (!Serial) delay(10);

  pinMode(LED_BUILTIN, OUTPUT);

  initSensor(0, "S1");
  initSensor(1, "S2");
  initSensor(2, "S3");
  initSensor(3, "S4");

  captureBaseline();

  Serial.println("READY");
}

// =====================================================
// LOOP (CONTINUUM BEHAVIOR MODEL)
// =====================================================

void loop()
{
  readSensors();

  float pos = estimatePosition();

  // ----------------------------
  // TOTAL ENERGY
  // ----------------------------
  float total = 0;
  for (int i = 0; i < 4; i++)
    total += filtered[i];

  // ----------------------------
  // SMOOTH ENVELOPE (KEY FIX)
  // ----------------------------
  signalEnvelope = 0.90 * signalEnvelope + 0.10 * total;

  // ----------------------------
  // TOUCH DETECTION WITH RELEASE DELAY
  // ----------------------------

  if (signalEnvelope > TOUCH_ON)
  {
    touchActive = true;
    lastTouchTime = millis();
  }

  if (touchActive &&
      (millis() - lastTouchTime > RELEASE_TIME_MS) &&
      signalEnvelope < TOUCH_OFF)
  {
    touchActive = false;
  }

  // ----------------------------
  // MIDI STATE MACHINE
  // ----------------------------
  if (touchActive && pos >= 0)
  {
    if (!noteOn)
    {
      usbMIDI.sendNoteOn(MIDI_NOTE, 100, 1);
      noteOn = true;
    }

    sendPitchBend(pos);
    digitalWrite(LED_BUILTIN, HIGH);
  }
  else
  {
    if (noteOn)
    {
      usbMIDI.sendNoteOff(MIDI_NOTE, 0, 1);
      noteOn = false;
    }

    digitalWrite(LED_BUILTIN, LOW);
  }

  // ----------------------------
  // DEBUG
  // ----------------------------
  Serial.print("pos:");
  Serial.print(pos);
  Serial.print("\t env:");
  Serial.print(signalEnvelope);
  Serial.print("\t state:");
  Serial.println(touchActive);

  delay(10);
}
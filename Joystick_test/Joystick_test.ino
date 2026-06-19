#include <Wire.h>
#include <Arduino.h>
#include <Adafruit_MLX90393.h>
#include <math.h>

// =====================================================
// CONTINUUM-STYLE 2D MAGNETIC INSTRUMENT
// X -> pitch (continuous ribbon)
// Y -> timbre deformation (modulation)
// Z -> pressure (volume)
// =====================================================

// ----------------------------
// SENSOR SETUP
// ----------------------------
Adafruit_MLX90393 sensor[2];

TwoWire* bus[2] = {&Wire, &Wire1};
uint8_t address[2] = {0x18, 0x18};

// ----------------------------
// BASELINE
// ----------------------------
float baseline[2][3];

float filterX[2] = {0, 0};
float filterY[2] = {0, 0};
float filterZ[2] = {0, 0};

const float SMOOTHING = 0.2f;

// ----------------------------
// STATE
// ----------------------------
bool touchActive = false;
bool noteOn = false;

// ----------------------------
// GEOMETRY
// ----------------------------
const float SENSOR_X[2] = {0.0f, 1.776f};
const float NOTE_SPACING = 0.8375f;

// ----------------------------
// THRESHOLDS
// ----------------------------
const float TOUCH_ON  = 5.5f;
const float TOUCH_OFF = 10.0f;

// =====================================================
// SENSOR INIT
// =====================================================
void initSensor(int i, const char* name)
{
  if (!sensor[i].begin_I2C(address[i], bus[i]))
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
// BASELINE
// =====================================================
void captureBaseline()
{
  Serial.println("Capturing baseline...");
  delay(1500);

  const int N = 100;

  for (int i = 0; i < 2; i++)
  {
    float sx = 0, sy = 0, sz = 0;

    for (int j = 0; j < N; j++)
    {
      float x, y, z;
      sensor[i].readData(&x, &y, &z);

      sx += x;
      sy += y;
      sz += z;

      delay(2);
    }

    baseline[i][0] = sx / N;
    baseline[i][1] = sy / N;
    baseline[i][2] = sz / N;
  }

  Serial.println("Baseline complete");
}

// =====================================================
// SENSOR READ
// =====================================================
void readSensors()
{
  for (int i = 0; i < 2; i++)
  {
    float x, y, z;
    sensor[i].readData(&x, &y, &z);

    float dx = x - baseline[i][0];
    float dy = y - baseline[i][1];
    float dz = z - baseline[i][2];

    filterX[i] = (1 - SMOOTHING) * filterX[i] + SMOOTHING * dx;
    filterY[i] = (1 - SMOOTHING) * filterY[i] + SMOOTHING * dy;
    filterZ[i] = (1 - SMOOTHING) * filterZ[i] + SMOOTHING * dz;
  }
}

// =====================================================
// FIELD ENERGY
// =====================================================
float energy(int i)
{
  return sqrt(
    filterX[i] * filterX[i] +
    filterY[i] * filterY[i] +
    filterZ[i] * filterZ[i]
  );
}

// =====================================================
// CONTINUOUS X (PITCH AXIS)
// =====================================================
float estimateX()
{
  float e1 = energy(0);
  float e2 = energy(1);

  float sum = e1 + e2;
  if (sum < 0.001f) return -1;

  float w1 = pow(e1, 1.6f);
  float w2 = pow(e2, 1.6f);

  float r = w2 / (w1 + w2);

  return r * SENSOR_X[1];
}

void panicAllNotes()
{
  for (int i = 0; i < 16; i++)
  {
    usbMIDI.sendControlChange(123, 0, i); // ALL NOTES OFF
    usbMIDI.sendControlChange(120, 0, i); // ALL SOUND OFF
  }
}

// =====================================================
// CONTINUOUS NOTE SPACE
// =====================================================
float estimateNote()
{
  float x = estimateX();
  if (x < 0) return -1;

  return x / NOTE_SPACING;
}

// =====================================================
// Y = TIMBRE (DO NOT AFFECT PITCH)
// =====================================================
float estimateTimbre()
{
  float y0 = filterY[0];
  float y1 = filterY[1];

  float dy = (y0 - y1);

  float x = estimateX();
  float center = SENSOR_X[1] * 0.5f;

  float offset = (x - center);

  return tanh(dy * 0.2f + offset * 0.6f);
}

// =====================================================
// PRESSURE (VOLUME)
// =====================================================
float estimatePressure()
{
  return energy(0) + energy(1);
}

// =====================================================
// MIDI HELPERS
// =====================================================
int getMidiNote()
{
  return 60; // ALWAYS ONE CONTINUOUS VOICE
}

float getAmplitude()
{
  float p = estimatePressure();

  // smooth exponential curve (feels natural, not linear)
  float amp = tanh(p * 0.35f);

  return amp;
}

void sendVolume(float amp)
{
  int value = (int)(amp * 127.0f);

  if (value < 0) value = 0;
  if (value > 127) value = 127;

  usbMIDI.sendControlChange(11, value, 1);
}

void sendPitchBend(float x)
{
  float norm = x / SENSOR_X[1]; // 0 → 1

  if (norm < 0) norm = 0;
  if (norm > 1) norm = 1;

  int bend = (int)(norm * 16383.0f);

  usbMIDI.sendPitchBend(bend, 1);
}

// =====================================================
// TOUCH
// =====================================================
void updateTouch()
{
  float p = estimatePressure();

  if (p > TOUCH_ON) touchActive = true;
  if (p < TOUCH_OFF) touchActive = false;
}

// =====================================================
// SETUP
// =====================================================
void setup()
{
  Serial.begin(115200);
  while (!Serial) delay(10);

  panicAllNotes();

  initSensor(0, "S1");
  initSensor(1, "S2");

  captureBaseline();

  Serial.println("READY");
}

// =====================================================
// LOOP
// =====================================================
void loop()
{
  readSensors();

  updateTouch();

  float note = estimateNote();
  float timbre = estimateTimbre();
  float amp = getAmplitude();

  int midiNote = getMidiNote();

  static unsigned long lastUpdate = 0;

if (touchActive)
{
  if (!noteOn)
  {
    usbMIDI.sendNoteOn(60, 100, 1);
    noteOn = true;
  }

  float x = estimateX();

  sendPitchBend(x);
  sendVolume(getAmplitude());
  usbMIDI.sendControlChange(74, (int)(estimateTimbre() * 127 + 64), 1);

  // 🔥 CRITICAL: keep voice "alive"
  if (millis() - lastUpdate > 20)
  {
    usbMIDI.sendAfterTouch(127, 1); // keeps synth engaged
    lastUpdate = millis();
  }
}
  else
  {
    if (noteOn)
    {
      usbMIDI.sendNoteOff(60, 0, 1);
      noteOn = false;
    }
  }

  printTouch();

  delay(3);
}

void printRawSensors()
{
  Serial.print("RAW | ");

  Serial.print("S1:");
  Serial.print(filterX[0], 2); Serial.print(",");
  Serial.print(filterY[0], 2); Serial.print(",");
  Serial.print(filterZ[0], 2);

  Serial.print(" | S2:");
  Serial.print(filterX[1], 2); Serial.print(",");
  Serial.print(filterY[1], 2); Serial.print(",");
  Serial.print(filterZ[1], 2);

  Serial.println();
}

void printEnergy()
{
  float e1 = energy(0);
  float e2 = energy(1);

  Serial.print("ENERGY | ");
  Serial.print("E1:");
  Serial.print(e1, 3);

  Serial.print(" E2:");
  Serial.print(e2, 3);

  Serial.print(" SUM:");
  Serial.println(e1 + e2, 3);
}

void printPosition()
{
  float x = estimateX();
  float n = estimateNote();
  float y = estimateTimbre();
  float p = estimatePressure();

  Serial.print("POS | ");

  Serial.print("X(in):");
  Serial.print(x, 3);

  Serial.print(" NOTE:");
  Serial.print(n, 3);

  Serial.print(" TIMBRE:");
  Serial.print(y, 3);

  Serial.print(" PRESS:");
  Serial.println(p, 3);
}

void printMidi()
{
  int note = getMidiNote();
  int amp = getAmplitude();
  float bend = estimateNote();

  Serial.print("MIDI | ");

  Serial.print("NOTE:");
  Serial.print(note);

  Serial.print(" Amplitude:");
  Serial.print(amp);

  Serial.print(" BEND_NOTE:");
  Serial.println(bend, 3);
}

void printTouch()
{
  Serial.print("TOUCH | ");
  Serial.print("ACTIVE:");
  Serial.print(touchActive);

  Serial.print(" PRESS:");
  Serial.println(estimatePressure(), 3);
}
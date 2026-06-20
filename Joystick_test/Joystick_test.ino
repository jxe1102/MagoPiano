#include <Wire.h>
#include <Arduino.h>
#include <Adafruit_MLX90393.h>
#include <math.h>
#include <EEPROM.h>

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
// Calibration Button Setup
// ----------------------------

const int CalibrationButton = 2;
unsigned long lastButtonTime = 0;
const unsigned long debounceMs = 250;

bool calibrationComplete = false;

float pressureScale = 50.0f; // tuned during calibration

// ----------------------------
// BASELINE
// ----------------------------
float baseline[2][3];

float filterX[2] = {0, 0};
float filterY[2] = {0, 0};
float filterZ[2] = {0, 0};

const float SMOOTHING_XY = 0.2f;
const float SMOOTHING_Z = 0.4f;

float baseX0 = 0.0f;
float baseX1 = 0.0f;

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
const float TOUCH_ON  = 0.6f;
const float TOUCH_OFF = 0.4f;




struct CalibrationPoint
{
    const char* name;

    float xPos;
    float yPos;

    float s0x;
    float s0y;
    float s0z;

    float s1x;
    float s1y;
    float s1z;
};

CalibrationPoint cal[5];

enum CalState
{
    CAL_LEFT,
    CAL_RIGHT,
    CAL_TOP,
    CAL_BOTTOM,
    CAL_CENTER,
    CAL_DONE
};

CalState calState = CAL_LEFT;

const uint32_t CAL_MAGIC = 0xC0A1BEEF;

struct CalibrationBlob
{
    uint32_t magic;
    CalibrationPoint cal[5];
};

struct FeatureVector {
    float x;
    float y;
    float z;
};

FeatureVector getFeature0()
{
    return {
        -filterY[0],
         filterX[0],
        -filterZ[0]
    };
}

FeatureVector getFeature1()
{
    return {
        -filterY[1],
         filterX[1],
        -filterZ[1]
    };
}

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
  sensor[i].setOversampling(MLX90393_OSR_1);
  sensor[i].setFilter(MLX90393_FILTER_2);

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

    filterX[i] = (1 - SMOOTHING_XY) * filterX[i] + SMOOTHING_XY * dx;
    filterY[i] = (1 - SMOOTHING_XY) * filterY[i] + SMOOTHING_XY * dy;
    filterZ[i] = (1 - SMOOTHING_Z) * filterZ[i] + SMOOTHING_Z * dz;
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
// Distance Estimation
// =====================================================
float distanceToPoint(int i)
{
    float dx = getInstrumentX0() - cal[i].s0x;
    float dy = getInstrumentY0() - cal[i].s0y;
    float dz = getPressure0() - cal[i].s0z;

    float dx1 = getInstrumentX1() - cal[i].s1x;
    float dy1 = getInstrumentY1() - cal[i].s1y;
    float dz1 = getPressure1() - cal[i].s1z;

    float d0 = sqrt(dx*dx + dy*dy + dz*dz);
    float d1 = sqrt(dx1*dx1 + dy1*dy1 + dz1*dz1);

    return 0.6f * d0 + 0.4f * d1;
}


float estimateXCal()
{
    float wx = 0;
    float wsum = 0;

    for(int i=0;i<5;i++)
    {
        float d = distanceToPoint(i);

        float w = exp(-d * 3.0f);

        wx += w * cal[i].xPos;
        wsum += w;
    }

    if (wsum < 1e-6f) return 0.0f;
    return wx / wsum;
}

float estimateYCal()
{
    float wy = 0;
    float wsum = 0;

    for(int i=0;i<5;i++)
    {
        float d = distanceToPoint(i);

        float w = exp(-d * 2.5f);

        wy += w * cal[i].yPos;
        wsum += w;
    }

    return wy / wsum;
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
  float x = estimateXCal();
  if (x < 0) return -1;

  return x / NOTE_SPACING;
}

// =====================================================
// Y = TIMBRE (DO NOT AFFECT PITCH)
// =====================================================
float estimateTimbre()
{
    // spatial differences between sensors
    float dx = (filterX[0] - filterX[1]);
    float dy = (filterY[0] - filterY[1]);
    float dz = (filterZ[0] - filterZ[1]);

    // remove gross position influence (important)
    float posX = estimateXCal();

    // normalize position into -1..1
    float xMin = cal[0].xPos;
    float xMax = cal[1].xPos;
    float normX = (posX - xMin) / (xMax - xMin);
    normX = normX * 2.0f - 1.0f;

    // remove position leakage
    float asymmetry =
        dy +
        0.3f * dx +
        0.2f * dz;

    // key improvement: make it position-invariant
    float corrected =
        asymmetry - (normX * 0.5f);

    return tanh(corrected * 0.15f);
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
  float p = estimatePressure() / pressureScale;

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
  float p = estimatePressure() / pressureScale;

  if (p > TOUCH_ON) touchActive = true;
  if (p < TOUCH_OFF) touchActive = false;
}


void saveCalibrationToEEPROM()
{
    CalibrationBlob blob;
    blob.magic = CAL_MAGIC;

    memcpy(blob.cal, cal, sizeof(cal));

    EEPROM.put(0, blob);

    Serial.println("Calibration saved to EEPROM");
}

bool loadCalibrationFromEEPROM()
{
    CalibrationBlob blob;
    EEPROM.get(0, blob);

    if (blob.magic != CAL_MAGIC)
    {
        Serial.println("No valid calibration found");
        return false;
    }

    memcpy(cal, blob.cal, sizeof(cal));

    Serial.println("Calibration loaded from EEPROM");
    return true;
}

void resetCalibration()
{
    for(int i=0;i<5;i++)
    {
        cal[i].xPos = 0;
        cal[i].yPos = 0;

        cal[i].s0x = cal[i].s0y = cal[i].s0z = 0;
        cal[i].s1x = cal[i].s1y = cal[i].s1z = 0;
    }
}


void saveCalibrationPoint(int idx,
                          const char* name,
                          float xPos,
                          float yPos)
{
    cal[idx].name = name;

    cal[idx].xPos = xPos;
    cal[idx].yPos = yPos;

    readSensors();
    FeatureVector f0 = getFeature0();
    FeatureVector f1 = getFeature1();

    cal[idx].s0x = f0.x;
    cal[idx].s0y = f0.y;
    cal[idx].s0z = f0.z;

    cal[idx].s1x = f1.x;
    cal[idx].s1y = f1.y;
    cal[idx].s1z = f1.z;

    Serial.print("Captured: ");
    Serial.println(name);
}

void normalizeCalibration()
{
    float minX = cal[0].xPos;
    float maxX = cal[0].xPos;

    for (int i = 1; i < 5; i++)
    {
        minX = min(minX, cal[i].xPos);
        maxX = max(maxX, cal[i].xPos);
    }

    float range = maxX - minX;
    if (range < 0.001f) range = 1.0f;

    for (int i = 0; i < 5; i++)
    {
        cal[i].xPos = (cal[i].xPos - minX) / range;
    }

    float minY = cal[0].yPos;
    float maxY = cal[0].yPos;

    for (int i = 1; i < 5; i++)
    {
        minY = min(minY, cal[i].yPos);
        maxY = max(maxY, cal[i].yPos);
    }

    float rangeY = maxY - minY;
    if (rangeY < 0.001f) rangeY = 1.0f;

    for (int i = 0; i < 5; i++)
    {
        cal[i].yPos = (cal[i].yPos - minY) / rangeY;
    }
}

void runCalibration() {
    static bool lastButton = HIGH;
    bool button = digitalRead(CalibrationButton);

    if ((millis() - lastButtonTime > debounceMs) &&
        lastButton == HIGH && button == LOW)
    {
      lastButtonTime = millis();
      
      switch(calState)
        {
            case CAL_LEFT:

                Serial.println("LEFT SAVED");
                saveCalibrationPoint(
                    0,
                    "LEFT",
                    0.0f,
                    0.5f
                );

                Serial.println("Move to RIGHT");
                calState = CAL_RIGHT;
                break;

            case CAL_RIGHT:

                saveCalibrationPoint(
                    1,
                    "RIGHT",
                    1.0f,
                    0.5f
                );

                Serial.println("Move to TOP");
                calState = CAL_TOP;
                break;

            case CAL_TOP:

                saveCalibrationPoint(
                    2,
                    "TOP",
                    0.5f,
                    1.0f
                );

                Serial.println("Move to BOTTOM");
                calState = CAL_BOTTOM;
                break;

            case CAL_BOTTOM:

                saveCalibrationPoint(
                    3,
                    "BOTTOM",
                    0.5f,
                    0.0f
                );

                Serial.println("Move to CENTER");
                calState = CAL_CENTER;
                break;

            case CAL_CENTER:

                saveCalibrationPoint(
                    4,
                    "CENTER",
                    0.5f,
                    0.5f
                );

                baseX0 =
                  (cal[0].s0x + cal[1].s0x + cal[2].s0x) / 3.0f;

                baseX1 =
                    (cal[3].s1x + cal[4].s1x) / 2.0f;

                Serial.print("baseX0=");
                Serial.println(baseX0);

                Serial.print("baseX1=");
                Serial.println(baseX1);

                calState = CAL_DONE;
                normalizeCalibration();
                saveCalibrationToEEPROM();
                calibrationComplete = true;
                Serial.println("Calibration Complete + Saved");
                break;

            default:
                break;
        }
    }

    lastButton = button;
}


float getInstrumentX0()
{
    return -filterY[0];
}

float getInstrumentY0()
{
    return filterX[0];
}

float getPressure0()
{
    return -filterZ[0];
}

float getInstrumentX1()
{
    return -filterY[1];
}

float getInstrumentY1()
{
    return filterX[1];
}

float getPressure1()
{
    return -filterZ[1];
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

  pinMode(CalibrationButton, INPUT_PULLUP);

  resetCalibration();

  if (!loadCalibrationFromEEPROM())
  {
    Serial.println("No saved calibration → starting fresh");
  }
  else
  {
    Serial.println("Using saved calibration");
    calibrationComplete = true;
    calState = CAL_DONE;
    
  }

  captureBaseline();

  Serial.println("READY");
}

// =====================================================
// LOOP
// =====================================================
void loop()
{
  if (!calibrationComplete)
  {
    if (Serial.available()){
      char c  = Serial.read();
      if (c == 'c'){
        Serial.println("Forcing recalibration...");
        calState = CAL_LEFT;
        switch(calState)
        {
            case CAL_LEFT:   Serial.println("LEFT"); break;
            case CAL_RIGHT:  Serial.println("RIGHT"); break;
            case CAL_TOP:    Serial.println("TOP"); break;
            case CAL_BOTTOM: Serial.println("BOTTOM"); break;
            case CAL_CENTER: Serial.println("CENTER"); break;
            case CAL_DONE:   Serial.println("DONE"); break;
        }

        delay(300); // prevents serial spam
      }
    }
    runCalibration();
    return;
  }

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

  float x = estimateXCal();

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

  printDebug();

  delay(3);
}


void printDebug()
{
  static uint32_t lastPrint = 0;

    if (millis() - lastPrint < 1000)
        return;   // 10 Hz print rate

    lastPrint = millis();

    printRaw();
    printTouch();

}

void printRaw()
{
    Serial.print(filterX[0],1);
    Serial.print(",");

    Serial.print(filterY[0],1);
    Serial.print(",");

    Serial.print(filterZ[0],1);
    Serial.print(" | ");

    Serial.print(filterX[1],1);
    Serial.print(",");

    Serial.print(filterY[1],1);
    Serial.print(",");

    Serial.println(filterZ[1],1);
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

  Serial.println(estimateXCal());
}

void printPosition()
{
  float x = estimateXCal();
  float n = estimateNote();
  float y = estimateTimbre();
  float p = estimatePressure() / pressureScale;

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
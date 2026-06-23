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
const int NUM_SENSORS = 4;
Adafruit_MLX90393 sensor[NUM_SENSORS];

TwoWire* bus[3] = {&Wire, &Wire1, &Wire2}; // Wire = pin 19/18, Wire1 = pin 17/16, Wire2 = pin 24/25
uint8_t address[NUM_SENSORS] = {0x18, 0x18, 0x18, 0x19};

// ----------------------------
// Calibration Button Setup
// ----------------------------

const int CalibrationButton = 2;
unsigned long lastButtonTime = 0;
const unsigned long debounceMs = 250;

// ----------------------------
// Calibration Setup
// ----------------------------

bool calibrationComplete = false;
float pressureScale = 50.0f; // tuned during calibration


const int FEATURES_PER_SENSOR = 3;
const int TOTAL_FEATURES = NUM_SENSORS * FEATURES_PER_SENSOR;
float featureVariance[TOTAL_FEATURES] = {0};

// ----------------------------
// BASELINE Readying Array Setup (No pressing)
// ----------------------------
float baseline[NUM_SENSORS][FEATURES_PER_SENSOR];

float filterX[NUM_SENSORS] = {0, 0, 0, 0};
float filterY[NUM_SENSORS] = {0, 0, 0, 0};
float filterZ[NUM_SENSORS] = {0, 0, 0, 0};

const float SMOOTHING_XY = 0.2f;
const float SMOOTHING_Z = 0.4f;

// ----------------------------
// STATE Controls
// ----------------------------
bool touchActive = false;
bool noteOn = false;

// ----------------------------
// GEOMETRY
// ----------------------------
const float SENSOR_X[NUM_SENSORS] = {1.55f, 1.76f,3.625f,3.85f};
const float SENSOR_Y[NUM_SENSORS] = {0.83f,2.356f,0.64f,2.67f};
const float noteSpacing = 0.701f;

// ----------------------------
// THRESHOLDS (These are the limits that turn on an off the "note pressed" state)
// ----------------------------
const float TOUCH_ON  = 0.6f;
const float TOUCH_OFF = 0.4f;

float featureScale[TOTAL_FEATURES];

// Struct used to calibrate the x and y position based on sensor readings
struct CalibrationPoint
{
    float xPos;
    float yPos;

    uint8_t note;
    uint8_t position; // 0=bottom, 1=middle, 2=top

    float features[TOTAL_FEATURES];
};

// Set the size of the calibration array bottom, middle, and top of each note
const int numberOfNotes = 8;
const int calibrationPointsPerStep = 5; // bottom, bottom quarter, middle, middle quarter, top
int calState = 0;
const int calibrationPoints = numberOfNotes*calibrationPointsPerStep;
int currentCalStep = 0;


CalibrationPoint cal[calibrationPoints];


int getCalibrationIndex()
{
    return currentCalStep * calibrationPointsPerStep + (int)calState;
}


void normalizeCalibration()
{
    float minX = cal[0].xPos;
    float maxX = cal[0].xPos;

    for (int i = 1; i < calibrationPoints; i++)
    {
        minX = min(minX, cal[i].xPos);
        maxX = max(maxX, cal[i].xPos);
    }

    float range = maxX - minX;
    if (range < 0.001f) range = 1.0f;

    for (int i = 0; i < calibrationPoints; i++)
    {
        cal[i].xPos = (cal[i].xPos - minX) / range;
    }

    float minY = cal[0].yPos;
    float maxY = cal[0].yPos;

    for (int i = 1; i < calibrationPoints; i++)
    {
        minY = min(minY, cal[i].yPos);
        maxY = max(maxY, cal[i].yPos);
    }

    float rangeY = maxY - minY;
    if (rangeY < 0.001f) rangeY = 1.0f;

    for (int i = 0; i < calibrationPoints; i++)
    {
        cal[i].yPos = (cal[i].yPos - minY) / rangeY;
    }
}

const uint32_t CAL_MAGIC = 0xC0A1BEEF;

struct CalibrationBlob
{
    uint32_t magic;
    CalibrationPoint cal[calibrationPoints];
};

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
    memset(cal, 0, sizeof(cal));
}

// Used to work through the calibration lifecycle
void advanceCalibration()
{
    calState++;
    if (calState >= calibrationPointsPerStep){
        calState = 0;
        currentCalStep++;
    }

    if (currentCalStep >= numberOfNotes){
        calibrationComplete = true;
        normalizeCalibration();
        saveCalibrationToEEPROM();
        for (int i = 0; i < TOTAL_FEATURES; i++)
        {
            featureScale[i] = sqrt(featureVariance[i] + 1e-4f);
        }
        Serial.println("Calibration complete :)");
    }
}

struct Neighbor
{
    float d;
    int idx;
};

struct PositionEstimate
{
    float x;
    float y;
    float confidence;
};

struct FeatureVector {
    float x;
    float y;
    float z;
};

FeatureVector getFeature0()
{
    return {
        filterX[0],
        filterY[0],
        -filterZ[0]
    };
}

FeatureVector getFeature1()
{
    return {
        filterX[1],
        filterY[1],
        -filterZ[1]
    };
}

FeatureVector getFeature2()
{
    return {
        filterX[2],
        filterY[2],
        -filterZ[2]
    };
}

FeatureVector getFeature3()
{
    return {
        filterX[3],
        filterY[3],
        -filterZ[3]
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
  sensor[i].setOversampling(MLX90393_OSR_1); // This was reduced to _1 to get faster response
  sensor[i].setFilter(MLX90393_FILTER_2); // This was reduced to _2 to get faster response

  Serial.print(name);
  Serial.println(" READY");
}

// =====================================================
// BASELINE
// This will capture the baseline reading for each sensor when the instrument is not being played.
// =====================================================
void captureBaseline()
{
  Serial.println("Capturing baseline...");
  delay(1500);

  const int NumberOfSamples = 100;

  for (int i = 0; i < NUM_SENSORS; i++)
  {
    float sx = 0, sy = 0, sz = 0;

    for (int j = 0; j < NumberOfSamples; j++)
    {
      float x, y, z;
      sensor[i].readData(&x, &y, &z);

      sx += x;
      sy += y;
      sz += z;

      delay(2);
    }

    baseline[i][0] = sx / NumberOfSamples;
    baseline[i][1] = sy / NumberOfSamples;
    baseline[i][2] = sz / NumberOfSamples;
  }

  Serial.println("Baseline complete");
}

// =====================================================
// SENSOR READ
// =====================================================
void readSensors()
{
  for (int i = 0; i < NUM_SENSORS; i++)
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
float distanceToPoint(int idx)
{
    float current[TOTAL_FEATURES] =
    {
        getFeature0().x,
        getFeature0().y,
        getFeature0().z,

        getFeature1().x,
        getFeature1().y,
        getFeature1().z,

        getFeature2().x,
        getFeature2().y,
        getFeature2().z,

        getFeature3().x,
        getFeature3().y,
        getFeature3().z
    };

    float d2 = 0.0f;

    for (int i = 0; i < TOTAL_FEATURES; i++)
    {
        float e = current[i] - cal[idx].features[i];
        d2 +=
            (e * e) /
            (featureScale[i] * featureScale[i]);
    }

    return sqrt(d2);
}

float likelihood(int i)
    {
        float d = distanceToPoint(i);
        return expf(-d * d * 8.0f);
    }

float activation[calibrationPoints];
    for (int i = 0; i < calibrationPoints; i++)
    {
        activation[i] = likelihood(i);
    }


struct Track {
    bool active;
    float x, y;
    float vx, vy;
    int age;
    int id;
};

const int MAX_TOUCHES = 2;

struct Touch {
    float x, y;
    float confidence;
    bool active;
};

Touch touches[MAX_TOUCHES];


void updateTracks()
{
    bool usedTouch[MAX_TOUCHES] = {false};

    for (int i = 0; i < MAX_TOUCHES; i++)
    {
        if (!tracks[i].active) continue;

        float bestD = 1e9;
        int bestT = -1;

        for (int t = 0; t < MAX_TOUCHES; t++)
        {
            if (usedTouch[t]) continue;
            if (!touches[t].active) continue;

            float d = dist(tracks[i].x, tracks[i].y,
                           touches[t].x, touches[t].y);

            if (d < bestD && d < 0.12f)
            {
                bestD = d;
                bestT = t;
            }
        }

        if (bestT != -1)
        {
            // update track (low-pass filter)
            tracks[i].x = 0.7f * tracks[i].x + 0.3f * touches[bestT].x;
            tracks[i].y = 0.7f * tracks[i].y + 0.3f * touches[bestT].y;

            tracks[i].age = 0;
            usedTouch[bestT] = true;
        }
        else
        {
            tracks[i].age++;
            if (tracks[i].age > 10)
                tracks[i].active = false;
        }
    }

    // spawn new tracks
    for (int t = 0; t < MAX_TOUCHES; t++)
    {
        if (!touches[t].active || usedTouch[t]) continue;

        // find free track slot
        for (int i = 0; i < MAX_TOUCHES; i++)
        {
            if (!tracks[i].active)
            {
                tracks[i].active = true;
                tracks[i].x = touches[t].x;
                tracks[i].y = touches[t].y;
                tracks[i].id = nextID++;
                tracks[i].age = 0;
                break;
            }
        }
    }
}

void extractTouches()
{
    float activation[calibrationPoints];
    bool suppressed[calibrationPoints] = {false};

    // compute activation
    for (int i = 0; i < calibrationPoints; i++)
        activation[i] = likelihood(i);

    for (int t = 0; t < MAX_TOUCHES; t++)
    {
        int best = -1;
        float bestVal = 0;

        // find strongest remaining peak
        for (int i = 0; i < calibrationPoints; i++)
        {
            if (suppressed[i]) continue;

            if (activation[i] > bestVal)
            {
                bestVal = activation[i];
                best = i;
            }
        }

        // stop condition
        if (best == -1 || bestVal < 0.15f)
        {
            touches[t].active = false;
            continue;
        }

        // cluster around peak
        float sx = 0, sy = 0, sw = 0;

        for (int j = 0; j < calibrationPoints; j++)
        {
            if (suppressed[j]) continue;

            float dx = cal[j].xPos - cal[best].xPos;
            float dy = cal[j].yPos - cal[best].yPos;

            float dist = sqrtf(dx*dx + dy*dy);

            if (dist < 0.08f) // clustering radius (tune!)
            {
                sx += activation[j] * cal[j].xPos;
                sy += activation[j] * cal[j].yPos;
                sw += activation[j];
                suppressed[j] = true;
            }
        }

        touches[t].x = sx / sw;
        touches[t].y = sy / sw;
        touches[t].confidence = bestVal;
        touches[t].active = true;
    }
}


PositionEstimate estimatePosition()
{
    const int numberOfNearestNeighbors = 4;

    Neighbor best[numberOfNearestNeighbors];

    for(int i=0;i<numberOfNearestNeighbors;i++)
    {
        best[i].d = 1e9;
        best[i].idx = -1;
    }

    for(int i=0;i<calibrationPoints;i++)
    {
        float d = distanceToPoint(i);

        for(int k=0;k<numberOfNearestNeighbors;k++)
        {
            if(d < best[k].d)
            {
                for(int s=numberOfNearestNeighbors-1;s>k;s--)
                    best[s] = best[s-1];

                best[k].d = d;
                best[k].idx = i;
                break;
            }
        }
    }

    float wx = 0;
    float wy = 0;
    float wsum = 0;

    for(int k=0;k<numberOfNearestNeighbors;k++)
    {
        int idx = best[k].idx;

        float w =
            1.0f /
            (best[k].d * best[k].d + 0.001f);

        wx += w * cal[idx].xPos;
        wy += w * cal[idx].yPos;

        wsum += w;
    }

    PositionEstimate p;

    p.x = wx / wsum;
    p.y = wy / wsum;
    p.confidence = 1.0f /(1.0f + best[0].d);

    return p;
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
float estimateNote(PositionEstimate pos)
{
   return pos.x / noteSpacing;
}

// =====================================================
// Y = TIMBRE (DO NOT AFFECT PITCH)
// =====================================================
float estimateTimbre(PositionEstimate pos)
{
    // spatial differences between sensors
    float dx = (filterX[0] - filterX[1]);
    float dy = (filterY[0] - filterY[1]);
    float dz = (filterZ[0] - filterZ[1]);


    // normalize position into -1..1
    float yMin = cal[0].yPos;
    float yMax = cal[0].yPos;

    for(int i=1;i<calibrationPoints;i++)
    {
        yMin = min(yMin, cal[i].yPos);
        yMax = max(yMax, cal[i].yPos);
    }

    float range = yMax - yMin;

    if (fabs(range) < 0.0001f)
        range = 1.0f;

    float normY = (pos.y - yMin) / range;

    normY = normY * 2.0f - 1.0f;

    // remove position leakage
    float asymmetry =
        dy +
        0.3f * dx +
        0.2f * dz;

    // key improvement: make it position-invariant
    float corrected =
        asymmetry - (normY * 0.5f);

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
  float norm = x;

  if (norm < 0) norm = 0;
  if (norm > 1) norm = 1;

  int bend = (int)(norm * 16383.0f);

  usbMIDI.sendPitchBend(bend, 1);
}

// =====================================================
// TOUCH
// =====================================================
void updateTouch(struct pos)
{
    if (pos.confidence < 0.3) {
        touchActive = false;
        return;
    }
    float p = estimatePressure() / pressureScale;

    if (p > TOUCH_ON && pos.confidence > 0.3) touchActive = true;
    if (p < TOUCH_OFF) touchActive = false;
}


void saveCalibrationPoint(int idx,
                          float xPos,
                          float yPos)
{
    cal[idx].xPos = xPos;
    cal[idx].yPos = yPos;
    cal[idx].position = (uint8_t)calState;

    Serial.println("Hold still...");
    delay(500);

    // --------------------------------
    // Let filters settle
    // --------------------------------

    const int numberOfSettlingSamples = 50;
    for (int i = 0; i < numberOfSettlingSamples; i++)
    {
        readSensors();
        delay(5);
    }

    // --------------------------------
    // Running sums
    // --------------------------------

    float sum[TOTAL_FEATURES] = {0};
    float sumSq[TOTAL_FEATURES] = {0};



    const int NumberOfSamples = 100;

    for (int sample = 0; sample < NumberOfSamples; sample++)
    {
        readSensors();

        FeatureVector f[4] =
        {
            getFeature0(),
            getFeature1(),
            getFeature2(),
            getFeature3()
        };

        int k = 0;

        for (int sensorIdx = 0; sensorIdx < NUM_SENSORS; sensorIdx++)
        {
            float values[3] =
            {
                f[sensorIdx].x,
                f[sensorIdx].y,
                f[sensorIdx].z
            };

            for (int axis = 0; axis < 3; axis++)
            {
                float v = values[axis];

                sum[k] += v;
                sumSq[k] += v * v;

                k++;
            }
        }

        delay(5);
    }

    // --------------------------------
    // Mean + Std Dev
    // --------------------------------

    float maxStdDev = 0.0f;

    for (int i = 0; i < TOTAL_FEATURES; i++)
    {
        float mean = sum[i] / NumberOfSamples;

        float variance =
            (sumSq[i] / NumberOfSamples) -
            (mean * mean);

        featureVariance[i] = variance;

        if (variance < 0.0f)
            variance = 0.0f;

        float stdDev = sqrt(variance);

        cal[idx].features[i] = mean;

        if (stdDev > maxStdDev)
            maxStdDev = stdDev;
    }

    Serial.print("Captured Step ");
    Serial.print(currentCalStep);
    Serial.print(" Position ");
    Serial.println((int)calState);

    Serial.print("Max StdDev = ");
    Serial.println(maxStdDev, 4);

    if (maxStdDev > 0.5f)
    {
        Serial.println("WARNING: Calibration point may be unstable");
    }
}



void runCalibration() {
    static bool lastButton = HIGH;
    bool button = digitalRead(CalibrationButton);

    if ((millis() - lastButtonTime > debounceMs) &&
        lastButton == HIGH && button == LOW)
    {
    lastButtonTime = millis();

    int idx = getCalibrationIndex();

    float yPos;

    if (calState == 0) yPos = 0.0f;
    else if (calState == 1) yPos = 0.25f;
    else if (calState == 2) yPos = 0.5f;
    else if (calState == 3) yPos = 0.75f;
    else if (calState == 4) yPos = 1.0f;

    saveCalibrationPoint(idx,currentCalStep * noteSpacing,yPos);

    advanceCalibration();
    }
    lastButton = button;
}


float getInstrumentX0()
{
    return filterX[0];
}

float getInstrumentY0()
{
    return filterY[0];
}

float getPressure0()
{
    return -filterZ[0];
}

float getInstrumentX1()
{
    return filterX[1];
}

float getInstrumentY1()
{
    return filterY[1];
}

float getPressure1()
{
    return -filterZ[1];
}

float getInstrumentX2()
{
    return filterX[2];
}

float getInstrumentY2()
{
    return filterY[2];
}

float getPressure2()
{
    return -filterZ[2];
}
float getInstrumentX3()
{
    return filterX[3];
}

float getInstrumentY3()
{
    return filterY[3];
}

float getPressure3()
{
    return -filterZ[3];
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
}

void printPosition(PositionEstimate pos)
{
    
  float n = estimateNote(pos);
  float y = estimateTimbre(pos);
  float p = estimatePressure() / pressureScale;

  Serial.print("POS | ");

  Serial.print("X(in):");
  Serial.print(pos.x, 3);

  Serial.print("Y(in):");
  Serial.print(pos.y, 3);

  Serial.print("Confidence::");
  Serial.print(pos.confidence, 3);

  Serial.print(" NOTE:");
  Serial.print(n, 3);

  Serial.print(" TIMBRE:");
  Serial.print(y, 3);

  Serial.print(" PRESS:");
  Serial.println(p, 3);
}

void printMidi(PositionEstimate pos)
{
  int note = getMidiNote();
  int amp = getAmplitude();
  float bend = estimateNote(pos);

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

void printDebug(PositionEstimate pos)
{
  static uint32_t lastPrint = 0;

    if (millis() - lastPrint < 1000)
        return;   // 10 Hz print rate

    lastPrint = millis();

    printPosition(pos);

}


void sendMIDI()
{
    for (int i = 0; i < MAX_TOUCHES; i++)
    {
        if (!tracks[i].active) continue;

        int note = 60 + (int)(tracks[i].x / noteSpacing);

        int velocity = 80;

        usbMIDI.sendNoteOn(note, velocity, tracks[i].id % 16);

        usbMIDI.sendPitchBend(tracks[i].y * 16383, tracks[i].id % 16);
    }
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
    initSensor(2, "S3");
    initSensor(3, "S4");

    pinMode(CalibrationButton, INPUT_PULLUP);

    resetCalibration();

    captureBaseline();

    if (!loadCalibrationFromEEPROM())
    {
    Serial.println("No saved calibration → starting fresh");
    }
    else
    {
    Serial.println("Using saved calibration");
    calibrationComplete = true;

    for (int i = 0; i < TOTAL_FEATURES; i++)
    {
        featureScale[i] = 1.0f; // fallback OR recompute if variance stored later
    }

    }

    Serial.println("READY");
}

// =====================================================
// LOOP
// =====================================================
// Always allow recalibration
bool recalibrate = true;

void loop()
{
    if (recalibrate)
    {
        Serial.println("Starting recalibration...");

        calibrationComplete = false;
        currentCalStep = 0;

        for (int i = 0; i < TOTAL_FEATURES; i++)
        {
            featureVariance[i] = 0;
            featureScale[i] = 1.0f;
        }


        delay(300);
    }

    // Calibration mode
    if (!calibrationComplete)
    {
        runCalibration();
        return;
    }

    // Normal operation
    readSensors();

    PositionEstimate pos = estimatePosition();

    updateTouch(pos);

    float note = estimateNote(pos);
    float timbre = estimateTimbre(pos);
    float amp = getAmplitude();

    int midiNote = getMidiNote();

    static unsigned long lastUpdate = 0;

    if (touchActive)
    {
    if (!noteOn)
    {
        sendMIDI();
        noteOn = true;
    }

    

    sendPitchBend(pos.x);
    sendVolume(getAmplitude());
    usbMIDI.sendControlChange(74, (int)(timbre * 127 + 64), 1);

    // CRITICAL: keep voice "alive"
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

    printDebug(pos);

    delay(3);
}






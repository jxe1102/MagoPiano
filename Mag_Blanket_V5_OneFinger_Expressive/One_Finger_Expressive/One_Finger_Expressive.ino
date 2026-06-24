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

TwoWire* bus[4] = {&Wire, &Wire1, &Wire2, &Wire2}; // Wire = pin 19/18, Wire1 = pin 17/16, Wire2 = pin 24/25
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
// GEOMETRY
// ----------------------------
const float SENSOR_X[NUM_SENSORS] = {1.55f, 1.76f,3.625f,3.85f};
const float SENSOR_Y[NUM_SENSORS] = {0.83f,2.356f,0.64f,2.67f};
const float noteSpacing = 0.701f;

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
            featureScale[i] = sqrt(featureVariance[i] + 1e-2f);
            featureScale[i] = max(featureScale[i], 0.15f);
        }
        Serial.println("Calibration complete :)");
    }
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

void buildVector(float *v)
{
    int k = 0;

    v[k++] = filterX[0];
    v[k++] = filterY[0];
    v[k++] = -filterZ[0];

    v[k++] = filterX[1];
    v[k++] = filterY[1];
    v[k++] = -filterZ[1];

    v[k++] = filterX[2];
    v[k++] = filterY[2];
    v[k++] = -filterZ[2];

    v[k++] = filterX[3];
    v[k++] = filterY[3];
    v[k++] = -filterZ[3];
}

float cosineSimilarity(float *a, float *b)
{
    float dot = 0;
    float na = 0;
    float nb = 0;

    for (int i = 0; i < TOTAL_FEATURES; i++)
    {
        dot += a[i] * b[i];
        na += a[i] * a[i];
        nb += b[i] * b[i];
    }

    if (na < 1e-6f || nb < 1e-6f)
        return 0;

    return dot / (sqrt(na) * sqrt(nb));
}


float distance2D(float x1, float y1, float x2, float y2)
{
    float dx = x1 - x2;
    float dy = y1 - y2;
    return sqrtf(dx*dx + dy*dy);
}

void normalizeVector(float *v)
{
    float norm = 0.0f;

    for (int i = 0; i < TOTAL_FEATURES; i++)
        norm += v[i] * v[i];

    norm = sqrtf(norm) + 1e-6f;

    for (int i = 0; i < TOTAL_FEATURES; i++)
        v[i] /= norm;
}

float likelihood2(int i)
{
    float current[TOTAL_FEATURES];

    buildVector(current);

    normalizeVector(current);

    float mag = 0;
    for (int i = 0; i < TOTAL_FEATURES; i++)
        mag += current[i] * current[i];

    mag = sqrtf(mag) + 1e-6f;

    for (int i = 0; i < TOTAL_FEATURES; i++)

    current[i] /= mag;

    float error = 0.0f;

    for (int k = 0; k < TOTAL_FEATURES; k++)
    {
        float d = current[k] - cal[i].features[k];
        error += d * d;
    }

    return expf(-error / 200.0f);
}

float errorToCalibration(int idx)
{
    float current[TOTAL_FEATURES];
    buildVector(current);

    normalizeVector(current);

    float error = 0;

    for (int k = 0; k < TOTAL_FEATURES; k++)
    {
        float d = current[k] - cal[idx].features[k];
        error += d * d;
    }

    return error;
}


const int MAX_TOUCHES = 4;

struct Track {
    bool active = false;
    float x = 0, y = 0;
    float vx = 0, vy = 0;
    int age = 0;
    int id = 0;

    int lastNote = -1;
};
Track tracks[MAX_TOUCHES];

struct Touch {
    float x, y;
    float confidence;
    bool active;
};

Touch touches[MAX_TOUCHES];

int nextID = 0;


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

            float d = distance2D(tracks[i].x, tracks[i].y,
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

float gaussian(float d, float sigma)
{
    return expf(-(d * d) / (2.0f * sigma * sigma));
}


// These are two gloabal buffers we will used to compute raw likelihood and the nsmooth it spacially
float activation[calibrationPoints];
float activationSmoothed[calibrationPoints];

void extractTouches()
{
    float bestError = 1e30;
    int bestErrorIdx = -1;

    for (int i = 0; i < calibrationPoints; i++)
    {
        float e = errorToCalibration(i);

        if (e < bestError)
        {
            bestError = e;
            bestErrorIdx = i;
        }
    }

    //Serial.print("Best calibration = ");
    //Serial.print(bestErrorIdx);

    //Serial.print(" error = ");
    //Serial.println(bestError, 2);
    // ------------------------------
    // Soft assignment weights
    // ------------------------------
    float weight[calibrationPoints];
    float sumW = 0.0f;

    // tune this (VERY important parameter)
    const float tau = 80.0f;

    // compute weights
    for (int i = 0; i < calibrationPoints; i++)
    {
        float e = errorToCalibration(i);
        weight[i] = expf(-e / tau);
        sumW += weight[i];
    }

    // avoid divide-by-zero
    if (sumW < 1e-6f)
        return;

    // ------------------------------
    // Continuous position estimate
    // ------------------------------
    float x = 0.0f;
    float y = 0.0f;
    float confidence = 0.0f;

    for (int i = 0; i < calibrationPoints; i++)
    {
        float w = weight[i] / sumW;

        x += w * cal[i].xPos;
        y += w * cal[i].yPos;

        confidence += w;
    }

    // ------------------------------
    // Output single touch first
    // ------------------------------
    touches[0].x = x;
    touches[0].y = y;
    touches[0].confidence = confidence;
    touches[0].active = (confidence > 0.2f);

    // clear others
    for (int i = 1; i < MAX_TOUCHES; i++)
    {
        touches[i].active = false;
        touches[i].confidence = 0;
    }

}

void extractTouches2()
{
    // -------------------------------------------------
    // STEP 1: Build raw activation field
    // -------------------------------------------------

    for (int i = 0; i < calibrationPoints; i++)
    {
        activation[i] = likelihood2(i);
    }


    float bestError = 1e30;
    int bestErrorIdx = -1;

    for (int i = 0; i < calibrationPoints; i++)
    {
        float e = errorToCalibration(i);

        if (e < bestError)
        {
            bestError = e;
            bestErrorIdx = i;
        }
    }

    Serial.print("Best calibration = ");
    Serial.print(bestErrorIdx);

    Serial.print(" error = ");
    Serial.println(bestError, 2);

    // -------------------------------------------------
    // STEP 2: Spatial Gaussian smoothing
    // -------------------------------------------------

    const float sigma = 0.10f;

    for (int i = 0; i < calibrationPoints; i++)
    {
        float sum = 0.0f;
        float wsum = 0.0f;

        for (int j = 0; j < calibrationPoints; j++)
        {
            float dx = cal[i].xPos - cal[j].xPos;
            float dy = cal[i].yPos - cal[j].yPos;

            float d = sqrtf(dx * dx + dy * dy);

            float w = gaussian(d, sigma);

            sum += activation[j] * w;
            wsum += w;
        }

        activationSmoothed[i] =
            (wsum > 0.0001f) ? (sum / wsum) : 0.0f;
    }

    int bestIdx = 0;
    float bestVal = activationSmoothed[0];

    for (int i = 1; i < calibrationPoints; i++)
    {
        if (activationSmoothed[i] > bestVal)
        {
            bestVal = activationSmoothed[i];
            bestIdx = i;
        }
    }

    //Serial.print("Best=");
    //Serial.print(bestIdx);

    //Serial.print(" Value=");
    //Serial.println(bestVal,4);

    // -------------------------------------------------
    // STEP 3: Clear old touch list
    // -------------------------------------------------

    for (int i = 0; i < MAX_TOUCHES; i++)
    {
        touches[i].active = false;
        touches[i].confidence = 0;
    }

    // -------------------------------------------------
    // STEP 4: Multi-peak extraction
    // -------------------------------------------------

    bool used[calibrationPoints] = {false};

    int found = 0;

    for (int iter = 0; iter < MAX_TOUCHES; iter++)
    {
        int best = -1;
        float bestVal = 0.0f;

        // ---------------------------------------------
        // Find strongest remaining peak
        // ---------------------------------------------

        for (int i = 0; i < calibrationPoints; i++)
        {
            if (used[i])
                continue;

            float v = activationSmoothed[i];

            if (v > bestVal)
            {
                bestVal = v;
                best = i;
            }
        }

        // ---------------------------------------------
        // Stop if nothing significant remains
        // ---------------------------------------------

        if (best == -1)
            break;

        if (bestVal < 0.5f)
            break;

        // ---------------------------------------------
        // Compute weighted centroid around peak
        // ---------------------------------------------

        float sx = 0.0f;
        float sy = 0.0f;
        float sw = 0.0f;

        const float clusterRadius = 0.12f;

        for (int i = 0; i < calibrationPoints; i++)
        {
            if (used[i])
                continue;

            float dx = cal[i].xPos - cal[best].xPos;
            float dy = cal[i].yPos - cal[best].yPos;

            float d = sqrtf(dx * dx + dy * dy);

            if (d < clusterRadius)
            {
                float w = activationSmoothed[i];

                sx += w * cal[i].xPos;
                sy += w * cal[i].yPos;
                sw += w;

                used[i] = true;
            }
        }

        if (sw < 0.0001f)
            continue;

        // ---------------------------------------------
        // Save touch
        // ---------------------------------------------

        touches[iter].x = sx / sw;
        touches[iter].y = sy / sw;
        touches[iter].confidence = bestVal;
        touches[iter].active = true;

        found++;
    }

    // -------------------------------------------------
    // Optional debug
    // -------------------------------------------------

    static uint32_t lastPrint = 0;

    if (millis() - lastPrint > 500)
    {
        lastPrint = millis();

        Serial.print("Peaks found: ");
        Serial.println(found);
    }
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
// PRESSURE (VOLUME)
// =====================================================
float estimatePressure()
{
  return energy(0) + energy(1);
}

void saveCalibrationPoint(int idx,
                          float xPos,
                          float yPos)
{
    cal[idx].xPos = xPos;
    cal[idx].yPos = yPos;
    cal[idx].position = (uint8_t)calState;

    Serial.println("Hold still...");
    delay(100);

    // --------------------------------
    // Let filters settle
    // --------------------------------

    const int numberOfSettlingSamples = 50;
    for (int i = 0; i < numberOfSettlingSamples; i++)
    {
        readSensors();
        delay(1);
    }

    // --------------------------------
    // Running sums
    // --------------------------------

    float sum[TOTAL_FEATURES] = {0};
    float sumSq[TOTAL_FEATURES] = {0};



    const int NumberOfSamples = 30;

    for (int sample = 0; sample < NumberOfSamples; sample++)
    {
        readSensors();

        float sensorValues[NUM_SENSORS][3] =
        {
            { filterX[0], filterY[0], -filterZ[0] },
            { filterX[1], filterY[1], -filterZ[1] },
            { filterX[2], filterY[2], -filterZ[2] },
            { filterX[3], filterY[3], -filterZ[3] }
        };

        int k = 0;

        for (int sensorIdx = 0; sensorIdx < NUM_SENSORS; sensorIdx++)
        {
            for (int axis = 0; axis < 3; axis++)
            {
                float v = sensorValues[sensorIdx][axis];

                sum[k] += v;
                sumSq[k] += v * v;

                k++;
            }
        }

        delay(1);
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

    // --------------------------------
    // FEATURE NORMALIZATION (IMPORTANT)
    // --------------------------------
    float norm = 0.0f;

    for (int i = 0; i < TOTAL_FEATURES; i++)
    {
        norm += cal[idx].features[i] * cal[idx].features[i];
    }

    norm = sqrtf(norm) + 1e-6f;

    for (int i = 0; i < TOTAL_FEATURES; i++)
    {
        cal[idx].features[i] /= norm;
    }

    Serial.print("Captured Step ");
    Serial.print(currentCalStep);
    Serial.print(" Position ");
    Serial.println((int)calState);

    Serial.print("Max StdDev = ");
    Serial.println(maxStdDev, 4);

    if (maxStdDev > 2.0f)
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

void sendMIDI()
{
    for (int i = 0; i < MAX_TOUCHES; i++)
    {
        if (!tracks[i].active) continue;

        int note = 60 + (int)(tracks[i].x / noteSpacing);
        int velocity = 80;

        if (tracks[i].lastNote != note)
        {
            if (tracks[i].lastNote != -1)
                usbMIDI.sendNoteOff(tracks[i].lastNote, 0, tracks[i].id % 16);

            usbMIDI.sendNoteOn(note, velocity, tracks[i].id % 16);
            tracks[i].lastNote = note;
        }

        usbMIDI.sendPitchBend(tracks[i].y * 16383, tracks[i].id % 16);
    }
}


void printTouches()
{
    static uint32_t lastPrint = 0;

    if (millis() - lastPrint < 100)
        return;

    lastPrint = millis();

    Serial.print("TOUCHES ");

    for (int i = 0; i < MAX_TOUCHES; i++)
    {
        if (!touches[i].active)
            continue;

        Serial.print("[");
        Serial.print(i);

        Serial.print(" X=");
        Serial.print(touches[i].x, 3);

        Serial.print(" Y=");
        Serial.print(touches[i].y, 3);

        Serial.print(" C=");
        Serial.print(touches[i].confidence, 3);

        Serial.print("] ");
    }

    Serial.println();
}

void printTracks()
{
    static uint32_t lastPrint = 0;

    if (millis() - lastPrint < 100)
        return;

    lastPrint = millis();

    Serial.print("TRACKS ");

    for (int i = 0; i < MAX_TOUCHES; i++)
    {
        if (!tracks[i].active)
            continue;

        Serial.print("[");
        Serial.print(tracks[i].id);

        Serial.print(" X=");
        Serial.print(tracks[i].x, 3);

        Serial.print(" Y=");
        Serial.print(tracks[i].y, 3);

        Serial.print("] ");
    }

    Serial.println();
}

void printRawSensors()
{
    static bool lastButton = HIGH;
    bool button = digitalRead(CalibrationButton);

    if ((millis() - lastButtonTime > debounceMs) &&
        lastButton == HIGH && button == LOW)
    {
        lastButtonTime = millis();

        for (int i = 0; i < NUM_SENSORS; i++)
        {
        Serial.print("S");
        Serial.print(i);
        Serial.print(" RAW: ");
        Serial.print(filterX[i]); Serial.print(",");
        Serial.print(filterY[i]); Serial.print(",");
        Serial.println(filterZ[i]);
        }
    }
    lastButton = button;       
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
    Serial.println("CAL0");

    for (int k = 0; k < TOTAL_FEATURES; k++)
    {
        Serial.print(cal[0].features[k],1);
        Serial.print(" ");
    }

    Serial.println();
}

// =====================================================
// LOOP
// =====================================================
// Always allow recalibration
bool recalibrate = false;

void loop()
{
    if (recalibrate)
    {
        calibrationComplete = false;
        currentCalStep = 0;

        recalibrate = false;

        delay(300);

    }

    if (!calibrationComplete)
    {
        runCalibration();
        return;
    }

    readSensors();

    extractTouches();   // STEP 1
    updateTracks();     // STEP 2
    printRawSensors();
    //printTouches();
    //printTracks();
    //sendMIDI();         // STEP 3
    delay(3);
}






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

float globalMean = 0;
float globalMax = 0;

float E_filtered = 0.0f;
int touchHoldCounter = 0;

#define MAX_PEAK_MEMORY 4
float lastPeakX[MAX_PEAK_MEMORY];
float lastPeakY[MAX_PEAK_MEMORY];


// ----------------------------
// BASELINE Readying Array Setup (No pressing)
// ----------------------------
float baseline[NUM_SENSORS][FEATURES_PER_SENSOR];
float baselineDrift[NUM_SENSORS][3] = {0};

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
    bool idle = (E_filtered < 9.0f);  // tune slightly above your noise floor
    for (int i = 0; i < NUM_SENSORS; i++)
    {
        float x, y, z;
        sensor[i].readData(&x, &y, &z);

        float dx = x - baseline[i][0];
        float dy = y - baseline[i][1];
        float dz = z - baseline[i][2];

        // adaptive baseline tracking (ONLY when idle)
        if (idle)
        {
            baseline[i][0] = 0.999f * baseline[i][0] + 0.001f * x;
            baseline[i][1] = 0.999f * baseline[i][1] + 0.001f * y;
            baseline[i][2] = 0.999f * baseline[i][2] + 0.001f * z;
        }

        filterX[i] = (1 - SMOOTHING_XY) * filterX[i] + SMOOTHING_XY * dx;
        filterY[i] = (1 - SMOOTHING_XY) * filterY[i] + SMOOTHING_XY * dy;
        filterZ[i] = (1 - SMOOTHING_Z) * filterZ[i] + SMOOTHING_Z * dz;
    }
}

// =====================================================
// Distance Estimation
// =====================================================

void buildVector(float *v)
{
    int k = 0;
    for (int i = 0; i < NUM_SENSORS; i++)
    {
        v[k++] = filterX[i];
        v[k++] = filterY[i];
        v[k++] = -filterZ[i];
    }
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


const int MaxTouches = 2;



// This contains all the information for each touch and tracks it
struct Track
{
    bool active;

    int id;

    float posX;
    float posY;

    float velX;
    float velY;

    float pressure;

    int age;
    int missedFrames;

    int midiChannel;
    int currentNote;
};

Track tracks[MaxTouches];

// This is an observation of what the detector knows this frame only
struct Touch {
    bool active;

    float x;
    float y;

    float confidence;

    float pressure; // estimated pressure
    float strength; // total field strength around peak
    
    int peakIdex; // useful for debugging
    
};
Touch touches[MaxTouches];


struct Match {
    int track;
    int touch;
    float cost;
};

struct Peak 
{
    int calibrationIndex;
    float weight;
};

Peak peaks[MaxTouches];
int peakCount = 0;

float gaussian(float d, float sigma)
{
    return expf(-(d * d) / (2.0f * sigma * sigma));
}


// These are two gloabal buffers we will used to compute raw likelihood and the nsmooth it spacially
float activation[calibrationPoints];
float activationSmoothed[calibrationPoints];

// This weight will be used to determine how close a given press is to a calibrtation point
float weight[calibrationPoints];


float likelihood(int idx)
{
    float current[TOTAL_FEATURES];

    buildVector(current);
    normalizeVector(current);

    float dot = 0;

    for(int k=0;k<TOTAL_FEATURES;k++)
        dot += current[k]*cal[idx].features[k];

    return dot;
}


// This fuction will compair current sensor data to the calibration points to determine how likely the
// finger is at each point
void computeLikelihoods()
{
    for (int i=0; i <calibrationPoints;i++)
    {
        activation[i] = likelihood(i);
        // Raise the likelihood computation to the 4th power so only closer values are kept
        weight[i] = powf(max(0.0f, activation[i]),4);
    }
    estimateTouchFromWeightedCentroid();
}

float evalField(float x, float y)
{
    float sum = 0.0f;

    for (int i = 0; i < calibrationPoints; i++)
    {
        float dx = x - cal[i].xPos;
        float dy = y - cal[i].yPos;

        float d2 = dx*dx + dy*dy;

        float spatial = expf(-d2 / 0.02f); // spatial kernel

        float featureSim = likelihood(i); // your existing sensor match

        sum += spatial * featureSim;
    }

    return sum;
}

void estimateTouchFromWeightedCentroid()
{
    peakCount = 0;

    // ---------------------------------------------------------
    // Find strongest calibration point
    // ---------------------------------------------------------
    int bestIdx = -1;
    float bestWeight = 0.0f;

    for (int i = 0; i < calibrationPoints; i++)
    {
        if (weight[i] > bestWeight)
        {
            bestWeight = weight[i];
            bestIdx = i;
        }
    }

    // No touch
    if (bestIdx < 0 || bestWeight < 0.2f)
    {
        for (int i = 0; i < MaxTouches; i++)
            touches[i].active = false;

        return;
    }

    // ---------------------------------------------------------
    // Weighted centroid around strongest point
    // ---------------------------------------------------------

    float totalWeight = 0.0f;
    float estimatedX = 0.0f;
    float estimatedY = 0.0f;

    int peakKey = bestIdx / calibrationPointsPerStep;
    int peakRow = bestIdx % calibrationPointsPerStep;

    const int neighborhood = 1;

    for (int i = 0; i < calibrationPoints; i++)
    {
        int key = i / calibrationPointsPerStep;
        int row = i % calibrationPointsPerStep;

        if (abs(key - peakKey) > neighborhood)
            continue;

        if (abs(row - peakRow) > neighborhood)
            continue;

        totalWeight += weight[i];
        estimatedX += weight[i] * cal[i].xPos;
        estimatedY += weight[i] * cal[i].yPos;
    }

    if (totalWeight > 0.0f)
    {
        estimatedX /= totalWeight;
        estimatedY /= totalWeight;
    }

    touches[0].x = estimatedX;
    touches[0].y = estimatedY;
    touches[0].confidence = bestWeight;
    touches[0].active = true;

    for (int i = 1; i < MaxTouches; i++)
        touches[i].active = false;

    Serial.print("Touch X=");
    Serial.print(estimatedX);
    Serial.print(" Y=");
    Serial.print(estimatedY);
    Serial.print(" W=");
    Serial.println(bestWeight);
}

void panicAllNotes()
{
    for (int i = 0; i < 16; i++)
    {
        usbMIDI.sendControlChange(123, 0, i); // ALL NOTES OFF
        usbMIDI.sendControlChange(120, 0, i); // ALL SOUND OFF
    }
}

// // =====================================================
// // Global FIELD ENERGY
// // =====================================================
float energy(int i)
{
  return sqrt(
    filterX[i] * filterX[i] +
    filterY[i] * filterY[i] +
    filterZ[i] * filterZ[i]
  );
}

float computeGlobalEnergy()
{
    float e = 0;

    for (int i = 0; i < NUM_SENSORS; i++)
    {
        e += energy(i);
    }

    return e;
}

// =====================================================
// PRESSURE (VOLUME)
// =====================================================
float estimatePressure()
{
  return energy(0) + energy(1) + energy(2) + energy(3);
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

        float sensorValues[NUM_SENSORS][3];
        for (int i = 0; i < NUM_SENSORS; i++)
        {
            sensorValues[i][0] = filterX[i];
            sensorValues[i][1] = filterY[i];
            sensorValues[i][2] = -filterZ[i];
        }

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

        if (variance < 0.0f)
            variance = 0.0f;

        featureVariance[i] = variance;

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

struct Voice {
    bool active = false;
    int lastNote = -1;
    int channel = 0;
};

Voice voices[MaxTouches];

void sendMIDI()
{
    float pressureTotal = estimatePressure();

    static float pMin = 0;
    static float pMax = 1;

    pMin = 0.99f * pMin + 0.01f * pressureTotal;
    pMax = 0.99f * pMax + 0.01f * pressureTotal;

    float normTotal = (pressureTotal - pMin) / (pMax - pMin + 1e-6f);
    normTotal = constrain(normTotal, 0.0f, 1.0f);

    int expression = normTotal * 127;

    for (int i = 0; i < MaxTouches; i++)
    {
        if (!tracks[i].active)
        {
            if (voices[i].active && voices[i].lastNote != -1)
            {
                usbMIDI.sendNoteOff(voices[i].lastNote, 0, voices[i].channel);
                voices[i].active = false;
                voices[i].lastNote = -1;
            }
            continue;
        }

        float x = tracks[i].posX;
        float y = tracks[i].posY;

        int channel = (tracks[i].id % 16);

        const float semitoneRange = numberOfNotes;
        float semitoneOffset = (x - 0.5f) * semitoneRange;\

        int baseNote = voices[i].lastNote;
        if (!voices[i].active || baseNote < 0)
        {
            baseNote = 60;
            usbMIDI.sendNoteOn(baseNote, 90, channel);
            voices[i].active = true;
            voices[i].lastNote = baseNote;
            voices[i].channel = channel;
        }

        float bendNorm = (semitoneOffset / (semitoneRange / 2.0f));
        bendNorm = constrain(bendNorm, -1.0f,1.0f);
        int bendValue = (int)(8192 + bendNorm * 8192.0f);

        static float ySmooth[MaxTouches] = {0};
        ySmooth[i] = 0.8f * ySmooth[i] + 0.2f * y;
        int timbre = constrain((int)(ySmooth[i] * 127.0f), 0, 127);

        usbMIDI.sendControlChange(11, expression, channel);
        usbMIDI.sendControlChange(74, timbre, channel);
        usbMIDI.sendPitchBend(bendValue, channel);
    }
}


void printTouches()
{
    static uint32_t lastPrint = 0;

    if (millis() - lastPrint < 100)
        return;

    lastPrint = millis();

    Serial.print("TOUCHES ");

    for (int i = 0; i < MaxTouches; i++)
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

    for (int i = 0; i < MaxTouches; i++)
    {
        if (!tracks[i].active)
            continue;

        Serial.print("[");
        Serial.print(tracks[i].id);

        Serial.print(" X=");
        Serial.print(tracks[i].posX, 3);

        Serial.print(" Y=");
        Serial.print(tracks[i].posY, 3);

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

void printDetectedTouches()
{
    static bool lastButton = HIGH;
    bool button = digitalRead(CalibrationButton);

    if ((millis() - lastButtonTime > debounceMs) &&
        lastButton == HIGH && button == LOW)
    {
        lastButtonTime = millis();

        for (int i = 0; i < MaxTouches; i++)
        {
            if (!touches[i].active)
                continue;

            Serial.print(i);
            Serial.print(" X=");
            Serial.print(touches[i].x, 3);

            Serial.print(" Y=");
            Serial.print(touches[i].y, 3);

            Serial.print(" C=");
            Serial.println(touches[i].confidence, 3);
        }
    }
    lastButton = button;       
}

void printLikelihoods()
{
    static bool lastButton = HIGH;
    bool button = digitalRead(CalibrationButton);

    if ((millis() - lastButtonTime > debounceMs) &&
        lastButton == HIGH && button == LOW)
    {
        lastButtonTime = millis();

        for (int note = 0; note < numberOfNotes; note++)
        {
            Serial.print("Key ");
            Serial.print(note + 1);
            Serial.print("activation: ");

            for (int pos = 0; pos < calibrationPointsPerStep; pos++)
            {
                int idx = note * calibrationPointsPerStep + pos;

                Serial.print(activation[idx], 3);
                Serial.print(" ");
            }
            Serial.println();

            Serial.print("Key ");
            Serial.print(note + 1);
            Serial.print("weight: ");

            for (int pos = 0; pos < calibrationPointsPerStep; pos++)
            {
                int idx = note * calibrationPointsPerStep + pos;

                Serial.print(weight[idx], 3);
                Serial.print(" ");
            }

            Serial.println();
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

    float E = computeGlobalEnergy();
    // exponential smoothing (FAST FIX)
    E_filtered = 0.9f * E_filtered + 0.1f * E;

    // Serial.print("E:");
    // Serial.print(E);
    // Serial.print(" EF:");
    // Serial.println(E_filtered);

    bool isActiveFrame = (E_filtered > 12.0f);

    if (!isActiveFrame)
    {
        for (int i = 0; i < MaxTouches; i++)
            touches[i].active = false;
        return; // or skip extract + MIDI
    }

    computeLikelihoods();
    //extractTouches3();   // STEP 1
    //updateTracks();     // STEP 2
    //printRawSensors();
    //printTouches();
    //printTracks();
    //sendMIDI();         // STEP 3

    
    printLikelihoods();

    delay(3);
}






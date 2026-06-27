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


const int MaxTouches = 1;

// This contains all the information for each touch and tracks it
struct Track {
    bool active = false;
    float posX = 0, posY = 0;
    float velocityX = 0, velocityY = 0;
    int age = 0;
    int id = 0;

    int lastNote = -1;
};
Track tracks[MaxTouches];

struct Touch {
    float x, y;
    float confidence;
    bool active;
};

Touch touches[MaxTouches];

int nextID = 0;


void updateTracks()
{
    bool usedTouch[MaxTouches] = {false};

    for (int i = 0; i < MaxTouches; i++)
    {
        if (!tracks[i].active) continue;

        float bestD = 1e9;
        int bestT = -1;

        for (int t = 0; t < MaxTouches; t++)
        {
            if (usedTouch[t]) continue;
            if (!touches[t].active) continue;

            float d = distance2D(tracks[i].posX, tracks[i].posY,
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
            tracks[i].posX = 0.7f * tracks[i].posX + 0.3f * touches[bestT].x;
            tracks[i].posY = 0.7f * tracks[i].posY + 0.3f * touches[bestT].y;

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
    for (int t = 0; t < MaxTouches; t++)
    {
        if (!touches[t].active || usedTouch[t]) continue;

        // find free track slot
        for (int i = 0; i < MaxTouches; i++)
        {
            if (!tracks[i].active)
            {
                tracks[i].active = true;
                tracks[i].posX = touches[t].x;
                tracks[i].posY = touches[t].y;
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

// This weight will be used to determine how close a given press is to a calibrtation point
float weight[calibrationPoints];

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

void findPeak(float &x, float &y)
{
    float step = 0.03f;

    for (int iter = 0; iter < 8; iter++)
    {
        float cx = evalField(x, y);

        float fx = evalField(x + step, y) - cx;
        float fy = evalField(x, y + step) - cx;

        x += 0.5f * fx;
        y += 0.5f * fy;
    }
    bool duplicate = false;
    for (int i = 0; i < MAX_PEAK_MEMORY; i++)
    {
        float dx = x - lastPeakX[i];
        float dy = y - lastPeakY[i];

        if (dx*dx + dy*dy < 0.0025f)
            duplicate = true;
    }
    lastPeakX[0] = x;
    lastPeakY[0] = y;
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


void estimateTouchFromWeightedCentroid()
{
    float maxKeyWeight = 0;
    int maxKey = -1;
    for (int key = 0; key < numberOfNotes; key++)
    {
        float keyWeight = 0;
        for (int pos = 0; pos < calibrationPointsPerStep; pos++)
        {
            keyWeight += weight[0];
        }
        if (keyWeight > maxKeyWeight)
            maxKeyWeight = keyWeight;
            maxKey = key;
    }

    // Get the calibration point that has the max weight and record that maximum weight
    float maxWeight = 0;
    int maxCalPoint = -1;
    for (int i=0; i<calibrationPoints;i++)
    {
        if (weight[i]> maxWeight)
        {
            maxWeight = weight[i];  
            maxCalPoint = i;
        }
    }

    // Get the total weight of the system by adding up all "weight" per calibration point
    float totalWeight = 0.0f;
    // Estimate X and Y from calibration points
    float estimatedX = 0.0f;
    float estimatedY = 0.0f;

    // Get the current column (key) and row (calibration step deliniation) for the current max weight key
    int key = maxCalPoint / calibrationPointsPerStep;
    int row = maxCalPoint % calibrationPointsPerStep;

    // Define a threshold that only includes the calibration points that are at least above an x percent
    // limit of the highest weight
    float threshold = maxWeight * 0.5f;


    // Define how many calibration points away from the peak calibration that will be included
    int nearbyMaxDistance = 1;

    for (int i=0; i < calibrationPoints; i++)
    {
        int otherKey = i/calibrationPointsPerStep;
        int otherRow = i % calibrationPointsPerStep;

        // Only count the calibration point as nearby if it is within nearbyMaxDistance
        bool nearby = 
            abs(otherKey - key) <= nearbyMaxDistance &&
            abs(otherRow - row) <= nearbyMaxDistance;
    
        bool strongEnough = 
            weight[i] >= threshold;

        if (nearby && strongEnough)
        {
            totalWeight += weight[i];

            estimatedX += weight[i]*cal[i].xPos;
            estimatedY += weight[i]*cal[i].yPos;
        }
    }

    // If the total weight isn't zero come up with a final estimateX and estimateY point
    if (totalWeight > 0)
    {
        estimatedX = estimatedX/totalWeight;
        estimatedY = estimatedY/totalWeight;

        Serial.print("Estimated X: ");
        Serial.println(estimatedX);
        Serial.print("Estimated Y: ");
        Serial.println(estimatedY);
    }
        
    touches[0].confidence = maxWeight;
    touches[0].x = estimatedX;
    touches[0].y = estimatedY;
    touches[0].active = (totalWeight > 0.0f);
}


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


void extractTouches3()
{
    struct Peak {
        float x, y;
        float value;
    };

    Peak peaks[MaxTouches];
    int found = 0;

    float x = 0.5f;
    float y = 0.5f;

    findPeak(x, y);

    peaks[found++] = {x, y, evalField(x, y)};

    if (computeGlobalEnergy() > 25.0f && found < MaxTouches)
    {
        float x2 = 0.25f, y2 = 0.75f;
        findPeak(x2, y2);

        peaks[found++] = {x2, y2, evalField(x2, y2)};
    }

    // reset touches
    for (int i = 0; i < MaxTouches; i++)
        touches[i].active = false;

    // commit
    for (int i = 0; i < found; i++)
    {
        touches[i].x = peaks[i].x;
        touches[i].y = peaks[i].y;
        touches[i].confidence = peaks[i].value;
        touches[i].active = true;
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
// Global FIELD ENERGY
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

struct Voice {
    bool active = false;
    int lastNote = -1;
    int channel = 0;
};

Voice voices[MaxTouches];

void sendMIDI()
{
    float pressure = estimatePressure();
    bool stillActive[MaxTouches] = {false};

    static float pMin = 0;
    static float pMax = 1;

    pMin = 0.99f * pMin + 0.01f * pressure;
    pMax = 0.99f * pMax + 0.01f * pressure;

    float norm = (pressure - pMin) / (pMax - pMin + 1e-6f);
    norm = constrain(norm, 0.0f, 1.0f);

    int expression = norm * 127;

    for (int i = 0; i < MaxTouches; i++)
    {
        if (!tracks[i].active)
        {
            stillActive[i] = tracks[i].active;
            // voice cleanup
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

        Serial.print("Estimated X Pos: ");
        Serial.println(x);

        int channel = (tracks[i].id % 16);

        float noteFloat = 60.0f + x * 24.0f;
        int baseNote = (int)noteFloat;

        float bendFrac = noteFloat - baseNote;
        int bend = (int)(8192 + bendFrac * 4096.0f);

        static float ySmooth[MaxTouches] = {0};
        ySmooth[i] = 0.9f * ySmooth[i] + 0.1f * y;

        int timbre = constrain((int)(ySmooth[i] * 127.0f), 0, 127);

        // NOTE HANDLING PER VOICE
        if (!voices[i].active)
        {
            Serial.print("Sending Note: ");
            Serial.println(baseNote);
            usbMIDI.sendNoteOn(baseNote, 90, channel);
            voices[i].active = true;
            voices[i].lastNote = baseNote;
            voices[i].channel = channel;
        }
        

        else if (abs(noteFloat - voices[i].lastNote) > noteSpacing)
        {
            usbMIDI.sendNoteOff(voices[i].lastNote, 0, channel);
            usbMIDI.sendNoteOn(baseNote, 90, channel);
            voices[i].lastNote = baseNote;
        }

        usbMIDI.sendControlChange(11, expression, channel);
        usbMIDI.sendControlChange(74, timbre, channel);
        usbMIDI.sendPitchBend(bend, channel);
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






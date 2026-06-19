#include "Wire.h"
#include "Adafruit_MLX90393.h"
#include <math.h>

// =====================================================
// 4x MLX90393 CONTINUOUS POSITION TRACKING EXPERIMENT
//
// Goal:
// - Capture a magnetic baseline at startup
// - Continuously read all sensors
// - Measure how much each sensor changes from baseline
// - Estimate where a finger is pressing
//
// Sensor spacing:
// S1 = 0.000"
// S2 = 1.776"
// S3 = 3.552"
// S4 = 5.328"
//
// Position estimate is currently a weighted centroid.
// This is only a first approximation.
// =====================================================



// =====================================================
// SENSOR OBJECTS
// =====================================================

Adafruit_MLX90393 sensor[4];



// =====================================================
// SENSOR LOCATIONS (inches)
//
// These are the physical X positions of the sensors.
// Change these if your spacing changes.
// =====================================================

float sensorPos[4] =
{
  1.192,
  2.968,
  4.744,
  6.520
};



// =====================================================
// I2C BUS ASSIGNMENTS
//
// Sensor 1 -> Wire  (pins 18/19)
// Sensor 2 -> Wire1 (pins 17/16)
// Sensor 3 -> Wire2 (pins 25/24)
// Sensor 4 -> Wire2 (pins 25/24)
//
// Sensor 4 has A0 tied HIGH,
// therefore address 0x19
// =====================================================

TwoWire* bus[4] =
{
  &Wire,
  &Wire1,
  &Wire2,
  &Wire2
};

uint8_t addr[4] =
{
  0x18,
  0x18,
  0x18,
  0x19
};



// =====================================================
// LED
// =====================================================

const int ledPin = 3;



// =====================================================
// STORAGE
// =====================================================

// Raw XYZ readings

const float TOUCH_THRESHOLD = 4.0;

float mag[4][3];

// Startup baseline

float baseline[4][3];

// Delta magnitude from baseline

float deltaMag[4];



// =====================================================
// SENSOR INITIALIZATION
// =====================================================

void initSensor(int i, const char* name)
{
  if (!sensor[i].begin_I2C(addr[i], bus[i]))
  {
    Serial.print(name);
    Serial.println(" NOT FOUND");

    while (1)
      delay(10);
  }

  sensor[i].setGain(MLX90393_GAIN_1X);

  sensor[i].setResolution(
    MLX90393_X,
    MLX90393_RES_17
  );

  sensor[i].setResolution(
    MLX90393_Y,
    MLX90393_RES_17
  );

  sensor[i].setResolution(
    MLX90393_Z,
    MLX90393_RES_16
  );

  sensor[i].setOversampling(
    MLX90393_OSR_3
  );

  sensor[i].setFilter(
    MLX90393_FILTER_5
  );

  Serial.print(name);
  Serial.println(" READY");
}



// =====================================================
// CAPTURE BASELINE
//
// Average 50 samples from each sensor
// while nobody is touching the surface.
// =====================================================

void captureBaseline()
{
  Serial.println();
  Serial.println("================================");
  Serial.println("CAPTURING BASELINE");
  Serial.println("DO NOT TOUCH SURFACE");
  Serial.println("================================");

  delay(2000);

  for (int s = 0; s < 4; s++)
  {
    float sumX = 0;
    float sumY = 0;
    float sumZ = 0;

    for (int i = 0; i < 50; i++)
    {
      float x, y, z;

      sensor[s].readData(&x, &y, &z);

      sumX += x;
      sumY += y;
      sumZ += z;

      delay(5);
    }

    baseline[s][0] = sumX / 50.0;
    baseline[s][1] = sumY / 50.0;
    baseline[s][2] = sumZ / 50.0;
  }

  Serial.println();
  Serial.println("BASELINE COMPLETE");

  for (int s = 0; s < 4; s++)
  {
    Serial.print("S");
    Serial.print(s + 1);

    Serial.print(" X:");
    Serial.print(baseline[s][0]);

    Serial.print(" Y:");
    Serial.print(baseline[s][1]);

    Serial.print(" Z:");
    Serial.println(baseline[s][2]);
  }
}



// =====================================================
// READ ALL SENSORS
//
// Stores:
// mag[][]
//
// Computes:
//
// deltaMag[]
//
// which is the total vector change from
// baseline.
//
// deltaMag acts like signal strength.
// =====================================================

void readSensors()
{
  for (int s = 0; s < 4; s++)
  {
    sensor[s].readData(
      &mag[s][0],
      &mag[s][1],
      &mag[s][2]
    );

    float dx =
      mag[s][0] - baseline[s][0];

    float dy =
      mag[s][1] - baseline[s][1];

    float dz =
      mag[s][2] - baseline[s][2];

    deltaMag[s] =
      sqrt(
        dx * dx +
        dy * dy +
        dz * dz
      );

    if(deltaMag[s] < TOUCH_THRESHOLD)
    {
      deltaMag[s] = 0;
    }

  }
}



// =====================================================
// ESTIMATE POSITION
//
// Uses weighted average of sensor signals.
//
// Example:
//
// S1=0
// S2=10
// S3=40
// S4=10
//
// Returns a position near S3.
//
// Units are inches.
// =====================================================

float estimatePosition()
{
  float weightedSum = 0;
  float totalSignal = 0;

  for (int i = 0; i < 4; i++)
  {
    weightedSum +=
      sensorPos[i] *
      deltaMag[i];

    totalSignal +=
      deltaMag[i];
  }

  // Noise threshold

  if (totalSignal < 5.0)
    return -1;

  return weightedSum / totalSignal;
}



// =====================================================
// SETUP
// =====================================================

void setup()
{
  Serial.begin(115200);

  while (!Serial)
    delay(10);

  pinMode(ledPin, OUTPUT);

  initSensor(0, "Sensor 1");
  initSensor(1, "Sensor 2");
  initSensor(2, "Sensor 3");
  initSensor(3, "Sensor 4");

  captureBaseline();

  Serial.println();
  Serial.println("TRACKING STARTED");
}



// =====================================================
// LOOP
//
// Continuously:
//
// 1. Read sensors
// 2. Compute magnetic disturbance
// 3. Estimate finger position
// 4. Print results
// =====================================================

void loop()
{
  readSensors();

  float pos = estimatePosition();

  Serial.print("Signal: ");

  for (int i = 0; i < 4; i++)
  {
    Serial.print(deltaMag[i], 1);
    Serial.print("\t");
  }

  Serial.print("  Position: ");

  if (pos < 0)
  {
    Serial.println("None");
    digitalWrite(ledPin, LOW);
  }
  else
  {
    Serial.print(pos, 3);
    Serial.println(" in");

    digitalWrite(ledPin, HIGH);
  }

  // ~50 Hz update rate
  delay(20);
}

#include <Wire.h>
#include <math.h>

#define TCA9548A_ADDR 0x70
#define AS5600_ADDR   0x36
#define RAW_ANGLE_REG 0x0C

// Notch filter settings
#define NOTCH_Q 5.0
#define MIN_FREQ 0.1

// Speed estimation smoothing
#define SPEED_ALPHA 0.1

// Moving average settings
#define MA_SAMPLES 10

// Previous measurements
float previousAngle1 = 0;
float previousAngle2 = 0;

unsigned long previousTime = 0;

// Estimated rotational speed
float estimatedSpeed1 = 0;
float estimatedSpeed2 = 0;

// Reconstructed angles
float reconstructedAngle1 = 0;
float reconstructedAngle2 = 0;

// Moving average buffers
float maBuffer1[MA_SAMPLES] = {0};
float maBuffer2[MA_SAMPLES] = {0};

int maIndex = 0;
int maCount = 0;


// Notch filter
struct NotchFilter {
  float x1 = 0;
  float x2 = 0;
  float y1 = 0;
  float y2 = 0;

  float process(float input, float frequency, float fs) {

    if (frequency < MIN_FREQ || frequency >= 0.45 * fs) {
      x1 = x2 = input;
      y1 = y2 = input;
      return input;
    }

    float omega = 2.0 * PI * frequency / fs;
    float cosOmega = cos(omega);

    float r = exp(-PI * frequency / (NOTCH_Q * fs));

    float a1 = -2.0 * r * cosOmega;
    float a2 = r * r;

    float gain = (1.0 + a1 + a2) /
                 (2.0 - 2.0 * cosOmega);

    float b0 = gain;
    float b1 = -2.0 * cosOmega * gain;
    float b2 = gain;

    float output =
        b0 * input
      + b1 * x1
      + b2 * x2
      - a1 * y1
      - a2 * y2;

    x2 = x1;
    x1 = input;

    y2 = y1;
    y1 = output;

    return output;
  }
};


// Independent notch filters
NotchFilter notch1;
NotchFilter notch2;


// Select multiplexer channel
void selectChannel(uint8_t channel) {
  Wire.beginTransmission(TCA9548A_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}


// Read AS5600 angle
uint16_t readAngle() {

  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(RAW_ANGLE_REG);
  Wire.endTransmission(false);

  Wire.requestFrom(AS5600_ADDR, (uint8_t)2);

  if (Wire.available() < 2) {
    return 0;
  }

  uint16_t highByte = Wire.read();
  uint16_t lowByte = Wire.read();

  return ((highByte << 8) | lowByte) & 0x0FFF;
}


// Handle 360/0 degree transition
float angleDifference(float current, float previous) {

  float difference = current - previous;

  if (difference > 180)
    difference -= 360;

  else if (difference < -180)
    difference += 360;

  return difference;
}


// Moving average
float movingAverage(float *buffer, float newValue) {

  buffer[maIndex] = newValue;

  float sum = 0;

  for (int i = 0; i < maCount; i++) {
    sum += buffer[i];
  }

  return sum / maCount;
}


void setup() {

  Serial.begin(115200);
  Wire.begin(21, 22);

  // Initial sensor readings
  selectChannel(0);
  previousAngle1 = readAngle() * 360.0 / 4096.0;

  selectChannel(1);
  previousAngle2 = readAngle() * 360.0 / 4096.0;

  // Initialize reconstructed angles
  reconstructedAngle1 = previousAngle1;
  reconstructedAngle2 = previousAngle2;

  previousTime = micros();
}


void loop() {

  // Read sensor 1
  selectChannel(0);
  float angle1 = readAngle() * 360.0 / 4096.0;

  // Read sensor 2
  selectChannel(1);
  float angle2 = readAngle() * 360.0 / 4096.0;


  // Calculate elapsed time
  unsigned long currentTime = micros();

  float dt = (currentTime - previousTime) / 1000000.0;

  if (dt <= 0) return;

  float fs = 1.0 / dt;


  // Calculate raw velocities
  float rawSpeed1 =
      angleDifference(angle1, previousAngle1) / dt;

  float rawSpeed2 =
      angleDifference(angle2, previousAngle2) / dt;


  // Estimate absolute rotational speed
  estimatedSpeed1 += SPEED_ALPHA *
      (fabs(rawSpeed1) - estimatedSpeed1);

  estimatedSpeed2 += SPEED_ALPHA *
      (fabs(rawSpeed2) - estimatedSpeed2);


  // Calculate adaptive notch frequencies
  float frequency1 = (estimatedSpeed1 / 360.0) / 2.0;
  float frequency2 = (estimatedSpeed2 / 360.0) / 2.0;


  // Apply adaptive notch filters
  float notchSpeed1 =
      notch1.process(rawSpeed1, frequency1, fs);

  float notchSpeed2 =
      notch2.process(rawSpeed2, frequency2, fs);


  // Update moving average sample count
  if (maCount < MA_SAMPLES) {
    maCount++;
  }


  // Apply moving average
  float filteredSpeed1 =
      movingAverage(maBuffer1, notchSpeed1);

  float filteredSpeed2 =
      movingAverage(maBuffer2, notchSpeed2);


  // Advance moving average buffer
  maIndex = (maIndex + 1) % MA_SAMPLES;


  // Integrate filtered velocity to reconstruct angle
  reconstructedAngle1 += filteredSpeed1 * dt;
  reconstructedAngle2 += filteredSpeed2 * dt;


  // Update previous measurements
  previousAngle1 = angle1;
  previousAngle2 = angle2;

  previousTime = currentTime;


  // Serial Plotter output
  Serial.print("ReconstructedAngle1:");
  Serial.print(reconstructedAngle1);

  Serial.print("\tAngle2:");
  Serial.print(angle2);

  Serial.print("\tReconstructedAngle2:");
  Serial.print(reconstructedAngle2);

  Serial.print("\tRawSpeed1:");
  Serial.print(rawSpeed1);

  Serial.print("\tFilteredSpeed1:");
  Serial.print(filteredSpeed1);

  Serial.print("\tRawSpeed2:");
  Serial.print(rawSpeed2);

  Serial.print("\tFilteredSpeed2:");
  Serial.print(filteredSpeed2);

  Serial.print("\tFreq1:");
  Serial.print(frequency1);

  Serial.print("\tFreq2:");
  Serial.println(frequency2);


  delay(10);
}

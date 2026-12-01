#include "SparkFun_TMAG5273_Arduino_Library.h" // Used to send and recieve specific information from our sensor
#include <Wire.h>
#include <ESP32Servo.h>
#include "TCA9548A.h"

#define SDA_PIN 11
#define SCL_PIN 10

TMAG5273 sensor; // Initialize hall-effect sensor
uint8_t i2cAddress = TMAG5273_I2C_ADDRESS_INITIAL;

int sensor_readings[30]; // array to store the readings
float magX, magY, magZ;  // variables to store the magnetic field values
float x, y, z;           // test stuff
float threshold = 1;     // high pass filter
int train1 = 1;          // threshold for train 1
int train2 = 2;          // threshold for train 2
int train3 = 3;          // threshold for train 3
int a = 0;

// Servo signal connected to XIAO D0
const int servoPin = 16;

Servo turnoutServo;

// Starting positions - we will calibrate these
const int LEFT_POSITION = 100;
const int RIGHT_POSITION = 115;

/*void moveServo(int position)
{
  turnoutServo.write(position);

  Serial.print("Moving to ");
  Serial.print(position);
  Serial.println(" degrees");
}*/

void high_pass_filter();
void testbench();

void setup()
{
  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  }
  if (sensor.begin(i2cAddress, Wire) == 1)
  {
    Serial.println("TMAG5273 initialized!");
  }
  else
  {
    Serial.println("Failed to find TMAG5273! Check wiring.");
    while (1)
      delay(10);
  }

  // turnoutServo.setPeriodHertz(50);
  // turnoutServo.attach(servoPin, 1000, 2000);

  // Start in the middle
  // moveServo(90);
}

void loop()
{
  magX = sensor.getXData();
  magY = sensor.getYData();
  magZ = sensor.getZData();

  if (magX > 2 && magY > 2 && magZ > 2)
  {
    x = magX;
    y = magY;
    z = magZ;
  }

  if (magZ > 2)
  {
    x = magX;
    y = magY;
    z = magZ;
    a++;
  }

  // high_pass_filter();

  // testbench();

  Serial.printf("X: %.3fmT  ", magX);
  Serial.printf("Y: %.3fmT  ", magY);
  Serial.printf("Z: %.3fmT  ", magZ);

  Serial.printf("x: %.3fmT  ", x);
  Serial.printf("y: %.3fmT  ", y);
  Serial.printf("z: %.3fmT  ", z);
  Serial.printf("Number of train detected: %d\n", a);

  /*if (a == 0)
  {
    if (magZ < train1)
    {
      Serial.println("Train 1 detected");
      a = 1;
    }
    else if (magZ > train1 && magZ < train2)
    {
      Serial.println("Train 2 detected");
      a = 2;
    }
    else if (magZ > train2 && magZ < train3)
    {
      Serial.println("Train 3 detected");
      a = 3;
    }
    else
    {
      Serial.println("No train detected");
    }
  }*/

  /*if (a > 0)
  {
    Serial.printf("Train %d passed the switch 1%d\n", a, a);
    // moveServo(LEFT_POSITION);
    //  moveServo(RIGHT_POSITION);
    delay(5000);
    a = 0;
  }*/
  delay(10);
}

/*void high_pass_filter()
{
  if (magX < threshold)
  {
    magX = 0;
  }
  if (magY < threshold)
  {
    magY = 0;
  }
  if (magZ < threshold)
  {
    magZ = 0;
  }
}*/

void testbench()
{
  if (magX < -1 && magZ > 1)
  {
    x = magX;
  }
  if (magY < -1 && magZ > 1)
  {
    y = magY;
  }
  if (magZ < -1 && magZ > 1)
  {
    z = magZ;
  }
}

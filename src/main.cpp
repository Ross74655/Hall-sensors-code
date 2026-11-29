#include <Adafruit_TMAG5273.h>
#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>

#define SDA_PIN 11
#define SCL_PIN 10

Adafruit_TMAG5273 tmag;
float z;                    // magnetic readings in z axis
int sensor[20];             // array to store the readings
const int threshold = -100; // high pass filter
const int train1 = -1500;   // threshold for train 1
const int train2 = -3000;   // threshold for train 2
const int train3 = -4500;   // threshold for train 3
int a = 0;

// Servo signal connected to XIAO D0
const int servoPin = 16;

Servo turnoutServo;

// Starting positions - we will calibrate these
const int LEFT_POSITION = 100;
const int RIGHT_POSITION = 115;

void moveServo(int position)
{
  turnoutServo.write(position);

  Serial.print("Moving to ");
  Serial.print(position);
  Serial.println(" degrees");
}

void setup()
{
  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  }
  if (!tmag.begin())
  {
    // Serial.println("Failed to find TMAG5273!");
    while (1)
      delay(10);
  }

  ESP32PWM::allocateTimer(0);
  turnoutServo.setPeriodHertz(50);
  int ch = turnoutServo.attach(servoPin, 500, 2400);
  Serial.printf("Servo attach channel: %d\n", ch);

  // Start in the middle
  moveServo(90);
}

void loop()
{
  z = tmag.readMagneticZ(); // uT value

  if (z < -10000)
  {
    z = 0; // in case of sensor error
  }

  moveServo(LEFT_POSITION);
  delay(1000);
  moveServo(RIGHT_POSITION);
  delay(1000);

  if (a == 0)
  {
    if (z < threshold && z > train1)
    {
      Serial.println("Train 1 detected");
      a = 1;
    }
    else if (z < train1 && z > train2)
    {
      Serial.println("Train 2 detected");
      a = 2;
    }
    else if (z < train2 && z > train3)
    {
      Serial.println("Train 3 detected");
      a = 3;
    }
    else
    {
      Serial.println("No train detected");
    }
  }

  if (a > 0)
  {
    Serial.printf("Train %d passed the switch 1%d\n", a, a);
    moveServo(LEFT_POSITION);
    // moveServo(RIGHT_POSITION);
    delay(5000);
    a = 0;
  }
  delay(500);
}

#include "SparkFun_TMAG5273_Arduino_Library.h" // Used to send and recieve specific information from our sensor
#include <Wire.h>
#include <ESP32Servo.h>
#include "TCA9548A.h"
#include <WiFi.h>
#include <PubSubClient.h>
#include <stdio.h>

#define SDA_PIN 11
#define SCL_PIN 10

// ---------------------------MQTT-------------------------------------
constexpr int SENSOR_ADDR = 2;
constexpr char SENSORID[] = "S1";

constexpr char MQTT_FEEDBACK_TOPIC[] = "rocrail/service/field";
constexpr bool MQTT_COMMANDS_ENABLED = true;
constexpr char MQTT_HOST[] = "TrainServer";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_COMMAND_TOPIC[] = "rocrail/service/command";
constexpr unsigned long SENSOR_STATE_CYCLE_MS = 10000UL; // tbr
constexpr unsigned long SENSOR_STATE_ACTIVE_MS = 5000UL; // tbr

WiFiClient mqttWifiClient;
PubSubClient mqtt(mqttWifiClient);
unsigned long lastMqttTry = 0;

// -----------------------------MQTT end --------------------------

TMAG5273 sensor; // Initialize hall-effect sensor
uint8_t i2cAddress = TMAG5273_I2C_ADDRESS_INITIAL;

bool sensorStateReported = false;
bool lastReportedSensorState = false;
unsigned long sensorTestStartMs = 0;

int sensor_readings[30]; // array to store the readings
float magX, magY, magZ;  // variables to store the magnetic field values
float x, y, z;           // test stuff
float threshold = 0.6;   // high pass filter
int train1_t = 1;        // threshold for train 1
int train2_t = 2;        // threshold for train 2
int train3_t = 3;        // threshold for train 3
int a = 0;
int flag = 0; // flag to indicate if a train has been detected
float z_values[10];
int train1, train2, train3;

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
void coupling_filter();

// -------------------------------MQTT START------------------------------------------

void InitWifi()
{
  constexpr const char *ssid = "OpenWrt";
  constexpr const char *password = "ItJustWorks";

  Serial.println("Starting Wifi...");

  int networks = WiFi.scanNetworks();

  Serial.println(networks);
  for (int i = 0; i < networks; i++)
  {
    Serial.println(WiFi.SSID(i));
  }
  WiFi.setHostname("trains");
  WiFi.begin(ssid, password);

  unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startTime < 10000)
  {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED)
  {
    Serial.println("WiFi connected!");
  }
  else
  {
    Serial.println("WiFi connection timeout!");
  }
}

String getMqttAttribute(const String &xml, const char *name)
{
  const String key = String(" ") + name + "=";
  int start = xml.indexOf(key);
  if (start < 0)
  {
    return "";
  }

  start += key.length();
  const char quote = xml.charAt(start);
  if (quote != '"' && quote != '\'')
  {
    return "";
  }

  const int end = xml.indexOf(quote, start + 1);
  return end < 0 ? "" : xml.substring(start + 1, end);
}

void onMqttMessage(char *topic, byte *payload, unsigned int length)
{
  if (!MQTT_COMMANDS_ENABLED)
  {
    return;
  }

  String message;
  message.reserve(length + 1);
  for (unsigned int i = 0; i < length; ++i)
  {
    message += static_cast<char>(payload[i]);
  }
  message.trim();
}

void publishSensorState(bool state)
{
  if (!mqtt.connected() || (sensorStateReported && state == lastReportedSensorState))
  {
    return;
  }

  char message[64];
  snprintf(message, sizeof(message), "<fb iid=\"%s\" addr=\"%d\" state=\"%s\"/>", SENSORID, SENSOR_ADDR, state ? "true" : "false");
  if (!mqtt.publish(MQTT_FEEDBACK_TOPIC, message))
  {
    Serial.println("Failed to publish sensor feedback!");
    return;
  }

  lastReportedSensorState = state;
  sensorStateReported = true;
}

void serviceMqtt()
{
  if (mqtt.connected())
  {
    mqtt.loop();
    return;
  }

  if (millis() - lastMqttTry < 5000)
  {
    return;
  }
  lastMqttTry = millis();

  if (WiFi.status() != WL_CONNECTED)
  {
    WiFi.reconnect();
    return;
  }

  const String clientID = "esp32-layout-" + String(static_cast<uint32_t>(ESP.getEfuseMac()), HEX);
  Serial.printf("Connecting to MQTT %s:%u ... ", MQTT_HOST, MQTT_PORT);

  if (!mqtt.connect(clientID.c_str()))
  {
    Serial.printf("failed, rc=%d\n", mqtt.state());
    return;
  }

  Serial.println("connected");
  if (MQTT_COMMANDS_ENABLED && !mqtt.subscribe(MQTT_COMMAND_TOPIC))
  {
    Serial.println("Failed to subscribe to Rocrail command topic!");
  }
  if (!mqtt.publish("trainbridge/status", "online"))
  {
    Serial.println("Failed to publish MQTT online status!");
  }
}

// ------------------------------------MQTT END---------------------------------

void setup()
{
  Wire.begin(SDA_PIN, SCL_PIN);
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  }

  // mqtt.setServer(MQTT_HOST, MQTT_PORT);
  // mqtt.setCallback(onMqttMessage);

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

  InitWifi();
  sensorTestStartMs = millis();

  // turnoutServo.setPeriodHertz(50);
  // turnoutServo.attach(servoPin, 1000, 2000);

  // Start in the middle
  // moveServo(90);
}

void loop()
{
  flag = 0; // reset the flag at the beginning of each loop iteration

  magX = sensor.getXData();
  magY = sensor.getYData();
  magZ = sensor.getZData();

  const bool sensorState = magZ > threshold;

  if (sensorState)
  {
    x = magX;
    y = magY;
    z = magZ;
    a++;
    if (z > 0.7 && z < 1.8 && y < 1 && x < 1) // so the sensor reads the magnets only when they are right above the sensor
    {
      train2++;
    }
    else if (z > 2 && z < 1.8 && y < 1 && x < 1)
    {
      train3++;
    }
    flag = 1; // set the flag to indicate a train has been detected
    // z_values[a - 1] = z; // store the z value in the array
  }

  coupling_filter();

  // high_pass_filter();

  // testbench();
  Serial.printf("X: %.3fmT  ", x);
  Serial.printf("Y: %.3fmT  ", y);
  Serial.printf("Z: %.3fmT  ", z);
  Serial.printf("Tr2: %d, Tr3: %d\n", train2, train3);
  // Serial.printf("Number of trains: %d\n", a);
  // Serial.printf("Z values %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f\n", z_values[0], z_values[1], z_values[2], z_values[3], z_values[4], z_values[5], z_values[6], z_values[7], z_values[8], z_values[9]);

  // serviceMqtt();

  if (sensorState != lastReportedSensorState)
  {
    // publishSensorState(sensorState);
  }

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
  delay(25);
}

void high_pass_filter()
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
}

void testbench()
{
  if (magX > threshold)
  {
    x = magX;
  }
  if (magY > threshold)
  {
    y = magY;
  }
  if (magZ > threshold)
  {
    z = magZ;
  }
}

void coupling_filter()
{
  if (flag == 1)
  {
    delay(2000); // wait for 2 seconds to allow the train to pass
  }
}
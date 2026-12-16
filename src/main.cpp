// #include "SparkFun_TMAG5273_Arduino_Library.h" // Used to send and recieve specific information from our sensor
// #include <Wire.h>
#include <ESP32Servo.h>
// #include "TCA9548A.h"
#include <WiFi.h>
#include <PubSubClient.h>
// #include <stdio.h>
#include <string.h>
// #include <algorithm>

// #define SDA_PIN 11
// #define SCL_PIN 10

// ---------------------------MQTT-------------------------------------
// constexpr int SENSOR_ADDR = 2;
// constexpr char SENSORID[] = "S1";
// constexpr char MQTT_FEEDBACK_TOPIC[] = "rocrail/service/field";
constexpr bool MQTT_COMMANDS_ENABLED = true;
constexpr char MQTT_HOST[] = "TrainServer";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_SERVO_TOPIC[] = "trainbridge/servo";
constexpr char MQTT_ROCRAIL_TOPIC[] = "rocrail/service/command";
// constexpr unsigned long SENSOR_STATE_CYCLE_MS = 10000UL; // tbr
// constexpr unsigned long SENSOR_STATE_ACTIVE_MS = 5000UL; // tbr

WiFiClient mqttWifiClient;
PubSubClient mqtt(mqttWifiClient);
unsigned long lastMqttTry = 0;

// -----------------------------MQTT end --------------------------

/*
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
int a = 0, b = 0, c = 0; // counters for the number of readings
int flag = 0;            // flag to indicate if a train has been detected
float z_values[10];
int train1, train2, train3;
float reading1[10];
float reading2[10];
float reading3[10];

float maxZ_tr1, maxZ_tr2, maxZ_tr3;
*/

struct ServoControl
{
  uint8_t pin;
  uint8_t id;
  uint8_t state;
};

ServoControl servoControls[] = {
    {39, 1, 1},
    {41, 2, 1},
};
Servo servos[sizeof(servoControls) / sizeof(servoControls[0])];

/*
// Servo signal connected to XIAO D0
const int servoPin = 14;
Servo turnoutServo;

void moveServo(int position)
{
  turnoutServo.write(position);

  Serial.print("Moving to ");
  Serial.print(position);
  Serial.println(" degrees");
}
*/

// Starting positions - we will calibrate these
const int LEFT_POSITION = 100;
const int RIGHT_POSITION = 115;

void setServoState(size_t index)
{
  const int position = servoControls[index].state == 1 ? LEFT_POSITION : RIGHT_POSITION;
  servos[index].write(position);
  Serial.printf("Servo ID %u on pin %u moved to state %u (%d degrees)\n",
                servoControls[index].id, servoControls[index].pin,
                servoControls[index].state, position);
}

void setServoStateForId(const String &idText, uint8_t state, bool toggle)
{
  for (size_t i = 0; i < sizeof(servoControls) / sizeof(servoControls[0]); ++i)
  {
    if (idText == String(servoControls[i].id))
    {
      servoControls[i].state = toggle
                                   ? (servoControls[i].state == 1 ? 2 : 1)
                                   : state;
      setServoState(i);
      return;
    }
  }

  Serial.printf("Ignoring command for unknown servo id %s\n", idText.c_str());
}

// void high_pass_filter();
// void testbench();
// void coupling_filter();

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
  String message;
  message.reserve(length + 1);
  for (unsigned int i = 0; i < length; ++i)
  {
    message += static_cast<char>(payload[i]);
  }
  message.trim();

  Serial.printf("MQTT received on %s: %s\n", topic, message.c_str());

  if (!MQTT_COMMANDS_ENABLED)
  {
    return;
  }

  if (strcmp(topic, MQTT_SERVO_TOPIC) == 0)
  {
    if (!message.startsWith("<sv") ||
        (message.length() > 3 && message.charAt(3) != ' ' &&
         message.charAt(3) != '\t' && message.charAt(3) != '>' &&
         message.charAt(3) != '/'))
    {
      return;
    }

    const String idText = getMqttAttribute(message, "id");
    if (idText.length() == 0)
    {
      Serial.println("Ignoring servo command without an id");
      return;
    }

    for (size_t i = 0; i < idText.length(); ++i)
    {
      if (!isDigit(idText.charAt(i)))
      {
        Serial.println("Ignoring servo command with an invalid id");
        return;
      }
    }

    setServoStateForId(idText, 0, true);
    return;
  }

  if (strcmp(topic, MQTT_ROCRAIL_TOPIC) != 0 || !message.startsWith("<sw "))
  {
    return;
  }

  const String switchId = getMqttAttribute(message, "id");
  const String command = getMqttAttribute(message, "cmd");
  if (!switchId.startsWith("sw") || switchId.length() <= 2)
  {
    Serial.println("Ignoring Rocrail command with an invalid switch id");
    return;
  }

  const String idText = switchId.substring(2);
  for (size_t i = 0; i < idText.length(); ++i)
  {
    if (!isDigit(idText.charAt(i)))
    {
      Serial.println("Ignoring Rocrail command with an invalid switch id");
      return;
    }
  }

  if (command == "straight")
  {
    setServoStateForId(idText, 1, false);
  }
  else if (command == "turnout")
  {
    setServoStateForId(idText, 2, false);
  }
  else
  {
    Serial.printf("Ignoring unsupported Rocrail command '%s'\n", command.c_str());
  }
}

/*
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
*/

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
  if (MQTT_COMMANDS_ENABLED)
  {
    if (!mqtt.subscribe(MQTT_SERVO_TOPIC))
    {
      Serial.printf("Failed to subscribe to %s\n", MQTT_SERVO_TOPIC);
    }
    else
    {
      Serial.printf("Subscribed to MQTT topic %s\n", MQTT_SERVO_TOPIC);
    }
    if (!mqtt.subscribe(MQTT_ROCRAIL_TOPIC))
    {
      Serial.printf("Failed to subscribe to %s\n", MQTT_ROCRAIL_TOPIC);
    }
    else
    {
      Serial.printf("Subscribed to MQTT topic %s\n", MQTT_ROCRAIL_TOPIC);
    }
  }
  // if (!mqtt.publish("trainbridge/status", "online"))
  // {
  //   Serial.println("Failed to publish MQTT online status!");
  // }
}

// ------------------------------------MQTT END---------------------------------

void setup()
{
  //Wire.begin(SDA_PIN, SCL_PIN);
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  }

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
/*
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
*/
  InitWifi();
  for (size_t i = 0; i < sizeof(servoControls) / sizeof(servoControls[0]); ++i)
  {
    servos[i].setPeriodHertz(50);
    servos[i].attach(servoControls[i].pin, 1000, 2000);
    setServoState(i);
  }

  /*
  turnoutServo.setPeriodHertz(50);
  turnoutServo.attach(servoPin, 1000, 2000);
  moveServo(160);
  */
}

void loop()
{
  serviceMqtt();
  delay(10);
}

/*
  flag = 0; // reset the flag at the beginning of each loop iteration

  magX = sensor.getXData();
  magY = sensor.getYData();
  magZ = sensor.getZData();

  const bool sensorState = magZ > threshold;

  Serial.printf("X: %.3fmT  ", x);
  Serial.printf("Y: %.3fmT  ", y);
  Serial.printf("Z: %.3fmT  ", maxZ_tr1);
  Serial.printf("Tr1: %d, Tr2: %d, Tr3: %d\n", train1, train2, train3);

  if (sensorState)
  {
    x = magX;
    y = magY;
    z = magZ;
    if (a < 10)
    {
      reading1[a] = z; // store the z value in the array
      a++;
    }

    if (a == 10)
    {
      maxZ_tr1 = *std::max_element(reading1, reading1 + 10);

      if (maxZ_tr1 > 5 && maxZ_tr1 < 25) // so the sensor reads the magnets only when they are right above the sensor
      {
        train1++;
      }
      else if (maxZ_tr1 > 2 && maxZ_tr1 < 5) // so the sensor reads the magnets only when they are right above the sensor
      {
        train2++;
      }
      else if (maxZ_tr1 > 25)
      {
        train3++;
      }

      flag = 1; // set the flag to indicate that a train has been detected
      a = 0;
    }
  }

  coupling_filter();

  // high_pass_filter();

  // testbench();

  // Serial.printf("Number of trains: %d\n", a);
  // Serial.printf("Z values %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f\n", z_values[0], z_values[1], z_values[2], z_values[3], z_values[4], z_values[5], z_values[6], z_values[7], z_values[8], z_values[9]);

  // serviceMqtt();

  if (sensorState != lastReportedSensorState)
  {
    // publishSensorState(sensorState);
  }
  delay(10);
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
*/
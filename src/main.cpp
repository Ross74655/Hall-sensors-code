#include "SparkFun_TMAG5273_Arduino_Library.h" // Used to send and recieve specific information from our sensor
#include <Wire.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <string.h>
#include "TCA9548A.h"
#include <stdio.h>
#include <algorithm>


#define SDA_PIN 26
#define SCL_PIN 25

#pragma region Global-Variables
TMAG5273 sensor; // Initialize hall-effect sensor
uint8_t i2cAddress = TMAG5273_I2C_ADDRESS_INITIAL;

bool sensorStateReported = false;
bool lastReportedSensorState = false;
unsigned long sensorTestStartMs = 0;

int sensor_readings[30];                           // array to store the readings
float magX, magY, magZ;                            // variables to store the magnetic field values
float x, y, z;                                     // test stuff
float z0, z1, z2, z3, z4, z5;                      // variables to store the magnetic field values for each channel
float threshold = 0.6;                             // high pass filter
int train1_t = 1;                                  // threshold for train 1
int train2_t = 2;                                  // threshold for train 2
int train3_t = 3;                                  // threshold for train 3
int a = 0, a1 = 0, a2 = 0, a3 = 0, a4 = 0, a5 = 0; // counters for the number of readings
int flag = 0;                                      // flag to indicate if a train has been detected
float z_values[6];                                 // array to store the z values for each channel
int train1, train2, train3;                        // Counters for each train.
float reading0[10];                                // Array for sensor 0 readings.
float reading1[10];                                // Array for sensor 1 readings.
float reading2[10];                                // Array for sensor 2 readings.
float reading3[10];                                // Array for sensor 3 readings.
float reading4[10];                                // Array for sensor 4 readings.
float reading5[10];                                // Array for sensor 5 readings.

// Variables for storing maximum z values.
float maxZ_tr0, maxZ_tr1, maxZ_tr2, maxZ_tr3, maxZ_tr4, maxZ_tr5;

// Servo signal connected to GPIO 16
const int servoPin = 16;

TCA9548A I2CMux; // Initialize I2C multiplexer

Servo turnoutServo;

// Starting positions - we will calibrate these
const int LEFT_POSITION = 100;
const int RIGHT_POSITION = 115;
#pragma endregion



// ---------------------------MQTT-------------------------------------
constexpr char MQTT_FEEDBACK_TOPIC[] = "rocrail/service/field";
constexpr bool MQTT_COMMANDS_ENABLED = true;
constexpr char MQTT_HOST[] = "10.183.102.163"; // needs to change for testing
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_SERVO_TOPIC[] = "trainbridge/servo";
constexpr char MQTT_ROCRAIL_TOPIC[] = "rocrail/service/command";


WiFiClient mqttWifiClient;
PubSubClient mqtt(mqttWifiClient);
unsigned long lastMqttTry = 0;
// -----------------------------MQTT end --------------------------


#pragma region Function-Prototypes
void high_pass_filter();
void testbench();
void coupling_filter();
void detectTrain();
void detectTrain1();
void detectTrain2();
void detectTrain3();
void detectTrain4();
void detectTrain5();
void detectTrainSmart(const int sensorID);
#pragma endregion

struct Switch
{
  String ID;
  int GPIO_pin;
};

constexpr size_t AmountOfSwitches = 2;
Switch AvailableSwitches[AmountOfSwitches] = {
  Switch{"SW1", 23},
  Switch{"SW2", 24}
}


/// @brief Moves the correct switch, as long as it can
/// @param id - SW1, SW2 etc - COMPARE WITH WHAT IS VALID FOR THIS LAYOUT, IF INVALID DON'T DO A THING
/// @param state - true/false = left/right - if it is alreaady right and you get right command, do nothing 
void SetSwitchValue(const String& id, bool state); // For the switches -------------------------------------------------------------------------------
void SetSwitchValue(const String& id, bool state)
{
  return;

  for (size_t i = 0; i < AmountOfSwitches; i++)
  {
    if(AvailableSwitches[i].ID == id)
    {
      // turn to state
      if(state)
      {
        // Straight
      }
      else
      {
        // Turnout
      } 
      return;
    }
    /* code */
  }
  

  // Magic;
}

/// @brief Sends the state of the sensor to Rocrail, MQTT and all the magical wizardy parts
/// Try to minimise send commands for changes
///
/// @param id - ID of a sensor - S1, S2, for example, follow simple rule, I will match it
/// @param state - true for train is on, false for train is no longer on
/// @param trainId - which train is it?
/// @param trainAdress - if ID is S1 - address is 1, if it is S2 - it is 2
void publishSensorState(const String& id, int sensorAddress, bool state, int trainId)
{
  if (!mqtt.connected())
  {
    return;
  }

  char message[64];
  snprintf(message, sizeof(message), "<fb iid=\"%s\" addr=\"%d\" state=\"%s\"/ train_id=\"%d\">", id, sensorAddress, state ? "true" : "false", trainId);
  if (!mqtt.publish(MQTT_FEEDBACK_TOPIC, message))
  {
    Serial.println("Failed to publish sensor feedback!");
    return;
  }
}


struct Sensor
{
  String ID = "SX";
  int Address = 0;
}; 
// ----------------------------------------  CHANGE THOSE TO VALID   --------------------------------------------
Sensor AvailableSensor[] = {
    Sensor{"S1", 1},
    Sensor{"S2", 2},
    Sensor{"S3", 3},
    Sensor{"S4", 4},
    Sensor{"S5", 5},
    Sensor{"S6", 6}
};


// -------------------------------MQTT START------------------------------------------
#pragma region MQTT-Functions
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
    SetSwitchValue(idText, true);
  }
  else if (command == "turnout")
  {
    SetSwitchValue(idText, false);
  }
  else
  {
    Serial.printf("Ignoring unsupported Rocrail command '%s'\n", command.c_str());
  }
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
#pragma endregion
// ------------------------------------MQTT END---------------------------------

void setup()
{
  Serial.begin(115200);
  while (!Serial)
  {
    delay(10);
  }

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);

  InitWifi();

  I2CMux.begin(Wire); // Wire instance is passed to the library

  I2CMux.closeAll(); // Set a base state which we know (also the default state on power on)

  // Initialize ALL 6 channels (0 through 5)
  for (uint8_t ch = 0; ch < 6; ch++)
  {
    I2CMux.closeAll();
    I2CMux.openChannel(ch);

    if (sensor.begin(i2cAddress, Wire) == 1)
    {
      Serial.printf("TMAG5273 on channel %u initialized!\n", ch);
    }
    else
    {
      for (int i = 0; i < 5; i++)
      {
        Serial.printf("Failed to find TMAG5273 on channel %u!\n", ch);
        delay(1000);
      }
    }
  }
  I2CMux.closeAll();

  sensorTestStartMs = millis();

}

void loop()
{
  serviceMqtt();

  flag = 0; // reset the flag at the beginning of each loop iteration

  // Ensure channel 0 is open before reading
  I2CMux.closeAll();
  // I2CMux.openChannel(0);

  // Loop through channels 0 to 5 and store each Z value in z_values[x]
  for (uint8_t x = 0; x < 6; x++)
  {
    I2CMux.closeAll();
    I2CMux.openChannel(x);

    magX = sensor.getXData();
    magY = sensor.getYData();
    magZ = sensor.getZData();
    z_values[x] = magZ; // store the z value in the array
  }

  Serial.printf("Z values: %.3f, %.3f, %.3f, %.3f, %.3f, %.3f\n", z_values[0], z_values[1], z_values[2], z_values[3], z_values[4], z_values[5]);

  I2CMux.closeAll(); // Close all


  const bool sensorState0 = (z_values[0] > threshold);
  const bool sensorState1 = (z_values[1] > threshold);
  const bool sensorState2 = (z_values[2] > threshold);
  const bool sensorState3 = (z_values[3] > threshold);
  const bool sensorState4 = (z_values[4] > threshold);
  const bool sensorState5 = (z_values[5] > threshold);


#pragma region InLoop-Sensor-States

const bool sensorStates[] = {sensorState0, sensorState1, sensorState2, sensorState3, sensorState4, sensorState5};
for (size_t i = 0; i < 6; i++)
{
  if(sensorStates[i])
  {
    detectTrainSmart(i);
  }
}

/*
  NOTE: Smart Train Detect does the same thing (hopefully)
  if not detectTrain (the first one) has correct implementation

  if (sensorState0)
  {
    detectTrain();
  }
  if (sensorState1)
  {
    detectTrain1();
  }
  if (sensorState2)
  {
    detectTrain2();
  }
  if (sensorState3)
  {
    detectTrain3();
  }
  if (sensorState4)
  {
    detectTrain4();
  }
  if (sensorState5)
  {
    detectTrain5();
  }
  */
#pragma endregion

  Serial.printf("Tr1: %d, Tr2: %d, Tr3: %d\n", train1, train2, train3);

  coupling_filter();

  high_pass_filter();

 Serial.printf("Number of trains: %d\n", a);
 Serial.printf("Z values %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f\n", z_values[0], z_values[1], z_values[2], z_values[3], z_values[4], z_values[5], z_values[6], z_values[7], z_values[8], z_values[9]);

  delay(10);
}

#pragma region Filtering-Functions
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

void coupling_filter()
{
  if (flag)
  {
    delay(2000); // wait for 2 seconds to allow the train to pass
  }
}
#pragma endregion

#pragma region Train-Detection-Functions

void detectTrainSmart(const int sensorID)
{
  int* a_arr[] = {&a, &a1, &a2, &a3, &a4, &a5};
  float* max_tr_arr[] = {&maxZ_tr0, &maxZ_tr1, &maxZ_tr2, &maxZ_tr3, &maxZ_tr4, &maxZ_tr5};
  float* reading_arr[] = {reading0, reading1, reading2, reading3, reading4, reading5};

  if (*a_arr[sensorID] < 5)
  {
    reading_arr[sensorID][*a_arr[sensorID]] = z_values[sensorID]; // store the z value in the array

    (*a_arr[sensorID])++;
  }

  if (*a_arr[sensorID] == 5)
  {
    *max_tr_arr[sensorID] = *std::max_element(reading_arr[sensorID], reading_arr[sensorID] + 10);

    if (*max_tr_arr[sensorID] >= 0.69 && *max_tr_arr[sensorID] < 2.5) // so the sensor reads the magnets only when they are right above the sensor
    {
      publishSensorState(AvailableSensor[sensorID].ID, AvailableSensor[sensorID].Address, true, 0);
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      *a_arr[sensorID] = 0;       // reset the counter for the next train
    }
    else if (*max_tr_arr[sensorID] < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      publishSensorState(AvailableSensor[sensorID].ID, AvailableSensor[sensorID].Address, true, 1);
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      *a_arr[sensorID] = 0;       // reset the counter for the next train
    }
    else if (*max_tr_arr[sensorID] >= 25)
    {
      publishSensorState(AvailableSensor[sensorID].ID, AvailableSensor[sensorID].Address, true, 2);
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      *a_arr[sensorID] = 0;       // reset the counter for the next train
    }else
    {
      publishSensorState(AvailableSensor[sensorID].ID, AvailableSensor[sensorID].Address, false, 0);
      publishSensorState(AvailableSensor[sensorID].ID, AvailableSensor[sensorID].Address, false, 1);
      publishSensorState(AvailableSensor[sensorID].ID, AvailableSensor[sensorID].Address, false, 2);
      delay(2500); // wait for 2.5 seconds to allow the train to pass
    }
  }
}

void detectTrain()
{
  if (a < 10)
  {
    reading0[a] = z_values[0]; // store the z value in the array

    a++;
  }

  if (a == 10)
  {
    maxZ_tr0 = *std::max_element(reading0, reading0 + 10);

    if (maxZ_tr0 >= 5 && maxZ_tr0 < 25) // so the sensor reads the magnets only when they are right above the sensor
    {
      publishSensorState(AvailableSensor[0].ID, AvailableSensor[0].Address, true, 0);
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a = 0;       // reset the counter for the next train
    }
    else if (maxZ_tr0 < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      publishSensorState(AvailableSensor[0].ID, AvailableSensor[0].Address, true, 1);
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a = 0;       // reset the counter for the next train
    }
    else if (maxZ_tr0 >= 25)
    {
      publishSensorState(AvailableSensor[0].ID, AvailableSensor[0].Address, true, 2);
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a = 0;       // reset the counter for the next train
    }else
    {
      publishSensorState(AvailableSensor[0].ID, AvailableSensor[0].Address, false, 0);
      publishSensorState(AvailableSensor[0].ID, AvailableSensor[0].Address, false, 1);
      publishSensorState(AvailableSensor[0].ID, AvailableSensor[0].Address, false, 2);
      delay(2500); // wait for 2.5 seconds to allow the train to pass
    }
  }
}

void detectTrain1()
{
  if (a1 < 10)
  {
    reading1[a1] = z_values[1]; // store the z value in the array

    a1++;
  }
  if (a1 == 10)
  {
    maxZ_tr1 = *std::max_element(reading1, reading1 + 10);

    if (maxZ_tr1 >= 5 && maxZ_tr1 < 25) // so the sensor reads the magnets only when they are right above the sensor
    {
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a1 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr1 < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a1 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr1 >= 25)
    {
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a1 = 0;      // reset the counter for the next train
    }
  }
}

void detectTrain2()
{
  if (a2 < 10)
  {
    reading2[a2] = z_values[2]; // store the z value in the array

    a2++;
  }
  if (a2 == 10)
  {
    maxZ_tr2 = *std::max_element(reading2, reading2 + 10);

    if (maxZ_tr2 >= 5 && maxZ_tr2 < 25) // so the sensor reads the magnets only when they are right above the sensor
    {
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a2 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr2 < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a2 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr2 >= 25)
    {
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a2 = 0;      // reset the counter for the next train
    }
  }
}

void detectTrain3()
{
  if (a3 < 10)
  {
    reading3[a3] = z_values[3]; // store the z value in the array

    a3++;
  }
  if (a3 == 10)
  {
    maxZ_tr3 = *std::max_element(reading3, reading3 + 10);

    if (maxZ_tr3 >= 5 && maxZ_tr3 < 25) // so the sensor reads the magnets only when they are right above the sensor
    {
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a3 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr3 < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a3 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr3 >= 25)
    {
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a3 = 0;      // reset the counter for the next train
    }
  }
}

void detectTrain4()
{
  if (a4 < 10)
  {
    reading4[a4] = z_values[4]; // store the z value in the array

    a4++;
  }
  if (a4 == 10)
  {
    maxZ_tr4 = *std::max_element(reading4, reading4 + 10);

    if (maxZ_tr4 >= 5 && maxZ_tr4 < 25) // so the sensor reads the magnets only when they are right above the sensor
    {
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a4 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr4 < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a4 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr4 >= 25)
    {
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a4 = 0;      // reset the counter for the next train
    }
  }
}

void detectTrain5()
{
  if (a5 < 10)
  {
    reading5[a5] = z_values[5]; // store the z value in the array

    a5++;
  }
  if (a5 == 10)
  {
    maxZ_tr5 = *std::max_element(reading5, reading5 + 10);

    if (maxZ_tr5 >= 5 && maxZ_tr5 < 25) // so the sensor reads the magnets only when they are right above the sensor
    {
      train1++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a5 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr5 < 5) // so the sensor reads the magnets only when they are right above the sensor
    {
      train2++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a5 = 0;      // reset the counter for the next train
    }
    else if (maxZ_tr5 >= 25)
    {
      train3++;
      delay(2500); // wait for 2.5 seconds to allow the train to pass
      a5 = 0;      // reset the counter for the next train
    }
  }
}
#pragma endregion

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

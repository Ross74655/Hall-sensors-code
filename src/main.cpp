#include <Arduino.h>
#include <Wire.h>
#include "SparkFun_TMAG5273_Arduino_Library.h"

extern "C"
{
#include "driver_pca9548a.h"
}

#define SDA_PIN 11
#define SCL_PIN 10

pca9548a_handle_t mux;
TMAG5273 sensor;
uint8_t i2cAddress = TMAG5273_I2C_ADDRESS_INITIAL;
float z_values[6];

// --- Required Wire adapter functions for driver_pca9548a ---
uint8_t iic_ok(void) { return 0; }
uint8_t gpio_write_ok(uint8_t level) { return 0; }
void delay_ms_fn(uint32_t ms) { delay(ms); }
void print_fn(const char *const fmt, ...) {}

uint8_t iic_write_cmd(uint8_t addr, uint8_t *buf, uint16_t len)
{
  Wire.beginTransmission(addr >> 1); // Shift 0xE0 -> 0x70 for Arduino Wire
  Wire.write(buf, len);
  return (Wire.endTransmission() == 0) ? 0 : 1;
}

uint8_t iic_read_cmd(uint8_t addr, uint8_t *buf, uint16_t len)
{
  if (Wire.requestFrom((uint8_t)(addr >> 1), (uint8_t)len) != len)
    return 1;
  for (uint16_t i = 0; i < len; i++)
    buf[i] = Wire.read();
  return 0;
}

uint8_t iic_reg_rw(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len) { return 0; }
uint8_t iic_reg16_rw(uint8_t addr, uint16_t reg, uint8_t *buf, uint16_t len) { return 0; }

// Helper to switch to a single channel
void selectChannel(pca9548a_channel_t target)
{
  for (int ch = 0; ch < 8; ch++)
  {
    pca9548a_set_channel(&mux, (pca9548a_channel_t)ch, (ch == target) ? PCA9548A_BOOL_TRUE : PCA9548A_BOOL_FALSE);
  }
}

void setup()
{
  Serial.begin(115200);
  delay(1500); // Wait for COM6 USB CDC to reconnect after reset
  Serial.println("ESP32-S3 Booted!");

  Wire.begin(SDA_PIN, SCL_PIN);

  // 1. Link driver functions using the macros in driver_pca9548a.h
  DRIVER_PCA9548A_LINK_INIT(&mux, pca9548a_handle_t);
  DRIVER_PCA9548A_LINK_IIC_INIT(&mux, iic_ok);
  DRIVER_PCA9548A_LINK_IIC_DEINIT(&mux, iic_ok);
  DRIVER_PCA9548A_LINK_IIC_READ_COMMAND(&mux, iic_read_cmd);
  DRIVER_PCA9548A_LINK_IIC_WRITE_COMMAND(&mux, iic_write_cmd);
  DRIVER_PCA9548A_LINK_IIC_READ(&mux, iic_reg_rw);
  DRIVER_PCA9548A_LINK_IIC_WRITE(&mux, iic_reg_rw);
  DRIVER_PCA9548A_LINK_IIC_READ_ADDRESS16(&mux, iic_reg16_rw);
  DRIVER_PCA9548A_LINK_IIC_WRITE_ADDRESS16(&mux, iic_reg16_rw);
  DRIVER_PCA9548A_LINK_RESET_GPIO_INIT(&mux, iic_ok);
  DRIVER_PCA9548A_LINK_RESET_GPIO_DEINIT(&mux, iic_ok);
  DRIVER_PCA9548A_LINK_RESET_GPIO_WRITE(&mux, gpio_write_ok);
  DRIVER_PCA9548A_LINK_DELAY_MS(&mux, delay_ms_fn);
  DRIVER_PCA9548A_LINK_DEBUG_PRINT(&mux, print_fn);

  // 2. Initialize Multiplexer (Change A000 if A0/A1/A2 pins are tied high)
  pca9548a_set_addr_pin(&mux, PCA9548A_ADDRESS_A000);
  if (pca9548a_init(&mux) != 0)
  {
    Serial.println("PCA9548A init failed!");
    while (1)
      delay(100);
  }
  Serial.println("PCA9548A initialized!");

  // 3. Initialize Sensors on Channels 0 and 1
  selectChannel(PCA9548A_CHANNEL_0);
  if (sensor.begin(i2cAddress, Wire) == 1)
    Serial.println("Channel 0 ready!");
  else
    Serial.println("Channel 0 failed!");

  selectChannel(PCA9548A_CHANNEL_1);
  if (sensor.begin(i2cAddress, Wire) == 1)
    Serial.println("Channel 1 ready!");
  else
    Serial.println("Channel 1 failed!");
}

void loop()
{
  selectChannel(PCA9548A_CHANNEL_0);
  z_values[0] = sensor.getZData();

  selectChannel(PCA9548A_CHANNEL_1);
  z_values[1] = sensor.getZData();

  Serial.printf("CH0: %.3f mT | CH1: %.3f mT\n", z_values[0], z_values[1]);
  delay(50);
}
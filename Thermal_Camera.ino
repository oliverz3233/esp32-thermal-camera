#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include "Arduino.h"
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"

#define BOOT_BUTTON 0

//Sensor - I2C
#define SDA 21
#define SCL 22

//Display - SPI
#define TFT_CS     15
#define TFT_RST    4
#define TFT_DC     2

//Sensor constants
const byte MLX90640_ADDRESS = 0x33;
const float EMMISIVITY = 0.95;
const uint8_t TA_SHIFT = 8;
static float tempValues[32 * 24];
paramsMLX90640 mlx90640;

//Display constants
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

void setup() {
  Serial.begin(115200);

  pinMode(BOOT_BUTTON, INPUT_PULLUP);

  //Sensor setup
  Wire.begin(SDA, SCL, 400000);

  Wire.beginTransmission(MLX90640_ADDRESS);
  byte error = Wire.endTransmission();
  if(error == 0) {
    Serial.println("Camera connection verified");
  } else {
    Serial.print("Camera connection failed. Error: ");
    Serial.println(error);
  }

  uint16_t eeMLX90640[832];
  int status = MLX90640_DumpEE(MLX90640_ADDRESS, eeMLX90640);
  if(status != 0) {
    Serial.println("Failed to load MLX90640 system parameters");
  }
  status = MLX90640_ExtractParameters(eeMLX90640, &mlx90640);
  if(status != 0) {
    Serial.println("Parameter extraction failed");
  }

  MLX90640_SetRefreshRate(MLX90640_ADDRESS, 0x01);

  //Display setup
  tft.init(240, 320);
  tft.setRotation(1);

}

void loop() {
  getNewFrame();
  display();
}

void getNewFrame() {
  for(int i = 0; i < 2; i++) {
    uint16_t mlx90640Frame[834];
    int status = MLX90640_GetFrameData(MLX90640_ADDRESS, mlx90640Frame);
    if(status < 0) {
      Serial.print("GetFrame Error: ");
      Serial.println(status);
    }

    float vdd = MLX90640_GetVdd(mlx90640Frame, &mlx90640);
    float Ta = MLX90640_GetTa(mlx90640Frame, &mlx90640);

    float tr = Ta - TA_SHIFT;

    MLX90640_CalculateTo(mlx90640Frame, &mlx90640, EMMISIVITY, tr, tempValues);
  }
  Serial.println("\r\n===========================WaveShare MLX90640 Thermal Camera===============================");
  for (int i = 0; i < 768; i++) {
    if (((i % 32) == 0) && (i != 0)) {
      Serial.println(" ");
    }
    Serial.print((int)tempValues[i]);
    Serial.print(" ");
  }
}

void display() {

}

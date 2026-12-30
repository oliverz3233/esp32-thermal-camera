#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>
#include "Arduino.h"
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include "map2colour.h"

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
const uint8_t SENSOR_WIDTH = 32;
const uint8_t SENSOR_HEIGHT = 24;

//Display constants
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
uint32_t colours[] =
{
    0x00000080,  // Dark blue
    0x0000FFFF,  // Cyan
    0x0000FF00,  // Green
    0x00FFFF00,  // Yellow
    0x00FF8000,  // Orange
    0x00FF0000,  // Red
    0x00FFFFFF   // White
};
float tempArray[] = { 15.0, 20.0, 23.0, 26.0, 30.0, 35.0, 40.0 };
map2colour mc;
const uint16_t DISPLAY_WIDTH = 320;
const uint16_t DISPLAY_HEIGHT = 240;
const uint8_t RATIO = DISPLAY_WIDTH/SENSOR_WIDTH;
uint16_t *imageBuffer;

int count = 0;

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
  tft.fillScreen(ST77XX_RED);
  tft.setRotation(1);

  mc.begin(tempArray, colours);

  imageBuffer = (uint16_t*)ps_malloc(
    DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t)
  );

  
  testColors();
}

void loop() {
  if(count >= 10) {
    delay(1000);
    return;
  }

  if (getNewFrame()) {
    unsigned long startMicros = micros();
    display();
    unsigned long duration = micros()-startMicros;
    Serial.print("iter ");
    Serial.print(count);
    Serial.print(" display duration (us): ");
    Serial.println(duration);
  }
  
  count++;
}

bool getNewFrame() {
  static uint16_t mlx90640Frame[834] = {0};
  uint8_t gotSubpageMask = 0; // bit 0 = subpage 0, bit 1 = subpage 1

  for (int attempt = 0; attempt < 6 && gotSubpageMask != 0x03; attempt++) {
    int status = MLX90640_GetFrameData(MLX90640_ADDRESS, mlx90640Frame);
    if (status < 0) {
      Serial.print("GetFrame Error: ");
      Serial.println(status);
      continue;
    }

    int subpage = status; // Melexis API returns subpage (0 or 1) on success
    if (subpage != 0 && subpage != 1) {
      continue;
    }

    unsigned long startMicros = micros();

    float vdd = MLX90640_GetVdd(mlx90640Frame, &mlx90640);
    float Ta = MLX90640_GetTa(mlx90640Frame, &mlx90640);
    float tr = Ta - TA_SHIFT;

    MLX90640_CalculateTo(mlx90640Frame, &mlx90640, EMMISIVITY, tr, tempValues);
    gotSubpageMask |= (1U << subpage);

    unsigned long duration = micros()-startMicros;
    Serial.print("iter ");
    Serial.print(count);
    Serial.print(" frame duration (us): ");
    Serial.println(duration);
  }

  // Serial.println("\r\n===========================WaveShare MLX90640 Thermal Camera===============================");
  // for (int i = 0; i < 768; i++) {
  //   if (((i % 32) == 0) && (i != 0)) {
  //     Serial.println(" ");
  //   }
  //   Serial.print((int)tempValues[i]);
  //   Serial.print(" ");
  // }

  return gotSubpageMask == 0x03;
}


void testColors() {
    tft.fillRect(0, 0, 160, 120, ST77XX_BLUE);       // Blue
    tft.fillRect(160, 0, 160, 120, ST77XX_RED);     // Red
    tft.fillRect(0, 120, 160, 120, ST77XX_GREEN);     // Green
    tft.fillRect(160, 120, 160, 120, ST77XX_YELLOW);   // Yellow
}


void display() {
  for(int i = 0; i < SENSOR_HEIGHT; i++) {
    for(int j = 0; j < SENSOR_WIDTH; j++) {
      float tempValue = tempValues[SENSOR_WIDTH * i + j];
      uint16_t rgb = mc.map2_565(tempValue);

      for (int iOffset = 0; iOffset < RATIO; iOffset++) {
        for (int jOffset = 0; jOffset < RATIO; jOffset++) {
          imageBuffer[(i * RATIO + iOffset) * DISPLAY_WIDTH + (j * RATIO + jOffset)] = rgb;
        }
      }
    }
  }
  
  tft.drawRGBBitmap(0, 0, imageBuffer, DISPLAY_WIDTH, DISPLAY_HEIGHT);
}

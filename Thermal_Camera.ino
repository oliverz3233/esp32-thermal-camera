#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <esp_heap_caps.h>

#include "Arduino.h"
#include "MLX90640_API.h"
#include "MLX90640_I2C_Driver.h"
#include "map2colour.h"

#define ENABLE_TIMING 0   // 1 = time 10 frames and stop, 0 = normal use
#include "timing.h"       // must come after ENABLE_TIMING

// ---------------- Pins ----------------
#define BOOT_BUTTON 0
#define SDA_PIN 21
#define SCL_PIN 22
#define TFT_CS  15
#define TFT_RST 4
#define TFT_DC  2

// ---------------- Sensor ----------------
const uint8_t MLX_ADDR = 0x33;
const uint32_t I2C_CLOCK_HZ = 800000;
const uint8_t REFRESH_RATE_CODE = 0x06;   // 8 Hz subpages
const float EMISSIVITY = 0.95f;
const uint8_t TA_SHIFT = 8;
const uint8_t SENSOR_W = 32;
const uint8_t SENSOR_H = 24;

// ---------------- Display ----------------
const uint16_t DISPLAY_W = 320;
const uint16_t DISPLAY_H = 240;
const uint8_t RATIO = DISPLAY_W / SENSOR_W;
const int STRIP_H = 40;
const int NUM_STRIPS = DISPLAY_H / STRIP_H;
const int PALETTE_SIZE = 1024;

uint32_t colours[] = {
  0x00000000,  // 15 °C  Black
  0x0020008C,  // 20 °C  Indigo
  0x008B009C,  // 23 °C  Purple
  0x00D9304E,  // 26 °C  Red
  0x00F57600,  // 30 °C  Orange
  0x00FFD200,  // 35 °C  Yellow
  0x00FFFFFF   // 40 °C  White
};
float tempArray[] = { 15.0f, 20.0f, 23.0f, 26.0f, 30.0f, 35.0f, 40.0f };
const float T_MIN = 15.0f;   // keep equal to first and last tempArray values
const float T_MAX = 40.0f;

// ---------------- Globals ----------------
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
map2colour mc;
paramsMLX90640 mlxParams;

static uint16_t frameBuf[834] = {0};
static float tempValues[SENSOR_W * SENSOR_H] = {0.0f};
uint16_t *strips[NUM_STRIPS];
uint16_t palette[PALETTE_SIZE];

// ----------------- FreeRTOS ---------------
TaskHandle_t SensorTaskHandle = NULL;
TaskHandle_t DisplayTaskHandle = NULL;

QueueHandle_t frameQueue = NULL;

// ---------------- Setup helpers ----------------
void testColors() {
  tft.fillRect(0, 0, 160, 120, ST77XX_BLUE);
  tft.fillRect(160, 0, 160, 120, ST77XX_RED);
  tft.fillRect(0, 120, 160, 120, ST77XX_GREEN);
  tft.fillRect(160, 120, 160, 120, ST77XX_YELLOW);
}

void allocateStrips() {
  for (int s = 0; s < NUM_STRIPS; s++) {
    strips[s] = (uint16_t *)heap_caps_malloc(DISPLAY_W * STRIP_H * sizeof(uint16_t),
                                             MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!strips[s]) {
      Serial.println("ERR: strip alloc failed");
      while (true) delay(1000);
    }
  }
}

// ---------------- Sensor ----------------
bool waitForDataReady(uint32_t timeoutMs = 2500) {
  uint32_t startMs = millis();
  uint16_t statusReg = 0;

  while ((millis() - startMs) < timeoutMs) {
    if (MLX90640_I2CRead(MLX_ADDR, 0x8000, 1, &statusReg) == 0) {
      if (statusReg & 0x0008) return true;
    }
    delay(1);
  }
  return false;
}

// Returns the subpage (0 or 1), or -1 on error
int readOneSubpage() {
  {
    TIME_SCOPE(wait);
    if (!waitForDataReady()) {
      Serial.println("ERR: waitForDataReady timeout");
      return -1;
    }
  }

  int status;
  {
    TIME_SCOPE(read);
    status = MLX90640_GetFrameData(MLX_ADDR, frameBuf);
  }
  if (status != 0 && status != 1) {
    Serial.printf("ERR: GetFrameData status=%d\n", status);
    return -1;
  }

  {
    TIME_SCOPE(calc);
    float Ta = MLX90640_GetTa(frameBuf, &mlxParams);
    MLX90640_CalculateTo(frameBuf, &mlxParams, EMISSIVITY, Ta - TA_SHIFT, tempValues);
  }
  return status;
}

// True once both subpages have been read
bool getNewFrame() {
  uint8_t mask = 0;
  for (int attempt = 0; attempt < 6 && mask != 0x03; attempt++) {
    int sub = readOneSubpage();
    if (sub >= 0) mask |= (1U << sub);
  }
  return mask == 0x03;
}

// ---------------- Display ----------------
void display(const float *displayTemps) {
  {
    TIME_SCOPE(map);
    const int STEP = 2 * RATIO;                        // weight units per sensor pixel
    const float scale = (PALETTE_SIZE - 1) / (T_MAX - T_MIN);

    static int16_t idx[SENSOR_W * SENSOR_H];           // temperatures as palette indices
    for (int i = 0; i < SENSOR_W * SENSOR_H; i++)
      idx[i] = constrain((int)((displayTemps[i] - T_MIN) * scale), 0, PALETTE_SIZE - 1);
      
    for (int y = 0; y < DISPLAY_H; y++) {
      int py = constrain(2 * y - (RATIO - 1), 0, (SENSOR_H - 1) * STEP);
      int y0 = py / STEP, wy = py % STEP;
      int y1 = y0 + (y0 < SENSOR_H - 1);

      int32_t blended[SENSOR_W];                       // blend vertically once per line
      for (int j = 0; j < SENSOR_W; j++)
        blended[j] = idx[y0 * SENSOR_W + j] * (STEP - wy) + idx[y1 * SENSOR_W + j] * wy;

      uint16_t *row = &strips[y / STRIP_H][(y % STRIP_H) * DISPLAY_W];
      for (int x = 0; x < DISPLAY_W; x++) {
        int px = constrain(2 * x - (RATIO - 1), 0, (SENSOR_W - 1) * STEP);
        int x0 = px / STEP, wx = px % STEP;
        int x1 = x0 + (x0 < SENSOR_W - 1);
        row[x] = palette[(blended[x0] * (STEP - wx) + blended[x1] * wx) / (STEP * STEP)];
      }
    }
  }

  {
    TIME_SCOPE(spi);
    tft.startWrite();
    tft.setAddrWindow(0, 0, DISPLAY_W, DISPLAY_H);
    for (int s = 0; s < NUM_STRIPS; s++) {
      tft.writePixels(strips[s], DISPLAY_W * STRIP_H);
    }
    tft.endWrite();
  }
}

// ---------------- FreeRTOS Tasks ----------------
void sensorTask(void *params) {
  for(;;) {
    if(getNewFrame()) {
      xQueueOverwrite(frameQueue, tempValues);
      timingSensorFrameDone();
    }
    vTaskDelay(1);
  }
}

void displayTask(void *params) {
  static float displayTemps[SENSOR_W * SENSOR_H];
  for(;;) {
    if(xQueueReceive(frameQueue, displayTemps, portMAX_DELAY) == pdTRUE) {
      display(displayTemps);
      timingDisplayFrameDone();
    }
  }
}

// ---------------- Main ----------------
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(BOOT_BUTTON, INPUT_PULLUP);

  Wire.setBufferSize(1664);              // must be before Wire.begin
  Wire.begin(SDA_PIN, SCL_PIN, 400000);  // slower clock for the EEPROM

  Wire.beginTransmission(MLX_ADDR);
  uint8_t error = Wire.endTransmission();
  if (error == 0) {
    Serial.println("Camera connection verified");
  } else {
    Serial.printf("Camera connection failed. Error: %u\n", error);
  }

  uint16_t ee[832];
  int status = MLX90640_DumpEE(MLX_ADDR, ee);
  Wire.setClock(I2C_CLOCK_HZ);
  if (status != 0) {
    Serial.println("Failed to load MLX90640 system parameters");
  }
  if (MLX90640_ExtractParameters(ee, &mlxParams) != 0) {
    Serial.println("Parameter extraction failed");
  }
  MLX90640_SetRefreshRate(MLX_ADDR, REFRESH_RATE_CODE);

  tft.init(240, 320);
  tft.invertDisplay(false);
  tft.setSPISpeed(40000000);
  tft.setRotation(1);

  mc.begin(tempArray, colours);
  for (int k = 0; k < PALETTE_SIZE; k++) {
    palette[k] = mc.map2_565(T_MIN + k * (T_MAX - T_MIN) / (PALETTE_SIZE - 1));
  }
  allocateStrips();

  testColors();

  // Start the tasks last, once all the hardware and buffers are ready
  frameQueue = xQueueCreate(1, sizeof(tempValues));
  if (frameQueue == NULL) {
    Serial.println("ERR: queue create failed");
    while (true) delay(1000);
  }
  xTaskCreatePinnedToCore(displayTask, "DisplayTask", 8192, NULL, 1, &DisplayTaskHandle, 0);
  xTaskCreatePinnedToCore(sensorTask, "SensorTask", 8192, NULL, 2, &SensorTaskHandle, 1);
}

void loop() {
  vTaskDelete(nullptr);
}
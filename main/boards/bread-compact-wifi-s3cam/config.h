#ifndef CONFIG_H
#define CONFIG_H

#include <driver/gpio.h>

// ==========================================
// Board & Display Configuration
// ==========================================
#define BOARD_NAME              "bread-compact-wifi-s3cam"
#define DISPLAY_WIDTH           240
#define DISPLAY_HEIGHT          240
#define DISPLAY_SWAP_XY         false
#define DISPLAY_MIRROR_X        false
#define DISPLAY_MIRROR_Y        false
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false

// ==========================================
// 1. DRV8833 Motor Driver (N20 Motors x2)
// ==========================================
#define MOTOR_STBY_PIN          GPIO_NUM_4
#define MOTOR_AIN1_PIN          GPIO_NUM_5
#define MOTOR_AIN2_PIN          GPIO_NUM_6
#define MOTOR_BIN1_PIN          GPIO_NUM_7
#define MOTOR_BIN2_PIN          GPIO_NUM_15

// ==========================================
// 2. Sensors (Ultrasonic + IR + Radar + Touch)
// Touch & Radar kept NC until wired to avoid false triggers
// ==========================================
#define SENSOR_US_TRIG_PIN      GPIO_NUM_16
#define SENSOR_US_ECHO_PIN      GPIO_NUM_17
#define SENSOR_IR_PIN           GPIO_NUM_18
#define SENSOR_RADAR_PIN        GPIO_NUM_NC
#define SENSOR_TOUCH_PIN        GPIO_NUM_NC
#define SENSOR_CHAT_TOUCH_PIN   GPIO_NUM_NC

// ==========================================
// 3. 1.54" TFT IPS LCD (ST7789 - SPI)
// ==========================================
#define DISPLAY_MOSI_PIN        GPIO_NUM_11   // SDA
#define DISPLAY_CLK_PIN         GPIO_NUM_12   // SCL
#define DISPLAY_CS_PIN          GPIO_NUM_10   // CS
#define DISPLAY_DC_PIN          GPIO_NUM_13   // DC
#define DISPLAY_RST_PIN         GPIO_NUM_14   // RES
#define DISPLAY_BACKLIGHT_PIN   GPIO_NUM_21   // BLK

// ==========================================
// 4. Audio Codec (I2S - MAX98357 + INMP441)
// ==========================================
#define AUDIO_I2S_METHOD_SIMPLEX
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 16000

#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_41   // BCLK
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_42   // LRC / WS
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_38   // DIN

#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_40   // SCK
#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_47   // WS
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_48   // SD

// ==========================================
// 5. Camera (OV3660), Flash & SD Card (SPI)
// Kept NC while GPIO48 is used for Mic SD
// (Avoid GPIO35-37 used by Octal PSRAM on N16R8).
// ==========================================
#define CAMERA_PIN_PWDN         GPIO_NUM_NC
#define CAMERA_PIN_RESET        GPIO_NUM_NC
#define CAMERA_PIN_XCLK         GPIO_NUM_NC
#define CAMERA_PIN_SIOD         GPIO_NUM_NC
#define CAMERA_PIN_SIOC         GPIO_NUM_NC
#define CAMERA_PIN_Y9           GPIO_NUM_NC
#define CAMERA_PIN_Y8           GPIO_NUM_NC
#define CAMERA_PIN_Y7           GPIO_NUM_NC
#define CAMERA_PIN_Y6           GPIO_NUM_NC
#define CAMERA_PIN_Y5           GPIO_NUM_NC
#define CAMERA_PIN_Y4           GPIO_NUM_NC
#define CAMERA_PIN_Y3           GPIO_NUM_NC
#define CAMERA_PIN_Y2           GPIO_NUM_NC
#define CAMERA_PIN_VSYNC        GPIO_NUM_NC
#define CAMERA_PIN_HREF         GPIO_NUM_NC
#define CAMERA_PIN_PCLK         GPIO_NUM_NC

#define CAMERA_PIN_D0           CAMERA_PIN_Y2
#define CAMERA_PIN_D1           CAMERA_PIN_Y3
#define CAMERA_PIN_D2           CAMERA_PIN_Y4
#define CAMERA_PIN_D3           CAMERA_PIN_Y5
#define CAMERA_PIN_D4           CAMERA_PIN_Y6
#define CAMERA_PIN_D5           CAMERA_PIN_Y7
#define CAMERA_PIN_D6           CAMERA_PIN_Y8
#define CAMERA_PIN_D7           CAMERA_PIN_Y9

#define CAMERA_FLASH_PIN        GPIO_NUM_NC
#define SD_CARD_CS_PIN          GPIO_NUM_NC

// ==========================================
// 6. Boot Button
// ==========================================
#define BOOT_BUTTON_GPIO        GPIO_NUM_0

#endif // CONFIG_H

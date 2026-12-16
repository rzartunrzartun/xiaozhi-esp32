#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <driver/gpio.h>

// 1. Audio (I2S Mic - INMP441 & Amp - MAX98357A)
#define AUDIO_INPUT_SAMPLE_RATE     16000
#define AUDIO_OUTPUT_SAMPLE_RATE    24000

#define AUDIO_I2S_METHOD_SIMPLEX

#ifdef AUDIO_I2S_METHOD_SIMPLEX
#define AUDIO_I2S_MIC_GPIO_WS       GPIO_NUM_42
#define AUDIO_I2S_MIC_GPIO_SCK      GPIO_NUM_41
#define AUDIO_I2S_MIC_GPIO_DIN      GPIO_NUM_2

#define AUDIO_I2S_SPK_GPIO_DOUT     GPIO_NUM_40
#define AUDIO_I2S_SPK_GPIO_BCLK     GPIO_NUM_38
#define AUDIO_I2S_SPK_GPIO_LRCK     GPIO_NUM_39
#else
#define AUDIO_I2S_GPIO_WS           GPIO_NUM_42
#define AUDIO_I2S_GPIO_BCLK         GPIO_NUM_41
#define AUDIO_I2S_GPIO_DIN          GPIO_NUM_2
#define AUDIO_I2S_GPIO_DOUT         GPIO_NUM_40
#endif

// 2. Button & LED
#define BOOT_BUTTON_GPIO            GPIO_NUM_0
#define BUILTIN_LED_GPIO            GPIO_NUM_NC

// 3. SPI LCD Display (ST7789 1.54" 240x240)
// Display RST နှင့် BL ကို 3.3V မှာ တိုက်ရိုက်ချိတ်ပါ
#define DISPLAY_MOSI_PIN            GPIO_NUM_47
#define DISPLAY_CLK_PIN             GPIO_NUM_21
#define DISPLAY_CS_PIN              GPIO_NUM_45
#define DISPLAY_DC_PIN              GPIO_NUM_48
#define DISPLAY_RST_PIN             GPIO_NUM_NC
#define DISPLAY_BACKLIGHT_PIN       GPIO_NUM_NC
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false

#define DISPLAY_WIDTH               240
#define DISPLAY_HEIGHT              240
#define DISPLAY_SWAP_XY             false
#define DISPLAY_MIRROR_X            false
#define DISPLAY_MIRROR_Y            false

// 4. TB6612FNG Motor Driver
// STBY, PWMA, PWMB -> 3.3V | VM -> Motor Battery (+) | GND -> Common GND
#define MOTOR_STBY_PIN              GPIO_NUM_NC
#define MOTOR_AIN1_PIN              GPIO_NUM_1
#define MOTOR_AIN2_PIN              GPIO_NUM_3
#define MOTOR_BIN1_PIN              GPIO_NUM_46
#define MOTOR_BIN2_PIN              GPIO_NUM_14

// 5. Sensors (Camera ဖြုတ်ထားလျှင် 8, 9, 10, 18 လွတ်သည်၊ Built-in Camera သုံးလျှင် NC ထားပါ)
#define SENSOR_IR_PIN               GPIO_NUM_NC
#define SENSOR_US_TRIG_PIN          GPIO_NUM_NC
#define SENSOR_US_ECHO_PIN          GPIO_NUM_NC
#define SENSOR_RADAR_PIN            GPIO_NUM_NC

// 6. Camera (ESP32-S3-CAM N16R8 Standard DVP Pins)
#define CAMERA_PIN_PWDN             GPIO_NUM_NC
#define CAMERA_PIN_RESET            GPIO_NUM_NC
#define CAMERA_PIN_XCLK             GPIO_NUM_15
#define CAMERA_PIN_SIOD             GPIO_NUM_4
#define CAMERA_PIN_SIOC             GPIO_NUM_5

#define CAMERA_PIN_D7               GPIO_NUM_16
#define CAMERA_PIN_D6               GPIO_NUM_17
#define CAMERA_PIN_D5               GPIO_NUM_18
#define CAMERA_PIN_D4               GPIO_NUM_12
#define CAMERA_PIN_D3               GPIO_NUM_10
#define CAMERA_PIN_D2               GPIO_NUM_8
#define CAMERA_PIN_D1               GPIO_NUM_9
#define CAMERA_PIN_D0               GPIO_NUM_11

#define CAMERA_PIN_VSYNC            GPIO_NUM_6
#define CAMERA_PIN_HREF             GPIO_NUM_7
#define CAMERA_PIN_PCLK             GPIO_NUM_13

#define XCLK_FREQ_HZ                20000000

#endif // BOARD_CONFIG_H
#ifndef CONFIG_H
#define CONFIG_H

#include <driver/gpio.h>

#define BOARD_NAME              "bread-compact-wifi-s3cam"
#define DISPLAY_WIDTH           240
#define DISPLAY_HEIGHT          240
#define DISPLAY_SWAP_XY         false
#define DISPLAY_MIRROR_X        false
#define DISPLAY_MIRROR_Y        false
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false

// 1. Motor Driver (DRV8833)
#define MOTOR_STBY_PIN          GPIO_NUM_47
#define MOTOR_AIN1_PIN          GPIO_NUM_41
#define MOTOR_AIN2_PIN          GPIO_NUM_42
#define MOTOR_BIN1_PIN          GPIO_NUM_45
#define MOTOR_BIN2_PIN          GPIO_NUM_46

// 2. Sensors (US + IR + Radar + Touch)
#define SENSOR_US_TRIG_PIN      GPIO_NUM_1
#define SENSOR_US_ECHO_PIN      GPIO_NUM_2
#define SENSOR_IR_PIN           GPIO_NUM_18
#define SENSOR_RADAR_PIN        GPIO_NUM_8
#define SENSOR_TOUCH_PIN        GPIO_NUM_9
#define SENSOR_CHAT_TOUCH_PIN   GPIO_NUM_3

// 3. Display (Swap-on-boot: 1.54" TFT SPI <-> 0.96" OLED I2C)
#define DISPLAY_MOSI_PIN        GPIO_NUM_11
#define DISPLAY_CLK_PIN         GPIO_NUM_12
#define DISPLAY_CS_PIN          GPIO_NUM_10
#define DISPLAY_DC_PIN          GPIO_NUM_13
#define DISPLAY_RST_PIN         GPIO_NUM_14
#define DISPLAY_BACKLIGHT_PIN   GPIO_NUM_21

#define OLED_I2C_SDA_PIN        DISPLAY_MOSI_PIN   // GPIO 11 (TFT ဖြုတ်ထားချိန်)
#define OLED_I2C_SCL_PIN        DISPLAY_CLK_PIN    // GPIO 12 (TFT ဖြုတ်ထားချိန်)
#define OLED_I2C_ADDR           0x3C               // 0x78 jumper -> 7-bit 0x3C

// 4. Audio Codec (I2S - MAX98357A + INMP441, GPIO 48 unused)
#define AUDIO_I2S_METHOD_SIMPLEX
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 16000

#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_15
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_16
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_7

#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_5
#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_4
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_6

// 5. Camera, Flash & SD Card (NC / မချိတ်ရ, GPIO 48 unused)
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

// 6. Boot Button
#define BOOT_BUTTON_GPIO        GPIO_NUM_0

#endif // CONFIG_H

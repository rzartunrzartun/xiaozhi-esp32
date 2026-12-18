#include "wifi_board.h"
#include "config.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "led/single_led.h"
#include "mcp_server.h"
#include "assets/lang_config.h"

#include <driver/gpio.h>
#include <driver/sdspi_host.h>
#include <driver/spi_common.h>
#include <esp_camera.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_http_server.h>
#include <esp_netif.h>
#include <esp_vfs_fat.h>
#include <esp_wifi.h>
#include <sdmmc_cmd.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <string>

#define TAG "CompactWifiBoardS3Cam"
#define SD_MOUNT_POINT "/sdcard"

#ifndef SENSOR_TOUCH_PIN
#define SENSOR_TOUCH_PIN GPIO_NUM_NC
#endif

#ifndef SENSOR_CHAT_TOUCH_PIN
#define SENSOR_CHAT_TOUCH_PIN GPIO_NUM_NC
#endif

#ifndef SENSOR_RADAR_PIN
#define SENSOR_RADAR_PIN GPIO_NUM_NC
#endif

#ifndef CAMERA_FLASH_PIN
#define CAMERA_FLASH_PIN GPIO_NUM_NC
#endif

#ifndef SD_CARD_CS_PIN
#define SD_CARD_CS_PIN GPIO_NUM_NC
#endif

class CompactWifiBoardS3Cam : public WifiBoard {
private:
    Button boot_button_;
    LcdDisplay* display_ = nullptr;
    httpd_handle_t server_ = nullptr;
    TaskHandle_t auto_drive_task_ = nullptr;
    sdmmc_card_t* sd_card_ = nullptr;
    bool services_started_ = false;
    bool camera_ready_ = false;
    bool sd_ready_ = false;
    int capture_index_ = 0;

    volatile bool flash_enabled_ = false;
    volatile bool motor_power_enabled_ = false;
    volatile bool auto_drive_enabled_ = false;
    volatile int current_speed_ = 180;
    volatile int64_t last_manual_cmd_us_ = 0;
    char last_status_[64] = "Idle";

    static inline bool IsValidGpio(gpio_num_t pin) {
        return pin != GPIO_NUM_NC && pin >= GPIO_NUM_0 && GPIO_IS_VALID_GPIO(pin);
    }

    static inline uint64_t GpioMask(gpio_num_t pin) {
        if (!IsValidGpio(pin)) {
            return 0ULL;
        }
        return (1ULL << static_cast<int>(pin));
    }

    static inline void SafeGpioSet(gpio_num_t pin, int level) {
        if (IsValidGpio(pin)) {
            gpio_set_level(pin, level);
        }
    }

    void MarkManualCommand() {
        last_manual_cmd_us_ = esp_timer_get_time();
    }

    std::string GetLocalIpString() {
        esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (!netif) {
            return "0.0.0.0";
        }
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(netif, &ip_info) != ESP_OK || ip_info.ip.addr == 0) {
            return "0.0.0.0";
        }
        char buf[32];
        snprintf(buf, sizeof(buf), IPSTR, IP2STR(&ip_info.ip));
        return std::string(buf);
    }

    void InitFlashPin() {
        flash_enabled_ = false;
        if (!IsValidGpio(CAMERA_FLASH_PIN)) {
            return;
        }
        SafeGpioSet(CAMERA_FLASH_PIN, 0);
        gpio_config_t conf = {};
        conf.pin_bit_mask = GpioMask(CAMERA_FLASH_PIN);
        conf.mode = GPIO_MODE_OUTPUT;
        conf.pull_up_en = GPIO_PULLUP_DISABLE;
        conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
        conf.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&conf);
        SafeGpioSet(CAMERA_FLASH_PIN, 0);
        flash_enabled_ = false;
    }

    void InitMicPinGuard() {
        if (IsValidGpio(AUDIO_I2S_MIC_GPIO_DIN)) {
            gpio_config_t mic_conf = {};
            mic_conf.pin_bit_mask = GpioMask(AUDIO_I2S_MIC_GPIO_DIN);
            mic_conf.mode = GPIO_MODE_INPUT;
            mic_conf.pull_up_en = GPIO_PULLUP_DISABLE;
            mic_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
            mic_conf.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&mic_conf);
        }
    }

    void SetFlashEnabled(bool enabled) {
        (void)enabled;
        flash_enabled_ = false;
        if (IsValidGpio(CAMERA_FLASH_PIN)) {
            SafeGpioSet(CAMERA_FLASH_PIN, 0);
        }
        snprintf(last_status_, sizeof(last_status_), "Flash OFF");
    }

    void InitSdCard() {
        sd_ready_ = false;
        if (!IsValidGpio(SD_CARD_CS_PIN) || !IsValidGpio(DISPLAY_MOSI_PIN) || !IsValidGpio(DISPLAY_CLK_PIN)) {
            ESP_LOGI(TAG, "SD card CS pin not set; skipping SD mount");
            return;
        }

        esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
        mount_config.format_if_mount_failed = false;
        mount_config.max_files = 4;
        mount_config.allocation_unit_size = 16 * 1024;

        sdmmc_host_t host = SDSPI_HOST_DEFAULT();
        host.slot = SPI2_HOST;

        sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
        slot_config.gpio_cs = SD_CARD_CS_PIN;
        slot_config.host_id = static_cast<spi_host_device_t>(host.slot);

        esp_err_t ret = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config, &mount_config, &sd_card_);
        if (ret == ESP_OK) {
            sd_ready_ = true;
            ESP_LOGI(TAG, "SD card mounted at %s", SD_MOUNT_POINT);
        } else {
            sd_ready_ = false;
            ESP_LOGW(TAG, "SD card mount skipped/failed: 0x%x", ret);
        }
    }

    void SaveSnapshotToSdIfReady(const camera_fb_t* fb) {
        if (!sd_ready_ || fb == nullptr || fb->buf == nullptr || fb->len == 0) {
            return;
        }
        capture_index_++;
        char path[64];
        snprintf(path, sizeof(path), "%s/cap_%04d.jpg", SD_MOUNT_POINT, capture_index_);
        FILE* f = fopen(path, "wb");
        if (f != nullptr) {
            fwrite(fb->buf, 1, fb->len, f);
            fclose(f);
        }
    }

    bool HasRequiredCameraPins() {
#if defined(CAMERA_PIN_D0) && defined(CAMERA_PIN_D1) && defined(CAMERA_PIN_D2) && \
    defined(CAMERA_PIN_D3) && defined(CAMERA_PIN_D4) && defined(CAMERA_PIN_D5) && \
    defined(CAMERA_PIN_D6) && defined(CAMERA_PIN_D7) && defined(CAMERA_PIN_XCLK) && \
    defined(CAMERA_PIN_PCLK) && defined(CAMERA_PIN_VSYNC) && defined(CAMERA_PIN_HREF) && \
    defined(CAMERA_PIN_SIOD) && defined(CAMERA_PIN_SIOC)
        return IsValidGpio(CAMERA_PIN_D0) && IsValidGpio(CAMERA_PIN_D1) &&
               IsValidGpio(CAMERA_PIN_D2) && IsValidGpio(CAMERA_PIN_D3) &&
               IsValidGpio(CAMERA_PIN_D4) && IsValidGpio(CAMERA_PIN_D5) &&
               IsValidGpio(CAMERA_PIN_D6) && IsValidGpio(CAMERA_PIN_D7) &&
               IsValidGpio(CAMERA_PIN_XCLK) && IsValidGpio(CAMERA_PIN_PCLK) &&
               IsValidGpio(CAMERA_PIN_VSYNC) && IsValidGpio(CAMERA_PIN_HREF) &&
               IsValidGpio(CAMERA_PIN_SIOD) && IsValidGpio(CAMERA_PIN_SIOC);
#else
        return false;
#endif
    }

    void InitCamera() {
        camera_ready_ = false;
        if (!HasRequiredCameraPins()) {
            ESP_LOGW(TAG, "Camera pins not assigned in config.h; keeping camera safely disabled");
            SafeGpioSet(CAMERA_FLASH_PIN, 0);
            return;
        }

#if defined(CAMERA_PIN_D0) && defined(CAMERA_PIN_XCLK)
        camera_config_t config = {};
        config.ledc_channel = LEDC_CHANNEL_1;
        config.ledc_timer = LEDC_TIMER_1;
        config.pin_d0 = CAMERA_PIN_D0;
        config.pin_d1 = CAMERA_PIN_D1;
        config.pin_d2 = CAMERA_PIN_D2;
        config.pin_d3 = CAMERA_PIN_D3;
        config.pin_d4 = CAMERA_PIN_D4;
        config.pin_d5 = CAMERA_PIN_D5;
        config.pin_d6 = CAMERA_PIN_D6;
        config.pin_d7 = CAMERA_PIN_D7;
        config.pin_xclk = CAMERA_PIN_XCLK;
        config.pin_pclk = CAMERA_PIN_PCLK;
        config.pin_vsync = CAMERA_PIN_VSYNC;
        config.pin_href = CAMERA_PIN_HREF;
        config.pin_sccb_sda = CAMERA_PIN_SIOD;
        config.pin_sccb_scl = CAMERA_PIN_SIOC;
        config.pin_pwdn = CAMERA_PIN_PWDN;
        config.pin_reset = CAMERA_PIN_RESET;
        config.xclk_freq_hz = 20000000;
        config.pixel_format = PIXFORMAT_JPEG;
        config.frame_size = FRAMESIZE_QVGA;
        config.jpeg_quality = 14;
        config.fb_count = 2;
        config.fb_location = CAMERA_FB_IN_PSRAM;
        config.grab_mode = CAMERA_GRAB_LATEST;

        esp_err_t err = esp_camera_init(&config);
        if (err == ESP_OK) {
            camera_ready_ = true;
            sensor_t* s = esp_camera_sensor_get();
            if (s != nullptr && s->id.PID == OV3660_PID) {
                s->set_vflip(s, 1);
                s->set_brightness(s, 1);
                s->set_saturation(s, -2);
            }
            ESP_LOGI(TAG, "Camera initialized successfully");
        } else {
            camera_ready_ = false;
            ESP_LOGW(TAG, "Camera init failed: 0x%x", err);
        }
#endif
        SafeGpioSet(CAMERA_FLASH_PIN, 0);
        flash_enabled_ = false;
    }

    void SetMotorSystemEnabled(bool enabled) {
        motor_power_enabled_ = enabled;
        if (!enabled) {
            auto_drive_enabled_ = false;
            SafeGpioSet(MOTOR_AIN1_PIN, 0);
            SafeGpioSet(MOTOR_AIN2_PIN, 0);
            SafeGpioSet(MOTOR_BIN1_PIN, 0);
            SafeGpioSet(MOTOR_BIN2_PIN, 0);
            SafeGpioSet(MOTOR_STBY_PIN, 0);
            snprintf(last_status_, sizeof(last_status_), "Motor OFF");
        } else {
            SafeGpioSet(MOTOR_STBY_PIN, 1);
            SafeGpioSet(MOTOR_AIN1_PIN, 0);
            SafeGpioSet(MOTOR_AIN2_PIN, 0);
            SafeGpioSet(MOTOR_BIN1_PIN, 0);
            SafeGpioSet(MOTOR_BIN2_PIN, 0);
            snprintf(last_status_, sizeof(last_status_), "Motor ON (Ready)");
        }
    }

    void MotorStop() {
        if (!motor_power_enabled_) {
            SafeGpioSet(MOTOR_AIN1_PIN, 0);
            SafeGpioSet(MOTOR_AIN2_PIN, 0);
            SafeGpioSet(MOTOR_BIN1_PIN, 0);
            SafeGpioSet(MOTOR_BIN2_PIN, 0);
            SafeGpioSet(MOTOR_STBY_PIN, 0);
            snprintf(last_status_, sizeof(last_status_), "Motor OFF");
            return;
        }
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        if (!auto_drive_enabled_) {
            snprintf(last_status_, sizeof(last_status_), "Stopped");
        }
    }

    void MotorForward() {
        if (!motor_power_enabled_) {
            snprintf(last_status_, sizeof(last_status_), "Motor OFF");
            return;
        }
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 1);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 1);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Forward" : "Forward");
    }

    void MotorBackward() {
        if (!motor_power_enabled_) {
            snprintf(last_status_, sizeof(last_status_), "Motor OFF");
            return;
        }
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 1);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 1);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Backward" : "Backward");
    }

    void MotorTurnLeft() {
        if (!motor_power_enabled_) {
            snprintf(last_status_, sizeof(last_status_), "Motor OFF");
            return;
        }
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 1);
        SafeGpioSet(MOTOR_BIN1_PIN, 1);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Left" : "Turn Left");
    }

    void MotorTurnRight() {
        if (!motor_power_enabled_) {
            snprintf(last_status_, sizeof(last_status_), "Motor OFF");
            return;
        }
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 1);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 1);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Right" : "Turn Right");
    }

    float ReadUltrasonicCm() {
        if (!IsValidGpio(SENSOR_US_TRIG_PIN) || !IsValidGpio(SENSOR_US_ECHO_PIN)) {
            return 999.0f;
        }

        gpio_set_level(SENSOR_US_TRIG_PIN, 0);
        esp_rom_delay_us(2);
        gpio_set_level(SENSOR_US_TRIG_PIN, 1);
        esp_rom_delay_us(10);
        gpio_set_level(SENSOR_US_TRIG_PIN, 0);

        int64_t start_wait = esp_timer_get_time();
        while (gpio_get_level(SENSOR_US_ECHO_PIN) == 0) {
            if ((esp_timer_get_time() - start_wait) > 30000) {
                return 999.0f;
            }
        }

        int64_t echo_start = esp_timer_get_time();
        while (gpio_get_level(SENSOR_US_ECHO_PIN) == 1) {
            if ((esp_timer_get_time() - echo_start) > 30000) {
                return 999.0f;
            }
        }

        int64_t duration_us = esp_timer_get_time() - echo_start;
        return (duration_us * 0.0343f) / 2.0f;
    }

    bool IsIrObstacleDetected() {
        if (!IsValidGpio(SENSOR_IR_PIN)) {
            return false;
        }
        return gpio_get_level(SENSOR_IR_PIN) == 0;
    }

    bool IsRadarMotionDetected() {
        if (!IsValidGpio(SENSOR_RADAR_PIN)) {
            return false;
        }
        return gpio_get_level(SENSOR_RADAR_PIN) == 1;
    }

    bool IsTouchPressed() {
        if (!IsValidGpio(SENSOR_TOUCH_PIN)) {
            return false;
        }
        return gpio_get_level(SENSOR_TOUCH_PIN) == 1;
    }

    bool IsChatTouchPressed() {
        if (!IsValidGpio(SENSOR_CHAT_TOUCH_PIN)) {
            return false;
        }
        return gpio_get_level(SENSOR_CHAT_TOUCH_PIN) == 1;
    }

    void StartNetworkServicesIfReady() {
        if (services_started_) {
            return;
        }
        std::string ip = GetLocalIpString();
        if (ip == "0.0.0.0") {
            return;
        }
        services_started_ = true;
        RegisterMcpTools();
        StartWebServer();
    }

    static void AutoDriveTask(void* arg) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(arg);
        bool chat_touch_prev = false;

        while (true) {
            self->StartNetworkServicesIfReady();

            if (IsValidGpio(SENSOR_CHAT_TOUCH_PIN)) {
                bool chat_touch_now = self->IsChatTouchPressed();
                if (chat_touch_now && !chat_touch_prev) {
                    Application::GetInstance().ToggleChatState();
                    vTaskDelay(pdMS_TO_TICKS(200));
                }
                chat_touch_prev = chat_touch_now;
            }

            if (!self->auto_drive_enabled_) {
                if (self->last_manual_cmd_us_ > 0 &&
                    (esp_timer_get_time() - self->last_manual_cmd_us_) > 2000000LL) {
                    self->MotorStop();
                    self->last_manual_cmd_us_ = 0;
                }
                vTaskDelay(pdMS_TO_TICKS(150));
            } else {
                if (!self->motor_power_enabled_) {
                    self->SetMotorSystemEnabled(true);
                }

                float dist_cm = self->ReadUltrasonicCm();
                bool ir_blocked = self->IsIrObstacleDetected();
                bool has_valid_us = (dist_cm > 2.0f && dist_cm < 20.0f);

                if (ir_blocked || has_valid_us) {
                    self->MotorStop();
                    vTaskDelay(pdMS_TO_TICKS(150));
                    if (!self->auto_drive_enabled_) continue;
                    self->MotorBackward();
                    vTaskDelay(pdMS_TO_TICKS(350));
                    if (!self->auto_drive_enabled_) continue;
                    self->MotorTurnRight();
                    vTaskDelay(pdMS_TO_TICKS(400));
                    self->MotorStop();
                } else {
                    self->MotorForward();
                }
                vTaskDelay(pdMS_TO_TICKS(120));
            }
        }
    }

    void InitRobotPins() {
        auto_drive_enabled_ = false;
        motor_power_enabled_ = false;
        last_manual_cmd_us_ = 0;

        SafeGpioSet(MOTOR_STBY_PIN, 0);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        SafeGpioSet(SENSOR_US_TRIG_PIN, 0);

        uint64_t out_mask = 0;
        out_mask |= GpioMask(MOTOR_STBY_PIN);
        out_mask |= GpioMask(MOTOR_AIN1_PIN);
        out_mask |= GpioMask(MOTOR_AIN2_PIN);
        out_mask |= GpioMask(MOTOR_BIN1_PIN);
        out_mask |= GpioMask(MOTOR_BIN2_PIN);
        out_mask |= GpioMask(SENSOR_US_TRIG_PIN);

        if (out_mask != 0) {
            gpio_config_t out_conf = {};
            out_conf.pin_bit_mask = out_mask;
            out_conf.mode = GPIO_MODE_OUTPUT;
            out_conf.pull_up_en = GPIO_PULLUP_DISABLE;
            out_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            out_conf.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&out_conf);
        }

        SafeGpioSet(MOTOR_STBY_PIN, 0);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);

        uint64_t in_mask = 0;
        in_mask |= GpioMask(SENSOR_IR_PIN);
        in_mask |= GpioMask(SENSOR_US_ECHO_PIN);
        in_mask |= GpioMask(SENSOR_RADAR_PIN);
        in_mask |= GpioMask(SENSOR_TOUCH_PIN);
        in_mask |= GpioMask(SENSOR_CHAT_TOUCH_PIN);

        if (in_mask != 0) {
            gpio_config_t in_conf = {};
            in_conf.pin_bit_mask = in_mask;
            in_conf.mode = GPIO_MODE_INPUT;
            in_conf.pull_up_en = GPIO_PULLUP_DISABLE;
            in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            in_conf.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&in_conf);
        }

        xTaskCreate(AutoDriveTask, "auto_drive", 4096, this, 2, &auto_drive_task_);
    }

    static esp_err_t RootGetHandler(httpd_req_t* req) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(req->user_ctx);
        float dist_cm = self->ReadUltrasonicCm();
        bool ir = self->IsIrObstacleDetected();
        bool radar = self->IsRadarMotionDetected();
        bool touch = self->IsTouchPressed();
        bool chat_touch = self->IsChatTouchPressed();

        char* html = static_cast<char*>(malloc(4096));
        if (!html) {
            return ESP_ERR_NO_MEM;
        }

        snprintf(html, 4096,
            "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>ESP32-S3 Robot Control</title>"
            "<style>"
            "body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:12px;}"
            "button{padding:12px 18px;margin:4px;font-size:15px;border:none;border-radius:8px;background:#2b2f3a;color:#fff;}"
            "button:active{background:#00a86b;}"
            ".on{background:#1e8449;}"
            ".off{background:#c0392b;}"
            ".cam{width:320px;max-width:95vw;height:240px;background:#000;border:1px solid #333;border-radius:8px;object-fit:contain;margin-top:8px;}"
            "</style></head><body>"
            "<h3>ESP32-S3 Robot Control</h3>"
            "<p>Flash: <b id='fstat'>%s</b> | Motor: <b id='mstat'>%s</b> | Status: <b id='st'>%s</b></p>"
            "<p>Auto: <b id='astat'>%s</b> | Cam: <b>%s</b> | SD: <b>%s</b> | US: <b>%.1f cm</b></p>"
            "<p>IR: <b>%s</b> | Radar: <b>%s</b> | StopTouch: <b>%s</b> | ChatTouch: <b>%s</b></p>"
            "<div>"
            "<button class='on' onclick=\"cmd('flash=on')\">Flash ON</button>"
            "<button class='off' onclick=\"cmd('flash=off')\">Flash OFF</button>"
            "</div>"
            "<div>"
            "<button class='on' onclick=\"cmd('motor=on')\">Motor ON</button>"
            "<button class='off' onclick=\"cmd('motor=off')\">Motor OFF</button>"
            "</div><br>"
            "<div><img id='cam' class='cam' src='/capture' alt='Camera'></div>"
            "<div>"
            "<button onclick='snap()'>Capture</button>"
            "<button id='liveBtn' onclick='toggleLive()'>Live ON</button>"
            "</div><br>"
            "<div><button onclick=\"cmd('go=fwd')\">Forward</button></div>"
            "<div>"
            "<button onclick=\"cmd('go=left')\">Left</button>"
            "<button class='off' onclick=\"cmd('go=stop')\">Stop</button>"
            "<button onclick=\"cmd('go=right')\">Right</button>"
            "</div>"
            "<div><button onclick=\"cmd('go=back')\">Backward</button></div><br>"
            "<div>"
            "<button onclick=\"cmd('auto=1')\">Auto ON</button>"
            "<button onclick=\"cmd('auto=0')\">Auto OFF</button>"
            "</div>"
            "<script>"
            "let timer=null;"
            "function cmd(q){fetch('/cmd?'+q).then(r=>r.text()).then(t=>{"
            "document.getElementById('st').innerText=t;"
            "if(q==='flash=on')document.getElementById('fstat').innerText='OFF';"
            "if(q==='flash=off')document.getElementById('fstat').innerText='OFF';"
            "if(q==='motor=on')document.getElementById('mstat').innerText='ON';"
            "if(q==='motor=off'){document.getElementById('mstat').innerText='OFF';document.getElementById('astat').innerText='OFF';}"
            "if(q==='auto=1'){document.getElementById('astat').innerText='ON';document.getElementById('mstat').innerText='ON';}"
            "if(q==='auto=0')document.getElementById('astat').innerText='OFF';"
            "});}"
            "function snap(){document.getElementById('cam').src='/capture?t='+Date.now();}"
            "function toggleLive(){"
            "const b=document.getElementById('liveBtn');"
            "if(timer){clearInterval(timer);timer=null;b.innerText='Live ON';}"
            "else{snap();timer=setInterval(snap,600);b.innerText='Live OFF';}"
            "}"
            "</script></body></html>",
            self->flash_enabled_ ? "ON" : "OFF",
            self->motor_power_enabled_ ? "ON" : "OFF",
            self->last_status_,
            self->auto_drive_enabled_ ? "ON" : "OFF",
            self->camera_ready_ ? "READY" : "OFF",
            self->sd_ready_ ? "READY" : "OFF",
            dist_cm,
            ir ? "BLOCK" : "CLEAR",
            radar ? "MOTION" : "NONE",
            touch ? "TOUCHED" : "IDLE",
            chat_touch ? "TOUCHED" : "IDLE");

        httpd_resp_set_type(req, "text/html");
        esp_err_t err = httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
        free(html);
        return err;
    }

    static esp_err_t CaptureGetHandler(httpd_req_t* req) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(req->user_ctx);
        if (!self->camera_ready_) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera not initialized");
            return ESP_FAIL;
        }

        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera capture failed");
            return ESP_FAIL;
        }

        self->SaveSnapshotToSdIfReady(fb);

        httpd_resp_set_type(req, "image/jpeg");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
        esp_err_t res = httpd_resp_send(req, reinterpret_cast<const char*>(fb->buf), fb->len);
        esp_camera_fb_return(fb);
        return res;
    }

    static esp_err_t CmdGetHandler(httpd_req_t* req) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(req->user_ctx);
        char query[128] = {0};
        if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
            char val[32] = {0};
            if (httpd_query_key_value(query, "flash", val, sizeof(val)) == ESP_OK) {
                if (strcmp(val, "on") == 0 || strcmp(val, "1") == 0) {
                    self->SetFlashEnabled(true);
                } else if (strcmp(val, "off") == 0 || strcmp(val, "0") == 0) {
                    self->SetFlashEnabled(false);
                }
            }
            if (httpd_query_key_value(query, "motor", val, sizeof(val)) == ESP_OK) {
                if (strcmp(val, "on") == 0 || strcmp(val, "1") == 0) {
                    self->SetMotorSystemEnabled(true);
                } else if (strcmp(val, "off") == 0 || strcmp(val, "0") == 0) {
                    self->SetMotorSystemEnabled(false);
                }
            }
            if (httpd_query_key_value(query, "auto", val, sizeof(val)) == ESP_OK) {
                if (strcmp(val, "1") == 0) {
                    if (!self->motor_power_enabled_) {
                        self->SetMotorSystemEnabled(true);
                    }
                    self->auto_drive_enabled_ = true;
                    snprintf(self->last_status_, sizeof(self->last_status_), "Auto ON");
                } else {
                    self->auto_drive_enabled_ = false;
                    self->MotorStop();
                    snprintf(self->last_status_, sizeof(self->last_status_), "Auto OFF");
                }
            }
            if (httpd_query_key_value(query, "go", val, sizeof(val)) == ESP_OK) {
                self->auto_drive_enabled_ = false;
                if (!self->motor_power_enabled_) {
                    self->SetMotorSystemEnabled(true);
                }
                self->MarkManualCommand();
                if (strcmp(val, "fwd") == 0) self->MotorForward();
                else if (strcmp(val, "back") == 0) self->MotorBackward();
                else if (strcmp(val, "left") == 0) self->MotorTurnLeft();
                else if (strcmp(val, "right") == 0) self->MotorTurnRight();
                else self->MotorStop();
            }
        }
        httpd_resp_send(req, self->last_status_, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    void StartWebServer() {
        if (server_ != nullptr) {
            return;
        }
        httpd_config_t config = HTTPD_DEFAULT_CONFIG();
        config.server_port = 8080;
        if (httpd_start(&server_, &config) == ESP_OK) {
            httpd_uri_t root_uri = {
                .uri = "/",
                .method = HTTP_GET,
                .handler = RootGetHandler,
                .user_ctx = this
            };
            httpd_uri_t capture_uri = {
                .uri = "/capture",
                .method = HTTP_GET,
                .handler = CaptureGetHandler,
                .user_ctx = this
            };
            httpd_uri_t cmd_uri = {
                .uri = "/cmd",
                .method = HTTP_GET,
                .handler = CmdGetHandler,
                .user_ctx = this
            };
            httpd_register_uri_handler(server_, &root_uri);
            httpd_register_uri_handler(server_, &capture_uri);
            httpd_register_uri_handler(server_, &cmd_uri);
            ESP_LOGI(TAG, "Robot web control + camera started on port 8080");
        }
    }

    void RegisterMcpTools() {
        auto& mcp_server = McpServer::GetInstance();

        mcp_server.AddUserOnlyTool("self.robot.show_web",
            "Show or open the robot web control and camera page URL so the user can control the robot from a browser. Call this when the user asks to show web, open web, or web control.",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                std::string ip = GetLocalIpString();
                std::string url = "http://" + ip + ":8080/";
                if (display_ != nullptr) {
                    display_->ShowNotification(url.c_str(), 5000);
                }
                ESP_LOGI(TAG, "Web control URL: %s", url.c_str());
                return url;
            });

        mcp_server.AddUserOnlyTool("self.robot.move",
            "Move or turn the robot for a short duration (action: forward, backward, left, right, stop; ms: 100..2000)",
            PropertyList({
                Property("action", kPropertyTypeString),
                Property("ms", kPropertyTypeInteger, 400)
            }),
            [this](const PropertyList& properties) -> ReturnValue {
                std::string action = properties["action"].value<std::string>();
                int ms = properties["ms"].value<int>();
                if (ms < 100) ms = 100;
                if (ms > 2000) ms = 2000;

                auto_drive_enabled_ = false;
                if (!motor_power_enabled_) {
                    SetMotorSystemEnabled(true);
                }
                MarkManualCommand();
                if (action == "forward") MotorForward();
                else if (action == "backward") MotorBackward();
                else if (action == "left") MotorTurnLeft();
                else if (action == "right") MotorTurnRight();
                else {
                    MotorStop();
                    return true;
                }

                vTaskDelay(pdMS_TO_TICKS(ms));
                MotorStop();
                return true;
            });
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            app.ToggleChatState();
        });
    }

    void InitializeSpi() {
        spi_bus_config_t buscfg = {};
        buscfg.mosi_io_num = DISPLAY_MOSI_PIN;
        buscfg.miso_io_num = GPIO_NUM_NC;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.quadwp_io_num = GPIO_NUM_NC;
        buscfg.quadhd_io_num = GPIO_NUM_NC;
        buscfg.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeDisplay() {
        InitializeSpi();

        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;

        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = DISPLAY_DC_PIN;
        io_config.spi_mode = 3;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));

        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel, true));
        ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY));
        ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

        display_ = new SpiLcdDisplay(panel_io, panel,
            DISPLAY_WIDTH, DISPLAY_HEIGHT, 0, 0,
            DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

public:
    CompactWifiBoardS3Cam() : boot_button_(BOOT_BUTTON_GPIO) {
        InitFlashPin();
        InitMicPinGuard();
        InitRobotPins();
        InitCamera();
        InitializeDisplay();
        InitSdCard();
        InitializeButtons();
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (IsValidGpio(DISPLAY_BACKLIGHT_PIN)) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardS3Cam);

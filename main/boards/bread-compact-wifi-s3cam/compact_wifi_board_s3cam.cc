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
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_http_server.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>

#define TAG "CompactWifiBoardS3Cam"

#ifndef SENSOR_TOUCH_PIN
#define SENSOR_TOUCH_PIN GPIO_NUM_NC
#endif

#ifndef SENSOR_CHAT_TOUCH_PIN
#define SENSOR_CHAT_TOUCH_PIN GPIO_NUM_NC
#endif

class CompactWifiBoardS3Cam : public WifiBoard {
private:
    Button boot_button_;
    LcdDisplay* display_ = nullptr;
    httpd_handle_t server_ = nullptr;
    TaskHandle_t auto_drive_task_ = nullptr;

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

    void MotorStop() {
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), "Stopped");
    }

    void MotorForward() {
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 1);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 1);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), "Forward");
    }

    void MotorBackward() {
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 1);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 1);
        snprintf(last_status_, sizeof(last_status_), "Backward");
    }

    void MotorTurnLeft() {
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 1);
        SafeGpioSet(MOTOR_BIN1_PIN, 1);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), "Turn Left");
    }

    void MotorTurnRight() {
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 1);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 1);
        snprintf(last_status_, sizeof(last_status_), "Turn Right");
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

    static void AutoDriveTask(void* arg) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(arg);
        bool chat_touch_prev = false;

        while (true) {
            bool chat_touch_now = self->IsChatTouchPressed();
            if (chat_touch_now && !chat_touch_prev) {
                Application::GetInstance().ToggleChatState();
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            chat_touch_prev = chat_touch_now;

            if (self->IsTouchPressed()) {
                self->auto_drive_enabled_ = false;
                self->MotorStop();
                snprintf(self->last_status_, sizeof(self->last_status_), "Touch Stop");
                vTaskDelay(pdMS_TO_TICKS(250));
            } else if (!self->auto_drive_enabled_) {
                if (self->last_manual_cmd_us_ > 0 &&
                    strcmp(self->last_status_, "Stopped") != 0 &&
                    strcmp(self->last_status_, "Idle") != 0 &&
                    strcmp(self->last_status_, "Touch Stop") != 0 &&
                    (esp_timer_get_time() - self->last_manual_cmd_us_) > 2000000LL) {
                    self->MotorStop();
                    self->last_manual_cmd_us_ = 0;
                }
            } else {
                float dist_cm = self->ReadUltrasonicCm();
                bool ir_blocked = self->IsIrObstacleDetected();

                if (ir_blocked || dist_cm < 20.0f) {
                    self->MotorStop();
                    vTaskDelay(pdMS_TO_TICKS(150));
                    self->MotorBackward();
                    vTaskDelay(pdMS_TO_TICKS(350));
                    self->MotorTurnRight();
                    vTaskDelay(pdMS_TO_TICKS(400));
                    self->MotorStop();
                } else {
                    self->MotorForward();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    void InitRobotPins() {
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
            in_conf.pull_up_en = GPIO_PULLUP_ENABLE;
            in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
            in_conf.intr_type = GPIO_INTR_DISABLE;
            gpio_config(&in_conf);
        }

        MotorStop();
        xTaskCreate(AutoDriveTask, "auto_drive", 4096, this, 4, &auto_drive_task_);
    }

    static esp_err_t RootGetHandler(httpd_req_t* req) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(req->user_ctx);
        float dist_cm = self->ReadUltrasonicCm();
        bool ir = self->IsIrObstacleDetected();
        bool radar = self->IsRadarMotionDetected();
        bool touch = self->IsTouchPressed();
        bool chat_touch = self->IsChatTouchPressed();

        char* html = static_cast<char*>(malloc(2048));
        if (!html) {
            return ESP_ERR_NO_MEM;
        }

        snprintf(html, 2048,
            "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>ESP32-S3 Robot Control</title></head><body>"
            "<h3>ESP32-S3 Robot Control</h3>"
            "<p>Status: <b>%s</b> | Auto: <b>%s</b></p>"
            "<p>US: <b>%.1f cm</b> | IR: <b>%s</b> | Radar: <b>%s</b> | StopTouch: <b>%s</b> | ChatTouch: <b>%s</b></p>"
            "<button onclick=\"fetch('/cmd?go=fwd')\">Forward</button> "
            "<button onclick=\"fetch('/cmd?go=back')\">Backward</button><br><br>"
            "<button onclick=\"fetch('/cmd?go=left')\">Left</button> "
            "<button onclick=\"fetch('/cmd?go=right')\">Right</button> "
            "<button onclick=\"fetch('/cmd?go=stop')\">Stop</button><br><br>"
            "<button onclick=\"fetch('/cmd?auto=1')\">Auto ON</button> "
            "<button onclick=\"fetch('/cmd?auto=0')\">Auto OFF</button>"
            "</body></html>",
            self->last_status_,
            self->auto_drive_enabled_ ? "ON" : "OFF",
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

    static esp_err_t CmdGetHandler(httpd_req_t* req) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(req->user_ctx);
        char query[128] = {0};
        if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
            char val[32] = {0};
            if (httpd_query_key_value(query, "auto", val, sizeof(val)) == ESP_OK) {
                self->auto_drive_enabled_ = (strcmp(val, "1") == 0);
                if (!self->auto_drive_enabled_) {
                    self->MotorStop();
                }
            }
            if (httpd_query_key_value(query, "go", val, sizeof(val)) == ESP_OK) {
                self->auto_drive_enabled_ = false;
                self->MarkManualCommand();
                if (strcmp(val, "fwd") == 0) self->MotorForward();
                else if (strcmp(val, "back") == 0) self->MotorBackward();
                else if (strcmp(val, "left") == 0) self->MotorTurnLeft();
                else if (strcmp(val, "right") == 0) self->MotorTurnRight();
                else self->MotorStop();
            }
        }
        httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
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
            httpd_uri_t cmd_uri = {
                .uri = "/cmd",
                .method = HTTP_GET,
                .handler = CmdGetHandler,
                .user_ctx = this
            };
            httpd_register_uri_handler(server_, &root_uri);
            httpd_register_uri_handler(server_, &cmd_uri);
            ESP_LOGI(TAG, "Robot web control started on port 8080");
        }
    }

    void RegisterMcpTools() {
        auto& mcp_server = McpServer::GetInstance();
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
        InitRobotPins();
        InitializeDisplay();
        InitializeButtons();
        // RegisterMcpTools();
        // StartWebServer();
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

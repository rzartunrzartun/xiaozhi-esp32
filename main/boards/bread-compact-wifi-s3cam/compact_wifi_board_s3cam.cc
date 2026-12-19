#include "wifi_board.h"
#include "config.h"
#include "codecs/no_audio_codec.h"
#include "display/lcd_display.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "mcp_server.h"

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/spi_common.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_http_server.h>
#include <esp_netif.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <string>

#define TAG "CompactWifiBoardS3Cam"

class CompactWifiBoardS3Cam : public WifiBoard {
private:
    Button boot_button_;
    Display* display_ = nullptr;
    bool using_oled_ = false;
    httpd_handle_t server_ = nullptr;
    TaskHandle_t auto_drive_task_ = nullptr;
    bool services_started_ = false;

    volatile bool motor_power_enabled_ = false;
    volatile bool auto_drive_enabled_ = false;
    volatile int64_t last_manual_cmd_us_ = 0;
    char last_status_[64] = "Idle";

    static inline bool IsValidGpio(gpio_num_t pin) {
        return pin != GPIO_NUM_NC && pin >= GPIO_NUM_0 && GPIO_IS_VALID_GPIO(pin);
    }

    static inline uint64_t GpioMask(gpio_num_t pin) {
        return IsValidGpio(pin) ? (1ULL << static_cast<int>(pin)) : 0ULL;
    }

    static inline void SafeGpioSet(gpio_num_t pin, int level) {
        if (IsValidGpio(pin)) gpio_set_level(pin, level);
    }

    void MarkManualCommand() {
        last_manual_cmd_us_ = esp_timer_get_time();
    }

    std::string GetLocalIpString() {
        esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        if (!netif) return "0.0.0.0";
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(netif, &ip_info) != ESP_OK || ip_info.ip.addr == 0) {
            return "0.0.0.0";
        }
        char buf[32];
        snprintf(buf, sizeof(buf), IPSTR, IP2STR(&ip_info.ip));
        return std::string(buf);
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
            SafeGpioSet(MOTOR_STBY_PIN, 0);
            return;
        }
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        if (!auto_drive_enabled_) snprintf(last_status_, sizeof(last_status_), "Stopped");
    }

    void MotorForward() {
        if (!motor_power_enabled_) return;
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 1);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 1);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Forward" : "Forward");
    }

    void MotorBackward() {
        if (!motor_power_enabled_) return;
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 1);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 1);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Backward" : "Backward");
    }

    void MotorTurnLeft() {
        if (!motor_power_enabled_) return;
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 1);
        SafeGpioSet(MOTOR_BIN1_PIN, 1);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Left" : "Turn Left");
    }

    void MotorTurnRight() {
        if (!motor_power_enabled_) return;
        SafeGpioSet(MOTOR_STBY_PIN, 1);
        SafeGpioSet(MOTOR_AIN1_PIN, 1);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 1);
        snprintf(last_status_, sizeof(last_status_), auto_drive_enabled_ ? "Auto Right" : "Turn Right");
    }

    float ReadUltrasonicCm() {
        gpio_set_level(SENSOR_US_TRIG_PIN, 0);
        esp_rom_delay_us(2);
        gpio_set_level(SENSOR_US_TRIG_PIN, 1);
        esp_rom_delay_us(10);
        gpio_set_level(SENSOR_US_TRIG_PIN, 0);

        int64_t start_wait = esp_timer_get_time();
        while (gpio_get_level(SENSOR_US_ECHO_PIN) == 0) {
            if ((esp_timer_get_time() - start_wait) > 30000) return 999.0f;
        }
        int64_t echo_start = esp_timer_get_time();
        while (gpio_get_level(SENSOR_US_ECHO_PIN) == 1) {
            if ((esp_timer_get_time() - echo_start) > 30000) return 999.0f;
        }
        return ((esp_timer_get_time() - echo_start) * 0.0343f) / 2.0f;
    }

    bool IsIrObstacleDetected() {
        return gpio_get_level(SENSOR_IR_PIN) == 0;
    }

    bool IsRadarMotionDetected() {
        return gpio_get_level(SENSOR_RADAR_PIN) == 1;
    }

    bool IsTouchPressed() {
        return gpio_get_level(SENSOR_TOUCH_PIN) == 1;
    }

    bool IsChatTouchPressed() {
        return gpio_get_level(SENSOR_CHAT_TOUCH_PIN) == 1;
    }

    static void AutoDriveTask(void* arg) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(arg);
        bool chat_touch_prev = false;

        while (true) {
            if (!self->services_started_ && self->GetLocalIpString() != "0.0.0.0") {
                self->services_started_ = true;
                self->RegisterMcpTools();
                self->StartWebServer();
            }

            bool chat_touch_now = self->IsChatTouchPressed();
            if (chat_touch_now && !chat_touch_prev) {
                Application::GetInstance().ToggleChatState();
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            chat_touch_prev = chat_touch_now;

            if (!self->auto_drive_enabled_) {
                if (self->last_manual_cmd_us_ > 0 &&
                    (esp_timer_get_time() - self->last_manual_cmd_us_) > 2000000LL) {
                    self->MotorStop();
                    self->last_manual_cmd_us_ = 0;
                }
                vTaskDelay(pdMS_TO_TICKS(150));
            } else {
                if (!self->motor_power_enabled_) self->SetMotorSystemEnabled(true);
                float dist_cm = self->ReadUltrasonicCm();
                bool ir_blocked = self->IsIrObstacleDetected();
                if (ir_blocked || (dist_cm > 2.0f && dist_cm < 20.0f)) {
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
        uint64_t out_mask = GpioMask(MOTOR_STBY_PIN) | GpioMask(MOTOR_AIN1_PIN) |
                            GpioMask(MOTOR_AIN2_PIN) | GpioMask(MOTOR_BIN1_PIN) |
                            GpioMask(MOTOR_BIN2_PIN) | GpioMask(SENSOR_US_TRIG_PIN);
        gpio_config_t out_conf = {};
        out_conf.pin_bit_mask = out_mask;
        out_conf.mode = GPIO_MODE_OUTPUT;
        gpio_config(&out_conf);

        SafeGpioSet(MOTOR_STBY_PIN, 0);
        SafeGpioSet(MOTOR_AIN1_PIN, 0);
        SafeGpioSet(MOTOR_AIN2_PIN, 0);
        SafeGpioSet(MOTOR_BIN1_PIN, 0);
        SafeGpioSet(MOTOR_BIN2_PIN, 0);
        SafeGpioSet(SENSOR_US_TRIG_PIN, 0);

        uint64_t in_mask = GpioMask(SENSOR_IR_PIN) | GpioMask(SENSOR_US_ECHO_PIN) |
                           GpioMask(SENSOR_RADAR_PIN) | GpioMask(SENSOR_TOUCH_PIN) |
                           GpioMask(SENSOR_CHAT_TOUCH_PIN);
        gpio_config_t in_conf = {};
        in_conf.pin_bit_mask = in_mask;
        in_conf.mode = GPIO_MODE_INPUT;
        gpio_config(&in_conf);

        xTaskCreate(AutoDriveTask, "auto_drive", 4096, this, 2, &auto_drive_task_);
    }

    static esp_err_t RootGetHandler(httpd_req_t* req) {
        CompactWifiBoardS3Cam* self = static_cast<CompactWifiBoardS3Cam*>(req->user_ctx);
        char* html = static_cast<char*>(malloc(3072));
        if (!html) return ESP_ERR_NO_MEM;
        snprintf(html, 3072,
            "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>ESP32-S3 Robot</title></head><body style='background:#111;color:#eee;font-family:sans-serif;text-align:center'>"
            "<h3>Display: %s | Status: %s</h3>"
            "<p>US: %.1f cm | IR: %s | Radar: %s | Stop: %s | Chat: %s</p>"
            "<button onclick=\"fetch('/cmd?go=fwd')\">Fwd</button>"
            "<button onclick=\"fetch('/cmd?go=left')\">Left</button>"
            "<button onclick=\"fetch('/cmd?go=stop')\">Stop</button>"
            "<button onclick=\"fetch('/cmd?go=right')\">Right</button>"
            "<button onclick=\"fetch('/cmd?go=back')\">Back</button>"
            "<button onclick=\"fetch('/cmd?auto=1')\">Auto ON</button>"
            "<button onclick=\"fetch('/cmd?auto=0')\">Auto OFF</button>"
            "</body></html>",
            self->using_oled_ ? "OLED (11/12)" : "TFT (SPI)",
            self->last_status_,
            self->ReadUltrasonicCm(),
            self->IsIrObstacleDetected() ? "BLOCK" : "CLEAR",
            self->IsRadarMotionDetected() ? "MOTION" : "NONE",
            self->IsTouchPressed() ? "TOUCHED" : "IDLE",
            self->IsChatTouchPressed() ? "TOUCHED" : "IDLE");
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
            if (httpd_query_key_value(query, "motor", val, sizeof(val)) == ESP_OK) {
                self->SetMotorSystemEnabled(strcmp(val, "on") == 0 || strcmp(val, "1") == 0);
            }
            if (httpd_query_key_value(query, "auto", val, sizeof(val)) == ESP_OK) {
                if (strcmp(val, "1") == 0) {
                    if (!self->motor_power_enabled_) self->SetMotorSystemEnabled(true);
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
                if (!self->motor_power_enabled_) self->SetMotorSystemEnabled(true);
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
        if (server_ != nullptr) return;
        httpd_config_t config = HTTPD_DEFAULT_CONFIG();
        config.server_port = 8080;
        if (httpd_start(&server_, &config) == ESP_OK) {
            httpd_uri_t root_uri = { "/", HTTP_GET, RootGetHandler, this };
            httpd_uri_t cmd_uri = { "/cmd", HTTP_GET, CmdGetHandler, this };
            httpd_register_uri_handler(server_, &root_uri);
            httpd_register_uri_handler(server_, &cmd_uri);
        }
    }

    void RegisterMcpTools() {
        auto& mcp_server = McpServer::GetInstance();
        mcp_server.AddUserOnlyTool("self.robot.show_web",
            "Show robot web control URL",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                std::string url = "http://" + GetLocalIpString() + ":8080/";
                if (display_ != nullptr) display_->ShowNotification(url.c_str(), 5000);
                return url;
            });
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() { Application::GetInstance().ToggleChatState(); });
    }

    bool ProbeOledOnSwapBus(i2c_master_bus_handle_t* out_bus) {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = I2C_NUM_0;
        bus_cfg.sda_io_num = OLED_I2C_SDA_PIN;
        bus_cfg.scl_io_num = OLED_I2C_SCL_PIN;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = true;

        i2c_master_bus_handle_t bus = nullptr;
        if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return false;
        if (i2c_master_probe(bus, OLED_I2C_ADDR, 100) == ESP_OK) {
            *out_bus = bus;
            return true;
        }
        i2c_del_master_bus(bus);
        return false;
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
        i2c_master_bus_handle_t oled_bus = nullptr;
        if (ProbeOledOnSwapBus(&oled_bus)) {
            esp_lcd_panel_io_handle_t io = nullptr;
            esp_lcd_panel_io_i2c_config_t io_cfg = {};
            io_cfg.dev_addr = OLED_I2C_ADDR;
            io_cfg.scl_speed_hz = 400 * 1000;
            io_cfg.control_phase_bytes = 1;
            io_cfg.lcd_cmd_bits = 8;
            io_cfg.lcd_param_bits = 8;
            io_cfg.dc_bit_offset = 6;
            ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(oled_bus, &io_cfg, &io));

            esp_lcd_panel_handle_t panel = nullptr;
            esp_lcd_panel_dev_config_t panel_cfg = {};
            panel_cfg.bits_per_pixel = 1;
            panel_cfg.reset_gpio_num = GPIO_NUM_NC;
            esp_lcd_panel_ssd1306_config_t ssd_cfg = { .height = 64 };
            panel_cfg.vendor_config = &ssd_cfg;
            ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io, &panel_cfg, &panel));
            ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

            display_ = new OledDisplay(io, panel, 128, 64, false, false);
            using_oled_ = true;
            ESP_LOGI(TAG, "OLED detected on GPIO 11/12");
            return;
        }

        using_oled_ = false;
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
        ESP_LOGI(TAG, "ST7789 TFT initialized on SPI2");
    }

public:
    CompactWifiBoardS3Cam() : boot_button_(BOOT_BUTTON_GPIO) {
        InitRobotPins();
        InitializeDisplay();
        InitializeButtons();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Backlight* GetBacklight() override {
        if (!using_oled_ && IsValidGpio(DISPLAY_BACKLIGHT_PIN)) {
            static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
            return &backlight;
        }
        return nullptr;
    }
};

DECLARE_BOARD(CompactWifiBoardS3Cam);

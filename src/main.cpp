#include <stdio.h>
#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_err.h>
#include <driver/ledc.h>
#include <esp_adc/adc_oneshot.h>
#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>
#include <esp_log.h>

constexpr adc_channel_t ADC_CHANNEL = ADC_CHANNEL_8;   // Pin 9
constexpr adc_unit_t ADC_UNIT = ADC_UNIT_1;
constexpr adc_atten_t ADC_ATTEN = ADC_ATTEN_DB_12;
constexpr adc_bitwidth_t ADC_BITWIDTH = ADC_BITWIDTH_12;

constexpr gpio_num_t SERVO_PIN = GPIO_NUM_14;
constexpr uint32_t SERVO_FREQ = 50;
constexpr uint16_t SERVO_PERIOD_MS = 1000 / SERVO_FREQ;
constexpr ledc_timer_bit_t SERVO_RESOLUTION = LEDC_TIMER_12_BIT;
constexpr uint32_t SERVO_MAX_DUTY = (1 << SERVO_RESOLUTION) - 1;
constexpr ledc_timer_t SERVO_UNIT = LEDC_TIMER_0;
constexpr ledc_channel_t SERVO_CHANNEL = LEDC_CHANNEL_0;

constexpr uint8_t SUPERLOOP_DELAY = 20;

// SMA (Simple Moving Average) filter window size
constexpr int SMA_WINDOW = 16;

// Log throttling: emit logs roughly every LOG_INTERVAL_MS, regardless of loop speed
constexpr int LOG_INTERVAL_MS = 500;
constexpr int LOG_EVERY_N = (LOG_INTERVAL_MS / SUPERLOOP_DELAY) > 1
                          ? (LOG_INTERVAL_MS / SUPERLOOP_DELAY) : 1;

// Calibration ranges
constexpr uint16_t SERVO_MIN_DEG = 10;
constexpr uint16_t SERVO_MAX_DEG = 170;

constexpr uint16_t SERVO_MIN_US = 500;
constexpr uint16_t SERVO_MAX_US = 2500;

constexpr uint16_t LIGHT_MIN_MV = 50;
constexpr uint16_t LIGHT_MAX_MV = 3000;

adc_oneshot_unit_handle_t adc_handle;
adc_cali_handle_t cali_handle;

static const char *TAG = "Mini Project";

static void ldr_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &adc_handle));

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL, &channel_config));

    adc_cali_curve_fitting_config_t cfg = {
        .unit_id = ADC_UNIT,
        .chan = ADC_CHANNEL,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cfg, &cali_handle));
}

static void servo_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = SERVO_RESOLUTION,
        .timer_num = SERVO_UNIT,
        .freq_hz = SERVO_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    ledc_channel_config_t channel_config = {
        .gpio_num = SERVO_PIN,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = SERVO_CHANNEL,
        .timer_sel = SERVO_UNIT,
        .duty = 0,
        .sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_config));
}

static int val_clamp(int value, int val_min, int val_max)
{
    if (value < val_min) return val_min;
    if (value > val_max) return val_max;
    return value;
}

static int map(int value, int in_min, int in_max, int out_min, int out_max)
{
    if (in_min == in_max) return out_max;

    value = val_clamp(value, in_min, in_max);

    return out_min + (value - in_min) * (out_max - out_min) / (in_max - in_min);
}

static int sma_filter(int new_value)
{
    static int buffer[SMA_WINDOW] = {0};
    static int index = 0;
    static long sum = 0;
    static int count = 0;

    sum -= buffer[index];
    buffer[index] = new_value;
    sum += new_value;
    index = (index + 1) % SMA_WINDOW;

    if (count < SMA_WINDOW) count++;
    return (int)(sum / count);
}

static void set_angle(int mv, bool log_now)
{
    mv = val_clamp(mv, LIGHT_MIN_MV, LIGHT_MAX_MV);

    int val_us = map(mv, LIGHT_MIN_MV, LIGHT_MAX_MV, SERVO_MIN_US, SERVO_MAX_US);

    uint32_t duty = (uint32_t)SERVO_MAX_DUTY * val_us / (SERVO_PERIOD_MS * 1000);

    if (log_now)
    {
        int val_deg = map(mv, LIGHT_MIN_MV, LIGHT_MAX_MV, SERVO_MIN_DEG, SERVO_MAX_DEG);
        ESP_LOGI(TAG, "deg=%d  us=%d  duty=%lu", val_deg, val_us, duty);
    }

    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, SERVO_CHANNEL));
}

extern "C" void app_main()
{
    ldr_init();
    servo_init();

    ESP_LOGI(TAG, "App started");

    int raw;
    int mv;

    while (1)
    {
        ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw));

        int raw_filtered = sma_filter(raw);   // smooth out ADC noise

        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, raw_filtered, &mv));

        static int log_counter = 0;
        bool log_now = (++log_counter >= LOG_EVERY_N);
        if (log_now) log_counter = 0;

        if (log_now)
            ESP_LOGI(TAG, "raw=%d  filtered=%d  voltage=%d mV", raw, raw_filtered, mv);

        set_angle(mv, log_now);

        vTaskDelay(pdMS_TO_TICKS(SUPERLOOP_DELAY));
    }
}

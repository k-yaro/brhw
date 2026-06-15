#include <stdint.h>
#include <stdlib.h>

#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define POTENTIOMETER_ADC_UNIT      ADC_UNIT_1
#define POTENTIOMETER_ADC_CHANNEL   ADC_CHANNEL_0
#define POTENTIOMETER_ADC_ATTEN     ADC_ATTEN_DB_12
#define POTENTIOMETER_ADC_WIDTH     ADC_BITWIDTH_12

#define LED_PWM_GPIO                4
#define MOTOR_PWM_GPIO              5

#define PWM_MODE                    LEDC_LOW_SPEED_MODE
#define LED_PWM_CHANNEL             LEDC_CHANNEL_0
#define MOTOR_PWM_CHANNEL           LEDC_CHANNEL_1
#define LED_PWM_TIMER               LEDC_TIMER_0
#define MOTOR_PWM_TIMER             LEDC_TIMER_1
#define LED_PWM_DUTY_RESOLUTION     LEDC_TIMER_12_BIT
#define MOTOR_PWM_DUTY_RESOLUTION   LEDC_TIMER_10_BIT

#define LED_PWM_FREQUENCY_HZ        5000U
#define MOTOR_PWM_FREQUENCY_HZ      20000U
#define ADC_RAW_MAX                 4095U
#define LED_PWM_DUTY_MAX            ((1UL << 12U) - 1UL)
#define MOTOR_PWM_DUTY_MAX          ((1UL << 10U) - 1UL)
#define MOTOR_OFF_ADC_THRESHOLD     80U
#define MOTOR_START_DUTY            ((MOTOR_PWM_DUTY_MAX * 45U) / 100U)
#define LOOP_DELAY_MS               20U
#define LOG_INTERVAL_MS             1000U
#define LOG_INTERVAL_CYCLES         (LOG_INTERVAL_MS / LOOP_DELAY_MS)
#define LEDC_HPOINT_START           0U
#define PWM_INITIAL_DUTY            0U

static const char * const TAG = "pot_pwm";

static void halt_on_error(esp_err_t result)
{
    if (result != ESP_OK) {
        abort();
    }
}

static void configure_pwm_timer(ledc_timer_t timer,
                                ledc_timer_bit_t duty_resolution,
                                uint32_t frequency_hz)
{
    ledc_timer_config_t timer_config = { 0 };

    timer_config.speed_mode = PWM_MODE;
    timer_config.duty_resolution = duty_resolution;
    timer_config.timer_num = timer;
    timer_config.freq_hz = frequency_hz;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    timer_config.deconfigure = false;

    halt_on_error(ledc_timer_config(&timer_config));
}

static void configure_pwm_channel(int gpio_num, ledc_channel_t channel, ledc_timer_t timer)
{
    ledc_channel_config_t channel_config = { 0 };

    channel_config.gpio_num = gpio_num;
    channel_config.speed_mode = PWM_MODE;
    channel_config.channel = channel;
    channel_config.timer_sel = timer;
    channel_config.duty = PWM_INITIAL_DUTY;
    channel_config.hpoint = (int)LEDC_HPOINT_START;
    channel_config.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    channel_config.flags.output_invert = 0U;
    channel_config.deconfigure = false;

    halt_on_error(ledc_channel_config(&channel_config));
}

static adc_oneshot_unit_handle_t configure_adc(void)
{
    adc_oneshot_unit_handle_t adc_handle = NULL;
    adc_oneshot_unit_init_cfg_t unit_config = { 0 };
    adc_oneshot_chan_cfg_t channel_config = { 0 };

    unit_config.unit_id = POTENTIOMETER_ADC_UNIT;
    unit_config.clk_src = ADC_RTC_CLK_SRC_DEFAULT;
    unit_config.ulp_mode = ADC_ULP_MODE_DISABLE;

    channel_config.atten = POTENTIOMETER_ADC_ATTEN;
    channel_config.bitwidth = POTENTIOMETER_ADC_WIDTH;

    halt_on_error(adc_oneshot_new_unit(&unit_config, &adc_handle));
    halt_on_error(adc_oneshot_config_channel(adc_handle,
                                             POTENTIOMETER_ADC_CHANNEL,
                                             &channel_config));
    ESP_LOGI(TAG,
             "ADC configured: unit=%d, channel=%d, atten=%d, width=%d",
             (int)POTENTIOMETER_ADC_UNIT,
             (int)POTENTIOMETER_ADC_CHANNEL,
             (int)POTENTIOMETER_ADC_ATTEN,
             (int)POTENTIOMETER_ADC_WIDTH);

    return adc_handle;
}

static uint32_t clamp_adc_raw(int raw_value)
{
    uint32_t clamped_value = 0U;

    if (raw_value <= 0) {
        clamped_value = 0U;
    } else if ((uint32_t)raw_value >= ADC_RAW_MAX) {
        clamped_value = ADC_RAW_MAX;
    } else {
        clamped_value = (uint32_t)raw_value;
    }

    return clamped_value;
}

static uint32_t adc_raw_to_pwm_duty(uint32_t adc_raw, uint32_t duty_max)
{
    uint64_t scaled_duty = (uint64_t)adc_raw * (uint64_t)duty_max;

    scaled_duty /= (uint64_t)ADC_RAW_MAX;

    return (uint32_t)scaled_duty;
}

static uint32_t adc_raw_to_motor_duty(uint32_t adc_raw)
{
    uint32_t motor_duty = 0U;

    if (adc_raw > MOTOR_OFF_ADC_THRESHOLD) {
        uint64_t scaled_duty = (uint64_t)(adc_raw - MOTOR_OFF_ADC_THRESHOLD);
        uint64_t duty_range = (uint64_t)(MOTOR_PWM_DUTY_MAX - MOTOR_START_DUTY);
        uint64_t adc_range = (uint64_t)(ADC_RAW_MAX - MOTOR_OFF_ADC_THRESHOLD);

        scaled_duty *= duty_range;
        scaled_duty /= adc_range;
        motor_duty = MOTOR_START_DUTY + (uint32_t)scaled_duty;
    }

    return motor_duty;
}

static void set_pwm_duty(ledc_channel_t channel, uint32_t duty)
{
    halt_on_error(ledc_set_duty(PWM_MODE, channel, duty));
    halt_on_error(ledc_update_duty(PWM_MODE, channel));
}

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle = NULL;
    uint32_t log_cycle_count = 0U;

    ESP_LOGI(TAG, "Starting potentiometer-controlled LED and motor PWM");

    configure_pwm_timer(LED_PWM_TIMER, LED_PWM_DUTY_RESOLUTION, LED_PWM_FREQUENCY_HZ);
    configure_pwm_timer(MOTOR_PWM_TIMER, MOTOR_PWM_DUTY_RESOLUTION, MOTOR_PWM_FREQUENCY_HZ);
    configure_pwm_channel(LED_PWM_GPIO, LED_PWM_CHANNEL, LED_PWM_TIMER);
    configure_pwm_channel(MOTOR_PWM_GPIO, MOTOR_PWM_CHANNEL, MOTOR_PWM_TIMER);
    ESP_LOGI(TAG,
             "PWM configured: led_gpio=%d, motor_gpio=%d, led_freq=%u Hz, motor_freq=%u Hz",
             LED_PWM_GPIO,
             MOTOR_PWM_GPIO,
             (unsigned int)LED_PWM_FREQUENCY_HZ,
             (unsigned int)MOTOR_PWM_FREQUENCY_HZ);

    adc_handle = configure_adc();

    for (;;) {
        int raw_value = 0;
        esp_err_t read_result = adc_oneshot_read(adc_handle,
                                                 POTENTIOMETER_ADC_CHANNEL,
                                                 &raw_value);

        if (read_result == ESP_OK) {
            uint32_t adc_raw = clamp_adc_raw(raw_value);
            uint32_t led_duty = adc_raw_to_pwm_duty(adc_raw, LED_PWM_DUTY_MAX);
            uint32_t motor_duty = adc_raw_to_motor_duty(adc_raw);

            set_pwm_duty(LED_PWM_CHANNEL, led_duty);
            set_pwm_duty(MOTOR_PWM_CHANNEL, motor_duty);

            log_cycle_count++;
            if (log_cycle_count >= LOG_INTERVAL_CYCLES) {
                log_cycle_count = 0U;
                ESP_LOGI(TAG,
                         "ADC raw=%u, LED duty=%u/%u, motor duty=%u/%u",
                         (unsigned int)adc_raw,
                         (unsigned int)led_duty,
                         (unsigned int)LED_PWM_DUTY_MAX,
                         (unsigned int)motor_duty,
                         (unsigned int)MOTOR_PWM_DUTY_MAX);
            }
        } else {
            ESP_LOGW(TAG, "ADC read failed: %s", esp_err_to_name(read_result));
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
    }
}

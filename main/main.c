#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"

/* Hardware mapping for the current ESP32-S3 test board. */
#define POTENTIOMETER_ADC_UNIT          ADC_UNIT_1
#define POTENTIOMETER_ADC_CHANNEL       ADC_CHANNEL_0
#define POTENTIOMETER_ADC_ATTEN         ADC_ATTEN_DB_12
#define POTENTIOMETER_ADC_WIDTH         ADC_BITWIDTH_12

#define SERVO_PWM_GPIO                  GPIO_NUM_5
#define LED_GPIO                        GPIO_NUM_4
#define CALIBRATION_BUTTON_GPIO         GPIO_NUM_6

/* SG90 servo PWM: 50 Hz, 13-bit duty, pulse width tuned for near-full travel. */
#define PWM_MODE                        LEDC_LOW_SPEED_MODE
#define SERVO_PWM_CHANNEL               LEDC_CHANNEL_0
#define SERVO_PWM_TIMER                 LEDC_TIMER_0
#define SERVO_PWM_RESOLUTION            LEDC_TIMER_13_BIT
#define SERVO_PWM_FREQ_HZ               50U
#define SERVO_PWM_PERIOD_US             20000U
#define SERVO_PWM_DUTY_MAX              ((1UL << 13U) - 1UL)
#define SERVO_MIN_PULSE_US              500U
#define SERVO_MAX_PULSE_US              2500U
#define SERVO_MAX_ANGLE_DEG             180U
#define SERVO_REVERSE_DIRECTION         true

/* Runtime timing and input stability parameters. */
#define ADC_RAW_MIN                     0U
#define ADC_RAW_MAX                     4095U
#define CALIBRATION_MIN_SPAN_ADC        300U
#define LED_OUT_OF_RANGE_MARGIN_ADC     25U
#define TICK_PERIOD_MS                  20U
#define TICK_PERIOD_US                  (TICK_PERIOD_MS * 1000U)
#define BUTTON_DEBOUNCE_TICKS           3U
#define BUTTON_LONG_PRESS_TICKS         50U
#define READY_HOLD_ZERO_TICKS           50U
#define LOG_INTERVAL_TICKS              25U
#define LEDC_HPOINT_START               0U

/* LED indication: slow blink for 0 deg point, fast blink for 180 deg point. */
#define LED_BLINK_ZERO_PERIOD_TICKS     50U
#define LED_BLINK_FULL_PERIOD_TICKS     10U

typedef enum {
    CAL_STATE_WAIT_ZERO = 0,
    CAL_STATE_WAIT_FULL,
    CAL_STATE_READY
} calibration_state_t;

typedef struct {
    uint32_t adc_zero;
    uint32_t adc_full;
} calibration_data_t;

typedef struct {
    bool stable_pressed;
    bool last_raw_pressed;
    bool press_event;
    bool long_press_event;
    bool long_press_reported;
    uint32_t debounce_ticks;
    uint32_t pressed_ticks;
} button_state_t;

static adc_oneshot_unit_handle_t adc_handle = NULL;
static esp_timer_handle_t control_timer = NULL;
static calibration_data_t calibration = {
    .adc_zero = 0U,
    .adc_full = 0U
};
static calibration_state_t calibration_state = CAL_STATE_WAIT_ZERO;
static button_state_t button = {
    .stable_pressed = false,
    .last_raw_pressed = false,
    .press_event = false,
    .long_press_event = false,
    .long_press_reported = false,
    .debounce_ticks = 0U,
    .pressed_ticks = 0U
};
static uint32_t led_blink_ticks = 0U;
static bool led_is_on = false;
static uint32_t ready_hold_zero_ticks = 0U;
static uint32_t log_ticks = 0U;
static uint32_t last_logged_angle = UINT32_MAX;

/* The ISR only wakes the debouncer; all real button handling stays in the timer callback. */
static volatile bool button_irq_pending = false;

static void halt_on_error(esp_err_t result);
static void adc_init(void);
static void pwm_init(void);
static void led_gpio_init(void);
static void button_gpio_init(void);
static void enter_calibration_mode(void);
static void led_update(bool is_out_of_range);
static void led_apply(void);
static bool led_blink_is_on(uint32_t ticks, uint32_t period_ticks);
static bool button_raw_is_pressed(void);
static void calibration_button_isr(void * arg);
static void button_update(void);
static uint32_t adc_read_clamped(void);
static bool calibration_span_is_valid(uint32_t adc_zero, uint32_t adc_full);
static bool adc_is_outside_calibration_margin(uint32_t adc_raw);
static uint32_t absolute_difference(uint32_t first, uint32_t second);
static uint32_t servo_angle_from_adc(uint32_t adc_raw, bool * is_out_of_range);
static uint32_t servo_command_angle_from_logical(uint32_t angle_deg);
static uint32_t servo_pulse_from_angle(uint32_t angle_deg);
static uint32_t servo_duty_from_pulse(uint32_t pulse_us);
static void servo_set_logical_angle(uint32_t angle_deg);
static void servo_disable(void);
static void handle_calibration_button(uint32_t adc_raw);
static void control_tick(void * arg);
static void control_timer_init(void);

static void halt_on_error(esp_err_t result)
{
    if (result != ESP_OK) {
        abort();
    }
}

static void adc_init(void)
{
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
}

static void pwm_init(void)
{
    ledc_timer_config_t servo_timer = { 0 };
    ledc_channel_config_t servo_channel = { 0 };

    servo_timer.speed_mode = PWM_MODE;
    servo_timer.duty_resolution = SERVO_PWM_RESOLUTION;
    servo_timer.timer_num = SERVO_PWM_TIMER;
    servo_timer.freq_hz = SERVO_PWM_FREQ_HZ;
    servo_timer.clk_cfg = LEDC_AUTO_CLK;
    servo_timer.deconfigure = false;

    servo_channel.gpio_num = (int)SERVO_PWM_GPIO;
    servo_channel.speed_mode = PWM_MODE;
    servo_channel.channel = SERVO_PWM_CHANNEL;
    servo_channel.timer_sel = SERVO_PWM_TIMER;
    servo_channel.duty = 0U;
    servo_channel.hpoint = (int)LEDC_HPOINT_START;
    servo_channel.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    servo_channel.flags.output_invert = 0U;
    servo_channel.deconfigure = false;

    halt_on_error(ledc_timer_config(&servo_timer));
    halt_on_error(ledc_channel_config(&servo_channel));
}

static void led_gpio_init(void)
{
    gpio_config_t led_config = { 0 };

    led_config.pin_bit_mask = (1ULL << (uint32_t)LED_GPIO);
    led_config.mode = GPIO_MODE_OUTPUT;
    led_config.pull_up_en = GPIO_PULLUP_DISABLE;
    led_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    led_config.intr_type = GPIO_INTR_DISABLE;

    halt_on_error(gpio_config(&led_config));
    halt_on_error(gpio_set_level(LED_GPIO, 0));
}

static void button_gpio_init(void)
{
    gpio_config_t button_config = { 0 };
    esp_err_t result = ESP_OK;

    button_config.pin_bit_mask = (1ULL << (uint32_t)CALIBRATION_BUTTON_GPIO);
    button_config.mode = GPIO_MODE_INPUT;
    button_config.pull_up_en = GPIO_PULLUP_ENABLE;
    button_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    button_config.intr_type = GPIO_INTR_ANYEDGE;

    halt_on_error(gpio_config(&button_config));

    result = gpio_install_isr_service(0);
    if ((result != ESP_OK) && (result != ESP_ERR_INVALID_STATE)) {
        halt_on_error(result);
    }

    halt_on_error(gpio_isr_handler_add(CALIBRATION_BUTTON_GPIO,
                                       calibration_button_isr,
                                       NULL));
    printf("Button interrupt enabled on GPIO%d\n", (int)CALIBRATION_BUTTON_GPIO);
}

/* Start every boot uncalibrated; the servo output stays disabled until both points are set. */
static void enter_calibration_mode(void)
{
    calibration.adc_zero = 0U;
    calibration.adc_full = 0U;
    calibration_state = CAL_STATE_WAIT_ZERO;
    ready_hold_zero_ticks = 0U;
    last_logged_angle = UINT32_MAX;
    led_blink_ticks = 0U;
    led_is_on = false;
    servo_disable();
    printf("Calibration mode: set potentiometer to servo 0 deg and press button\n");
}

static bool led_blink_is_on(uint32_t ticks, uint32_t period_ticks)
{
    uint32_t half_period = period_ticks / 2U;
    bool is_on = false;

    if (half_period == 0U) {
        is_on = true;
    } else if ((ticks % period_ticks) < half_period) {
        is_on = true;
    } else {
        is_on = false;
    }

    return is_on;
}

static void led_update(bool is_out_of_range)
{
    if (calibration_state == CAL_STATE_WAIT_ZERO) {
        led_blink_ticks++;
        led_is_on = led_blink_is_on(led_blink_ticks, LED_BLINK_ZERO_PERIOD_TICKS);
    } else if (calibration_state == CAL_STATE_WAIT_FULL) {
        led_blink_ticks++;
        led_is_on = led_blink_is_on(led_blink_ticks, LED_BLINK_FULL_PERIOD_TICKS);
    } else if (is_out_of_range == true) {
        led_is_on = true;
    } else {
        led_is_on = false;
    }
}

static void led_apply(void)
{
    halt_on_error(gpio_set_level(LED_GPIO, (led_is_on == true) ? 1 : 0));
}

static bool button_raw_is_pressed(void)
{
    return (gpio_get_level(CALIBRATION_BUTTON_GPIO) == 0) ? true : false;
}

static void IRAM_ATTR calibration_button_isr(void * arg)
{
    (void)arg;
    button_irq_pending = true;
}

static void button_update(void)
{
    bool raw_pressed = button_raw_is_pressed();
    bool irq_pending = button_irq_pending;

    if (irq_pending == true) {
        button_irq_pending = false;
        button.last_raw_pressed = raw_pressed;
        button.debounce_ticks = 0U;
    }

    button.press_event = false;
    button.long_press_event = false;

    if (raw_pressed != button.last_raw_pressed) {
        button.last_raw_pressed = raw_pressed;
        button.debounce_ticks = 0U;
    } else if (button.debounce_ticks < BUTTON_DEBOUNCE_TICKS) {
        button.debounce_ticks++;
    } else if (raw_pressed != button.stable_pressed) {
        button.stable_pressed = raw_pressed;
        if (button.stable_pressed == true) {
            button.pressed_ticks = 0U;
            button.long_press_reported = false;
            button.press_event = true;
            printf("Button pressed\n");
        } else {
            button.pressed_ticks = 0U;
            printf("Button released\n");
        }
    } else {
        /* Stable state did not change. */
    }

    if (button.stable_pressed == true) {
        if (button.pressed_ticks < UINT32_MAX) {
            button.pressed_ticks++;
        }

        if ((button.pressed_ticks >= BUTTON_LONG_PRESS_TICKS) &&
            (button.long_press_reported == false)) {
            button.long_press_reported = true;
            button.long_press_event = true;
            printf("Button long press\n");
        }
    }
}

static uint32_t adc_read_clamped(void)
{
    int raw_value = 0;
    uint32_t adc_raw = 0U;
    esp_err_t result = adc_oneshot_read(adc_handle, POTENTIOMETER_ADC_CHANNEL, &raw_value);

    if (result == ESP_OK) {
        if (raw_value <= (int)ADC_RAW_MIN) {
            adc_raw = ADC_RAW_MIN;
        } else if ((uint32_t)raw_value >= ADC_RAW_MAX) {
            adc_raw = ADC_RAW_MAX;
        } else {
            adc_raw = (uint32_t)raw_value;
        }
    } else {
        printf("ADC read failed: %s\n", esp_err_to_name(result));
    }

    return adc_raw;
}

static uint32_t absolute_difference(uint32_t first, uint32_t second)
{
    uint32_t difference = 0U;

    if (first > second) {
        difference = first - second;
    } else {
        difference = second - first;
    }

    return difference;
}

static bool calibration_span_is_valid(uint32_t adc_zero, uint32_t adc_full)
{
    return (absolute_difference(adc_zero, adc_full) >= CALIBRATION_MIN_SPAN_ADC) ? true : false;
}

static bool adc_is_outside_calibration_margin(uint32_t adc_raw)
{
    uint32_t low = 0U;
    uint32_t high = 0U;
    bool is_outside = false;

    if (calibration.adc_zero <= calibration.adc_full) {
        low = calibration.adc_zero;
        high = calibration.adc_full;
    } else {
        low = calibration.adc_full;
        high = calibration.adc_zero;
    }

    /* LED gets a small margin so ADC noise at the boundary does not flicker it. */
    if ((adc_raw + LED_OUT_OF_RANGE_MARGIN_ADC) < low) {
        is_outside = true;
    } else if (adc_raw > (high + LED_OUT_OF_RANGE_MARGIN_ADC)) {
        is_outside = true;
    } else {
        is_outside = false;
    }

    return is_outside;
}

static uint32_t servo_angle_from_adc(uint32_t adc_raw, bool * is_out_of_range)
{
    uint32_t angle = 0U;
    uint32_t low = 0U;
    uint32_t high = 0U;
    uint32_t span = 0U;
    uint32_t offset = 0U;
    bool reversed = false;

    if (calibration.adc_zero <= calibration.adc_full) {
        low = calibration.adc_zero;
        high = calibration.adc_full;
        reversed = false;
    } else {
        low = calibration.adc_full;
        high = calibration.adc_zero;
        reversed = true;
    }

    /* Potentiometer values outside the calibrated overlap are clipped to the servo range. */
    if (adc_raw < low) {
        adc_raw = low;
        *is_out_of_range = true;
    } else if (adc_raw > high) {
        adc_raw = high;
        *is_out_of_range = true;
    } else {
        *is_out_of_range = false;
    }

    span = high - low;
    if (span > 0U) {
        if (reversed == false) {
            offset = adc_raw - low;
        } else {
            offset = high - adc_raw;
        }

        angle = (uint32_t)(((uint64_t)offset * (uint64_t)SERVO_MAX_ANGLE_DEG) / (uint64_t)span);
    }

    if (angle > SERVO_MAX_ANGLE_DEG) {
        angle = SERVO_MAX_ANGLE_DEG;
    }

    return angle;
}

static uint32_t servo_pulse_from_angle(uint32_t angle_deg)
{
    uint32_t pulse_range = SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US;
    uint64_t pulse = (uint64_t)angle_deg * (uint64_t)pulse_range;

    pulse /= (uint64_t)SERVO_MAX_ANGLE_DEG;
    pulse += (uint64_t)SERVO_MIN_PULSE_US;

    return (uint32_t)pulse;
}

static uint32_t servo_command_angle_from_logical(uint32_t angle_deg)
{
    uint32_t servo_angle = angle_deg;

    if (SERVO_REVERSE_DIRECTION == true) {
        servo_angle = SERVO_MAX_ANGLE_DEG - angle_deg;
    }

    return servo_angle;
}

static uint32_t servo_duty_from_pulse(uint32_t pulse_us)
{
    uint64_t duty = (uint64_t)pulse_us * (uint64_t)SERVO_PWM_DUTY_MAX;

    duty /= (uint64_t)SERVO_PWM_PERIOD_US;

    return (uint32_t)duty;
}

static void servo_set_logical_angle(uint32_t angle_deg)
{
    uint32_t servo_angle = servo_command_angle_from_logical(angle_deg);
    uint32_t pulse_us = servo_pulse_from_angle(servo_angle);
    uint32_t duty = servo_duty_from_pulse(pulse_us);

    halt_on_error(ledc_set_duty(PWM_MODE, SERVO_PWM_CHANNEL, duty));
    halt_on_error(ledc_update_duty(PWM_MODE, SERVO_PWM_CHANNEL));
}

static void servo_disable(void)
{
    halt_on_error(ledc_set_duty(PWM_MODE, SERVO_PWM_CHANNEL, 0U));
    halt_on_error(ledc_update_duty(PWM_MODE, SERVO_PWM_CHANNEL));
}

static void handle_calibration_button(uint32_t adc_raw)
{
    if ((button.long_press_event == true) && (calibration_state == CAL_STATE_READY)) {
        enter_calibration_mode();
    } else if (button.press_event == true) {
        if (calibration_state == CAL_STATE_WAIT_ZERO) {
            calibration.adc_zero = adc_raw;
            led_blink_ticks = 0U;
            calibration_state = CAL_STATE_WAIT_FULL;
            printf("Servo 0 deg saved: adc=%u. Set potentiometer to servo 180 deg and press button\n",
                   (unsigned int)adc_raw);
        } else if (calibration_state == CAL_STATE_WAIT_FULL) {
            calibration.adc_full = adc_raw;
            if (calibration_span_is_valid(calibration.adc_zero, calibration.adc_full) == true) {
                calibration_state = CAL_STATE_READY;
                ready_hold_zero_ticks = READY_HOLD_ZERO_TICKS;
                servo_set_logical_angle(0U);
                printf("Servo 180 deg saved: adc=%u. Calibration stored\n",
                       (unsigned int)adc_raw);
            } else {
                calibration.adc_full = 0U;
                printf("Calibration span is too small. Try 180 deg point again\n");
            }
        } else {
            /* Button short press is unused in ready mode. */
        }
    } else {
        /* No button action. */
    }
}

/* Periodic control loop: read input, advance calibration, update servo and LED. */
static void control_tick(void * arg)
{
    uint32_t adc_raw = 0U;
    bool is_out_of_range = false;
    bool led_out_of_range = false;

    (void)arg;

    adc_raw = adc_read_clamped();
    button_update();
    handle_calibration_button(adc_raw);

    if (calibration_state == CAL_STATE_READY) {
        if (ready_hold_zero_ticks > 0U) {
            ready_hold_zero_ticks--;
            servo_set_logical_angle(0U);
        } else {
            uint32_t angle = servo_angle_from_adc(adc_raw, &is_out_of_range);
            uint32_t command_angle = servo_command_angle_from_logical(angle);
            uint32_t command_pulse_us = servo_pulse_from_angle(command_angle);

            led_out_of_range = adc_is_outside_calibration_margin(adc_raw);
            servo_set_logical_angle(angle);

            log_ticks++;
            if ((log_ticks >= LOG_INTERVAL_TICKS) || (angle != last_logged_angle)) {
                log_ticks = 0U;
                last_logged_angle = angle;
                printf("Angle from left: %u deg, adc=%u, pulse=%u us, duty=%u%s\n",
                       (unsigned int)angle,
                       (unsigned int)adc_raw,
                       (unsigned int)command_pulse_us,
                       (unsigned int)servo_duty_from_pulse(command_pulse_us),
                       (is_out_of_range == true) ? ", clipped" : "");
            }
        }
    } else {
        servo_disable();
    }

    led_update(led_out_of_range);
    led_apply();
}

static void control_timer_init(void)
{
    esp_timer_create_args_t timer_args = { 0 };

    timer_args.callback = control_tick;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "servo_ctrl";
    timer_args.skip_unhandled_events = true;

    halt_on_error(esp_timer_create(&timer_args, &control_timer));
    halt_on_error(esp_timer_start_periodic(control_timer, TICK_PERIOD_US));
}

void app_main(void)
{
    adc_init();
    pwm_init();
    led_gpio_init();
    button_gpio_init();
    enter_calibration_mode();
    control_timer_init();
}

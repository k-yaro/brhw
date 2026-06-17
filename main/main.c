#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#define BUZZER_PWM_GPIO             4
#define BUZZER_PWM_MODE             LEDC_LOW_SPEED_MODE
#define BUZZER_PWM_CHANNEL          LEDC_CHANNEL_0
#define BUZZER_PWM_TIMER            LEDC_TIMER_0
#define BUZZER_PWM_RESOLUTION       LEDC_TIMER_10_BIT
#define BUZZER_PWM_DUTY_MAX         ((1UL << 10U) - 1UL)
#define BUZZER_PWM_DUTY_TONE        (BUZZER_PWM_DUTY_MAX / 2U)
#define BUZZER_PWM_DUTY_SILENCE     0U
#define BUZZER_INITIAL_FREQ_HZ      1000U

#define PLAYER_TICK_MS              50U
#define PLAYER_TICK_US              (PLAYER_TICK_MS * 1000U)
#define LEDC_HPOINT_START           0U

typedef enum {
    NOTE_REST = 0,
    NOTE_C,
    NOTE_D,
    NOTE_E,
    NOTE_G,
    NOTE_A
} note_t;

typedef struct {
    note_t note;
    uint16_t duration_ticks;
} melody_step_t;

typedef struct {
    const melody_step_t * melody;
    size_t melody_length;
    size_t step_index;
    uint16_t ticks_left;
    bool is_playing;
} audio_player_t;

static const char * const TAG = "buzzer_player";

static audio_player_t player = {
    .melody = NULL,
    .melody_length = 0U,
    .step_index = 0U,
    .ticks_left = 0U,
    .is_playing = false
};

static esp_timer_handle_t player_timer = NULL;

static const melody_step_t jingle_bells[] = {
    { NOTE_E, 4U },
    { NOTE_E, 4U },
    { NOTE_E, 8U },
    { NOTE_REST, 2U },
    { NOTE_E, 4U },
    { NOTE_E, 4U },
    { NOTE_E, 8U },
    { NOTE_REST, 2U },
    { NOTE_E, 4U },
    { NOTE_G, 4U },
    { NOTE_C, 4U },
    { NOTE_D, 4U },
    { NOTE_E, 10U },
    { NOTE_REST, 6U }
};

static void halt_on_error(esp_err_t result)
{
    if (result != ESP_OK) {
        abort();
    }
}

static uint32_t note_to_frequency_hz(note_t note)
{
    uint32_t frequency_hz = 0U;

    switch (note) {
    case NOTE_C:
        frequency_hz = 262U;
        break;
    case NOTE_D:
        frequency_hz = 294U;
        break;
    case NOTE_E:
        frequency_hz = 330U;
        break;
    case NOTE_G:
        frequency_hz = 392U;
        break;
    case NOTE_A:
        frequency_hz = 440U;
        break;
    case NOTE_REST:
    default:
        frequency_hz = 0U;
        break;
    }

    return frequency_hz;
}

static void buzzer_set_silence(void)
{
    halt_on_error(ledc_set_duty(BUZZER_PWM_MODE,
                                BUZZER_PWM_CHANNEL,
                                BUZZER_PWM_DUTY_SILENCE));
    halt_on_error(ledc_update_duty(BUZZER_PWM_MODE, BUZZER_PWM_CHANNEL));
}

static void buzzer_set_note(note_t note)
{
    uint32_t frequency_hz = note_to_frequency_hz(note);

    if (frequency_hz == 0U) {
        buzzer_set_silence();
    } else {
        halt_on_error(ledc_set_freq(BUZZER_PWM_MODE,
                                    BUZZER_PWM_TIMER,
                                    frequency_hz));
        halt_on_error(ledc_set_duty(BUZZER_PWM_MODE,
                                    BUZZER_PWM_CHANNEL,
                                    BUZZER_PWM_DUTY_TONE));
        halt_on_error(ledc_update_duty(BUZZER_PWM_MODE, BUZZER_PWM_CHANNEL));
    }
}

static void buzzer_pwm_init(void)
{
    ledc_timer_config_t timer_config = { 0 };
    ledc_channel_config_t channel_config = { 0 };

    timer_config.speed_mode = BUZZER_PWM_MODE;
    timer_config.duty_resolution = BUZZER_PWM_RESOLUTION;
    timer_config.timer_num = BUZZER_PWM_TIMER;
    timer_config.freq_hz = BUZZER_INITIAL_FREQ_HZ;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    timer_config.deconfigure = false;

    channel_config.gpio_num = BUZZER_PWM_GPIO;
    channel_config.speed_mode = BUZZER_PWM_MODE;
    channel_config.channel = BUZZER_PWM_CHANNEL;
    channel_config.timer_sel = BUZZER_PWM_TIMER;
    channel_config.duty = BUZZER_PWM_DUTY_SILENCE;
    channel_config.hpoint = (int)LEDC_HPOINT_START;
    channel_config.sleep_mode = LEDC_SLEEP_MODE_NO_ALIVE_NO_PD;
    channel_config.flags.output_invert = 0U;
    channel_config.deconfigure = false;

    halt_on_error(ledc_timer_config(&timer_config));
    halt_on_error(ledc_channel_config(&channel_config));
    ESP_LOGI(TAG, "PWM initialized: gpio=%d, tick=%u ms", BUZZER_PWM_GPIO, (unsigned int)PLAYER_TICK_MS);
}

static void audio_player_start(const melody_step_t * melody, size_t melody_length)
{
    if ((melody != NULL) && (melody_length > 0U)) {
        player.melody = melody;
        player.melody_length = melody_length;
        player.step_index = 0U;
        player.ticks_left = 0U;
        player.is_playing = true;
        ESP_LOGI(TAG, "Playback started: steps=%u", (unsigned int)melody_length);
    } else {
        player.is_playing = false;
        buzzer_set_silence();
    }
}

static void audio_player_load_current_step(void)
{
    const melody_step_t * current_step = &player.melody[player.step_index];

    player.ticks_left = current_step->duration_ticks;
    buzzer_set_note(current_step->note);
}

static void audio_player_tick(void)
{
    if (player.is_playing == true) {
        if (player.ticks_left == 0U) {
            if (player.step_index < player.melody_length) {
                audio_player_load_current_step();
            } else {
                player.is_playing = false;
                buzzer_set_silence();
                ESP_LOGI(TAG, "Playback finished");
            }
        } else {
            player.ticks_left--;

            if (player.ticks_left == 0U) {
                player.step_index++;
            }
        }
    }
}

static void player_timer_callback(void * arg)
{
    (void)arg;
    audio_player_tick();
}

static void player_timer_init(void)
{
    esp_timer_create_args_t timer_args = { 0 };

    timer_args.callback = player_timer_callback;
    timer_args.arg = NULL;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "audio_tick";
    timer_args.skip_unhandled_events = true;

    halt_on_error(esp_timer_create(&timer_args, &player_timer));
    halt_on_error(esp_timer_start_periodic(player_timer, PLAYER_TICK_US));
}

void app_main(void)
{
    buzzer_pwm_init();
    player_timer_init();
    audio_player_start(jingle_bells, sizeof(jingle_bells) / sizeof(jingle_bells[0]));
}

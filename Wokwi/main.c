/*
 * ============================================================
 *  WHACK-A-MOLE — pure ESP-IDF (no Arduino)
 *  Target : ESP32-S3, ESP-IDF v5.x, FreeRTOS
 * ============================================================
 *
 *  Entry point is app_main() (ESP-IDF convention), NOT setup()/loop().
 *  Native drivers replace the Arduino layer:
 *    Arduino                       ->  ESP-IDF
 *    Serial.print / printf         ->  ESP_LOGx
 *    Wire + Adafruit_SSD1306       ->  driver/i2c_master + ssd1306.c
 *    ledcAttach / ledcWriteTone    ->  driver/ledc
 *    digitalWrite                  ->  gpio_set_level
 *    millis()                      ->  esp_timer_get_time()/1000
 *    random()                      ->  esp_random()
 *
 *  Bug fixes carried over from the corrected sketch:
 *    [1] drain gameTickSem on game start (no stale 2s jump)
 *    [2] gameRunning read/written only under displayMutex
 *    [3] ISR software debounce (150 ms)
 *
 *  LED bit map (verified from the wiring): mole index i -> ledMask bit i.
 *  Bit 9 = blue indicator LED (game running). Buttons: 9 mole + 1 start.
 *
 *  PIN MAP
 *    GPIO38 SR DS   GPIO39 SR SH_CP  GPIO40 SR ST_CP
 *    GPIO8  SCL     GPIO9  SDA       GPIO41 buzzer
 *    Mole btns 0..8: GPIO 1,2,4,5,6,7,15,16,17 ; start btn 9: GPIO18
 * ============================================================
 */

#include <string.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
/* i2c handled inside ssd1306.c via legacy driver/i2c.h */
#include "esp_timer.h"
#include "esp_random.h"
#include "esp_log.h"
#include "ssd1306.h"
#include "ssd1306.c"

static const char *TAG = "WHACK";

/* ─── Pins ───────────────────────────────────────────────────────────────── */
#define PIN_SR_DATA   GPIO_NUM_38
#define PIN_SR_CLK    GPIO_NUM_39
#define PIN_SR_LATCH  GPIO_NUM_40
#define PIN_SDA       GPIO_NUM_9    /* diagram wires esp:9 -> oled SDA */
#define PIN_SCL       GPIO_NUM_8    /* diagram wires esp:8 -> oled SCL */
#define PIN_BUZZER    GPIO_NUM_41

#define NUM_MOLES      9
#define MENU_LED_BIT   9
#define BTN_MENU       9
#define NUM_BUTTONS    10
#define LED_MASK_USED  0x03FF

static const gpio_num_t BTN_PINS[NUM_BUTTONS] = {
    GPIO_NUM_1,  GPIO_NUM_2,  GPIO_NUM_4,  GPIO_NUM_5,
    GPIO_NUM_6,  GPIO_NUM_7,  GPIO_NUM_15, GPIO_NUM_16,
    GPIO_NUM_17, GPIO_NUM_18
};

/* ─── Sound commands ─────────────────────────────────────────────────────── */
#define SOUND_HIT      1
#define SOUND_MISS     2
#define SOUND_GAMEOVER 3

/* ─── Game constants ─────────────────────────────────────────────────────── */
#define GAME_DURATION_S   30
#define MOLE_MIN_MS      700
#define MOLE_MAX_MS     2000
#define MAX_ACTIVE_MOLES   3
#define DEBOUNCE_MS      150

/* ─── LEDC (buzzer) ──────────────────────────────────────────────────────── */
#define BUZZ_MODE   LEDC_LOW_SPEED_MODE
#define BUZZ_TIMER  LEDC_TIMER_0
#define BUZZ_CHAN   LEDC_CHANNEL_0
#define BUZZ_RES    LEDC_TIMER_10_BIT      /* duty 0..1023 */

/* ─── RTOS objects ───────────────────────────────────────────────────────── */
static QueueHandle_t     buttonQueue;
static QueueHandle_t     soundQueue;
static SemaphoreHandle_t gameTickSem;
static SemaphoreHandle_t moleMutex;
static SemaphoreHandle_t displayMutex;

/* ─── Shared state ───────────────────────────────────────────────────────── */
typedef struct { bool active; uint32_t despawnAt; } Mole_t;

static Mole_t        moles[NUM_MOLES];
static uint16_t      ledMask     = 0;
static int           score       = 0;
static int           gameTime    = GAME_DURATION_S;
static volatile bool gameRunning = false;
static volatile uint32_t lastIsrTick[NUM_BUTTONS] = {0};

/* ─── Small helpers ──────────────────────────────────────────────────────── */
static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000ULL); }
static inline int rnd(int n)        { return (int)(esp_random() % (uint32_t)n); }
static inline uint32_t rnd_range(uint32_t lo, uint32_t hi)
{ return lo + (esp_random() % (hi - lo)); }

/* ─── ISR: buttons (debounced) ───────────────────────────────────────────── */
static void IRAM_ATTR button_isr(void *arg)
{
    int idx = (int)(intptr_t)arg;
    uint32_t t = xTaskGetTickCountFromISR();
    if ((uint32_t)(t - lastIsrTick[idx]) < pdMS_TO_TICKS(DEBOUNCE_MS)) return;
    lastIsrTick[idx] = t;
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(buttonQueue, &idx, &woken);
    if (woken) portYIELD_FROM_ISR();
}

/* ─── Timer: 1 Hz game tick ──────────────────────────────────────────────── */
static void game_tick_cb(void *arg) { xSemaphoreGive(gameTickSem); }

/* ─── Buzzer ─────────────────────────────────────────────────────────────── */
static void buzzer_tone(uint32_t freq)
{
    if (freq == 0) {
        ledc_set_duty(BUZZ_MODE, BUZZ_CHAN, 0);
        ledc_update_duty(BUZZ_MODE, BUZZ_CHAN);
        return;
    }
    ledc_set_freq(BUZZ_MODE, BUZZ_TIMER, freq);
    ledc_set_duty(BUZZ_MODE, BUZZ_CHAN, 512);      /* ~50% at 10-bit */
    ledc_update_duty(BUZZ_MODE, BUZZ_CHAN);
}

/* ─── Shift register (two daisy-chained 74HC595) ─────────────────────────── */
static void shift_out(uint16_t mask)
{
    mask &= LED_MASK_USED;
    gpio_set_level(PIN_SR_LATCH, 0);
    for (int i = 15; i >= 0; i--) {
        gpio_set_level(PIN_SR_DATA, (mask >> i) & 0x01);
        gpio_set_level(PIN_SR_CLK, 1);
        gpio_set_level(PIN_SR_CLK, 0);
    }
    gpio_set_level(PIN_SR_LATCH, 1);
}

/* ─── Task: LED (Core 1, prio 2, 50 ms) ──────────────────────────────────── */
static void Task_LED(void *p)
{
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        uint16_t local;
        xSemaphoreTake(moleMutex, portMAX_DELAY);
        local = ledMask;
        xSemaphoreGive(moleMutex);
        shift_out(local);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));
    }
}

/* ─── Task: Sound (Core 1, prio 3) ───────────────────────────────────────── */
static void Task_Sound(void *p)
{
    int cmd;
    for (;;) {
        xQueueReceive(soundQueue, &cmd, portMAX_DELAY);
        switch (cmd) {
        case SOUND_HIT:
            buzzer_tone(1200); vTaskDelay(pdMS_TO_TICKS(80));
            buzzer_tone(1600); vTaskDelay(pdMS_TO_TICKS(80));
            buzzer_tone(0);
            break;
        case SOUND_MISS:
            buzzer_tone(300);  vTaskDelay(pdMS_TO_TICKS(150));
            buzzer_tone(0);
            break;
        case SOUND_GAMEOVER:
            buzzer_tone(400);  vTaskDelay(pdMS_TO_TICKS(200));
            buzzer_tone(300);  vTaskDelay(pdMS_TO_TICKS(200));
            buzzer_tone(200);  vTaskDelay(pdMS_TO_TICKS(400));
            buzzer_tone(0);
            break;
        }
    }
}

/* ─── Task: Display (Core 0, prio 1, 200 ms) ─────────────────────────────── */
static void Task_Display(void *p)
{
    TickType_t wake = xTaskGetTickCount();
    char line[24];
    for (;;) {
        int  s, t; bool run;
        xSemaphoreTake(displayMutex, portMAX_DELAY);
        s = score; t = gameTime; run = gameRunning;
        xSemaphoreGive(displayMutex);

        ssd1306_clear();

        if (!run && t == GAME_DURATION_S) {
            ssd1306_draw_str(16, 8, "WHACK-A-MOLE", 1);
            ssd1306_hline(0, 18, 128);
            ssd1306_draw_str(4, 28, "PRESS START BTN", 1);
            ssd1306_draw_str(28, 42, "TO BEGIN!", 1);
        } else if (!run && t <= 0) {
            ssd1306_draw_str(14, 4, "GAME", 2);
            ssd1306_draw_str(14, 26, "OVER!", 2);
            ssd1306_hline(0, 50, 128);
            snprintf(line, sizeof(line), "SCORE: %d", s);
            ssd1306_draw_str(4, 55, line, 1);
        } else {
            ssd1306_draw_str(20, 0, "WHACK-A-MOLE", 1);
            ssd1306_hline(0, 10, 128);
            snprintf(line, sizeof(line), "SC:%d", s);
            ssd1306_draw_str(0, 16, line, 2);
            snprintf(line, sizeof(line), "T:%dS", t);
            ssd1306_draw_str(0, 40, line, 2);
        }

        ssd1306_display();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(200));
    }
}

/* ─── Task: Game Logic (Core 1, prio 4) ──────────────────────────────────── */
static void Task_GameLogic(void *p)
{
    int btn = -1;
    ESP_LOGI(TAG, "Waiting for START button (GPIO18)...");

    for (;;) {
        /* wait for the menu/start button */
        while (1) {
            if (xQueueReceive(buttonQueue, &btn, portMAX_DELAY) == pdTRUE &&
                btn == BTN_MENU) break;
        }

        /* init round */
        xSemaphoreTake(displayMutex, portMAX_DELAY);
        gameRunning = true; gameTime = GAME_DURATION_S; score = 0;
        xSemaphoreGive(displayMutex);

        xSemaphoreTake(moleMutex, portMAX_DELAY);
        memset(moles, 0, sizeof(moles));
        ledMask = (1 << MENU_LED_BIT);
        xSemaphoreGive(moleMutex);

        xSemaphoreTake(gameTickSem, 0);                 /* [1] drop stale tick */
        while (xQueueReceive(buttonQueue, &btn, 0) == pdTRUE) { }

        ESP_LOGI(TAG, "Started!");

        bool run;
        xSemaphoreTake(displayMutex, portMAX_DELAY);
        run = gameRunning;
        xSemaphoreGive(displayMutex);

        while (run) {
            /* 1s tick */
            if (xSemaphoreTake(gameTickSem, 0) == pdTRUE) {
                int remaining;
                xSemaphoreTake(displayMutex, portMAX_DELAY);
                gameTime--; remaining = gameTime;
                xSemaphoreGive(displayMutex);
                ESP_LOGI(TAG, "tick %ds score=%d", remaining, score);

                if (remaining <= 0) {
                    xSemaphoreTake(displayMutex, portMAX_DELAY);
                    gameRunning = false;
                    xSemaphoreGive(displayMutex);
                    xSemaphoreTake(moleMutex, portMAX_DELAY);
                    memset(moles, 0, sizeof(moles));
                    ledMask = 0;
                    xSemaphoreGive(moleMutex);
                    int snd = SOUND_GAMEOVER;
                    xQueueSend(soundQueue, &snd, 0);
                    ESP_LOGI(TAG, "OVER final=%d", score);
                    break;
                }

                /* despawn + spawn */
                xSemaphoreTake(moleMutex, portMAX_DELAY);
                int active = 0;
                for (int i = 0; i < NUM_MOLES; i++) {
                    if (moles[i].active) {
                        if ((int32_t)(now_ms() - moles[i].despawnAt) >= 0) {
                            moles[i].active = false;
                            ledMask &= ~(1 << i);
                        } else active++;
                    }
                }
                if (active < MAX_ACTIVE_MOLES) {
                    for (int a = 0; a < 20; a++) {
                        int pick = rnd(NUM_MOLES);
                        if (!moles[pick].active) {
                            uint32_t life = rnd_range(MOLE_MIN_MS, MOLE_MAX_MS);
                            moles[pick].active = true;
                            moles[pick].despawnAt = now_ms() + life;
                            ledMask |= (1 << pick);
                            break;
                        }
                    }
                }
                xSemaphoreGive(moleMutex);
            }

            /* button presses */
            while (xQueueReceive(buttonQueue, &btn, 0) == pdTRUE) {
                if (btn == BTN_MENU) continue;
                xSemaphoreTake(moleMutex, portMAX_DELAY);
                bool hit = (btn < NUM_MOLES) && moles[btn].active;
                if (hit) { moles[btn].active = false; ledMask &= ~(1 << btn); }
                xSemaphoreGive(moleMutex);

                int snd;
                if (hit) {
                    xSemaphoreTake(displayMutex, portMAX_DELAY);
                    score++;
                    xSemaphoreGive(displayMutex);
                    snd = SOUND_HIT;
                    ESP_LOGI(TAG, "HIT %d score=%d", btn, score);
                } else {
                    snd = SOUND_MISS;
                    ESP_LOGI(TAG, "MISS %d", btn);
                }
                xQueueSend(soundQueue, &snd, 0);
            }

            vTaskDelay(pdMS_TO_TICKS(10));

            xSemaphoreTake(displayMutex, portMAX_DELAY);  /* [2] re-read guarded */
            run = gameRunning;
            xSemaphoreGive(displayMutex);
        }

        ESP_LOGI(TAG, "Idle. Press START to play again.");
        xSemaphoreTake(displayMutex, portMAX_DELAY);
        gameTime = GAME_DURATION_S;
        xSemaphoreGive(displayMutex);
    }
}

/* ─── Hardware bring-up ──────────────────────────────────────────────────── */
/* I2C owned by ssd1306.c */

static void hw_init(void)
{
    /* shift-register output pins */
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_SR_DATA) | (1ULL << PIN_SR_CLK) |
                        (1ULL << PIN_SR_LATCH),
        .mode = GPIO_MODE_OUTPUT,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&out);
    shift_out(0x0000);

    /* OLED — uses legacy driver/i2c.h internally */
    ssd1306_init(PIN_SDA, PIN_SCL);   /* SDA=GPIO9, SCL=GPIO8 */
    ESP_LOGI(TAG, "OLED OK");

    /* buzzer via LEDC */
    ledc_timer_config_t lt = {
        .speed_mode = BUZZ_MODE, .timer_num = BUZZ_TIMER,
        .duty_resolution = BUZZ_RES, .freq_hz = 2000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&lt);
    ledc_channel_config_t lc = {
        .gpio_num = PIN_BUZZER, .speed_mode = BUZZ_MODE,
        .channel = BUZZ_CHAN, .timer_sel = BUZZ_TIMER,
        .duty = 0, .hpoint = 0,
    };
    ledc_channel_config(&lc);

    /* buttons: input, pull-up, falling-edge ISR */
    gpio_install_isr_service(0);
    for (int i = 0; i < NUM_BUTTONS; i++) {
        gpio_config_t b = {
            .pin_bit_mask = (1ULL << BTN_PINS[i]),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_NEGEDGE,
        };
        gpio_config(&b);
        gpio_isr_handler_add(BTN_PINS[i], button_isr, (void *)(intptr_t)i);
    }
    ESP_LOGI(TAG, "Buttons ready (%d)", NUM_BUTTONS);
}

/* ─── ESP-IDF entry point ────────────────────────────────────────────────── */
void app_main(void)
{
    ESP_LOGI(TAG, "=== Whack-A-Mole (ESP-IDF) booting ===");
    hw_init();

    buttonQueue  = xQueueCreate(20, sizeof(int));
    soundQueue   = xQueueCreate(10, sizeof(int));
    gameTickSem  = xSemaphoreCreateBinary();
    moleMutex    = xSemaphoreCreateMutex();
    displayMutex = xSemaphoreCreateMutex();
    configASSERT(buttonQueue && soundQueue && gameTickSem && moleMutex && displayMutex);

    const esp_timer_create_args_t targs = {
        .callback = game_tick_cb, .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK, .name = "game_tick",
    };
    esp_timer_handle_t th;
    ESP_ERROR_CHECK(esp_timer_create(&targs, &th));
    ESP_ERROR_CHECK(esp_timer_start_periodic(th, 1000000ULL));   /* 1 s */

    memset(moles, 0, sizeof(moles));
    ledMask = 0; score = 0; gameTime = GAME_DURATION_S; gameRunning = false;

    xTaskCreatePinnedToCore(Task_GameLogic, "GameLogic", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(Task_Sound,     "Sound",     3072, NULL, 3, NULL, 1);
    xTaskCreatePinnedToCore(Task_LED,       "LED",       2560, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(Task_Display,   "Display",   4096, NULL, 1, NULL, 0);

    ESP_LOGI(TAG, "Tasks created. Press START (GPIO18) to play!");
    /* app_main returns; FreeRTOS keeps the tasks running. */
}
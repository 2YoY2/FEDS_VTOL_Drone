#include <Arduino.h>
#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/timers.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <esp_task_wdt.h>

#define NUM_FANS 3

// ====== HARDWARE ASSIGNMENT ======
const int TACH_PINS[NUM_FANS]    = {15, 23, 22};        // Fan tach input pins
const int FAN_PWM_PINS[NUM_FANS] = {18, 19, 21};        // Fan PWM output pins
const int PWM_CHANNELS[NUM_FANS] = {
  LEDC_CHANNEL_0,
  LEDC_CHANNEL_1,
  LEDC_CHANNEL_2
};

// ====== TIMING & COMM ======
#define PULSES_PER_REV   1
#define PWM_FREQ         25000
#define PWM_RES_BITS     LEDC_TIMER_8_BIT
#define FAN_PERIOD_MS    100
#define REPORT_PERIOD_MS 1000
#define FAN_WATCHDOG_MS  500

// Event-group bits for each fan
#define FAN1_READY     (1 << 0)
#define FAN2_READY     (1 << 1)
#define FAN3_READY     (1 << 2)
#define ALL_FANS_READY (FAN1_READY | FAN2_READY | FAN3_READY)

// Queues & sync objects
QueueHandle_t      dutyQueue;
EventGroupHandle_t fanEventGroup;
TimerHandle_t      fanTimers[NUM_FANS];
TimerHandle_t      reportTimer;

// Runtime data
volatile unsigned long pulseCount[NUM_FANS] = {0};
int    actual_rpm[NUM_FANS]    = {0};
int    duty[NUM_FANS]          = {255, 255, 255};
volatile unsigned long lastFanTick[NUM_FANS] = {0};

// ====== ISR tachometers ======
void IRAM_ATTR onTach0() { pulseCount[0]++; }
void IRAM_ATTR onTach1() { pulseCount[1]++; }
void IRAM_ATTR onTach2() { pulseCount[2]++; }

// ====== Serial Task (set PWM duties) ======
void SerialTask(void*) {
  for(;;) {
    if (Serial.available()) {
      String line = Serial.readStringUntil('\n');
      line.trim();
      if (line.startsWith("sp")) {
        int vals[NUM_FANS];
        // expect: sp <d1> <d2> <d3>
        if (sscanf(line.c_str(), "sp %d %d %d",
                   &vals[0], &vals[1], &vals[2]) == NUM_FANS)
        {
          xQueueSend(dutyQueue, vals, portMAX_DELAY);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ====== Fan Control Task ======
void FanControlTask(void* pv) {
  int idx = (intptr_t)pv;
  for (;;) {
    // wait for sample timer
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    noInterrupts();
      unsigned long pulses = pulseCount[idx];
      pulseCount[idx] = 0;
    interrupts();

    // compute RPM
    actual_rpm[idx] = (pulses * 600UL) / PULSES_PER_REV;
    lastFanTick[idx] = millis();

    // handle new duty (if any)
    int newDuties[NUM_FANS];
    if (xQueueReceive(dutyQueue, &newDuties, 0) == pdPASS) {
      for (int i = 0; i < NUM_FANS; i++) {
        duty[i] = constrain(newDuties[i], 0, 255);
      }
    }

    // apply PWM duty
    ledc_set_duty(LEDC_HIGH_SPEED_MODE,
                  (ledc_channel_t)PWM_CHANNELS[idx],
                  duty[idx]);
    ledc_update_duty(LEDC_HIGH_SPEED_MODE,
                     (ledc_channel_t)PWM_CHANNELS[idx]);

    // mark this fan as ready
    EventBits_t bit = (idx==0? FAN1_READY :
                       idx==1? FAN2_READY :
                                FAN3_READY);
    xEventGroupSetBits(fanEventGroup, bit);
  }
}

// ====== Report Task ======
void ReportTask(void*) {
  for (;;) {
    // wait for report timer
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    // wait until all fans have reported this cycle
    xEventGroupWaitBits(fanEventGroup,
                        ALL_FANS_READY,
                        pdTRUE,   // clear on exit
                        pdTRUE,   // wait all
                        portMAX_DELAY);

    // print RPMs and duties
    Serial.printf("RPM: %4d, %4d, %4d  |  Duty: %3d, %3d, %3d\n",
      actual_rpm[0], actual_rpm[1], actual_rpm[2],
      duty[0], duty[1], duty[2]);
  }
}

// ====== Watchdog Task ======
void WatchdogTask(void*) {
  for (;;) {
    unsigned long now = millis();
    for (int i = 0; i < NUM_FANS; i++) {
      if (now - lastFanTick[i] > FAN_WATCHDOG_MS) {
        Serial.printf("[WD] Fan %d no pulse! Restarting...\n", i);
        delay(100);
        ESP.restart();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ====== Timer Callbacks ======
void FanTimerCallback(TimerHandle_t t) {
  int idx = (intptr_t)pvTimerGetTimerID(t);
  TaskHandle_t h = xTaskGetHandle(("FanTask" + String(idx)).c_str());
  if (h) xTaskNotifyGive(h);
}

void ReportTimerCallback(TimerHandle_t) {
  TaskHandle_t h = xTaskGetHandle("ReportTask");
  if (h) xTaskNotifyGive(h);
}

void setup() {
  Serial.begin(115200);
  dutyQueue     = xQueueCreate(4, sizeof(int[NUM_FANS]));
  fanEventGroup = xEventGroupCreate();

  // configure LEDC timer
  ledc_timer_config_t tcfg = {
    .speed_mode      = LEDC_HIGH_SPEED_MODE,
    .duty_resolution = PWM_RES_BITS,
    .timer_num       = LEDC_TIMER_0,
    .freq_hz         = PWM_FREQ,
    .clk_cfg         = LEDC_AUTO_CLK
  };
  ledc_timer_config(&tcfg);

  // configure PWM channels
  for (int i = 0; i < NUM_FANS; i++) {
    ledc_channel_config_t ccfg = {
      .gpio_num   = FAN_PWM_PINS[i],
      .speed_mode = LEDC_HIGH_SPEED_MODE,
      .channel    = (ledc_channel_t)PWM_CHANNELS[i],
      .intr_type  = LEDC_INTR_DISABLE,
      .timer_sel  = LEDC_TIMER_0,
      .duty       = duty[i]=0,
      .hpoint     = 0
    };
    ledc_channel_config(&ccfg);
  }

  // attach tach interrupts
  pinMode(TACH_PINS[0], INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TACH_PINS[0]), onTach0, RISING);
  pinMode(TACH_PINS[1], INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TACH_PINS[1]), onTach1, RISING);
  pinMode(TACH_PINS[2], INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(TACH_PINS[2]), onTach2, RISING);

  // create tasks
  for (int i = 0; i < NUM_FANS; i++) {
    xTaskCreate(FanControlTask,
                ("FanTask" + String(i)).c_str(),
                2048, (void*)i, 2, NULL);
  }
  xTaskCreate(SerialTask,  "SerialTask", 4096, NULL, 1, NULL);
  xTaskCreate(ReportTask,  "ReportTask", 2048, NULL, 1, NULL);
  xTaskCreate(WatchdogTask,"WatchdogTask",2048,NULL, 3, NULL);

  // start timers
  for (int i = 0; i < NUM_FANS; i++) {
    fanTimers[i] = xTimerCreate(
      ("FanTimer" + String(i)).c_str(),
      pdMS_TO_TICKS(FAN_PERIOD_MS),
      pdTRUE, (void*)i, FanTimerCallback);
    xTimerStart(fanTimers[i], 0);
    lastFanTick[i] = millis();
  }
  reportTimer = xTimerCreate("ReportTimer",
                   pdMS_TO_TICKS(REPORT_PERIOD_MS),
                   pdTRUE, NULL, ReportTimerCallback);
  xTimerStart(reportTimer, 0);

  Serial.println("Ready. Commands:");
  Serial.println("  sp <d1> <d2> <d3>    set PWM duty (0–255)");
}

void loop() {
  vTaskDelete(NULL);
}

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/timers.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <esp_task_wdt.h>

// ====== CLASSE CONFIGURATION ======
class Config {
public:
    // Wi-Fi & Network
    static const char* SSID;
    static const char* PASSWORD;
    static const char* GROUND_IP;
    static const uint16_t IMU_PORT = 5005;
    static const uint16_t TCP_Z_PORT = 5000;
    
    // Capteurs
    static const int TRIG_PIN = 32;
    static const int ECHO_PIN = 33;
    
    // Moteurs
    static const int NUM_MOTORS = 3;
    static const int MOTOR_PWM_PINS[NUM_MOTORS];
    static const int TACH_PINS[NUM_MOTORS];
    static const int PWM_CHANNELS[NUM_MOTORS];
    
    // PWM Configuration
    static const int PWM_FREQ = 400;
    static const ledc_timer_bit_t PWM_BITS = LEDC_TIMER_11_BIT;
    static const uint16_t PWM_MIN = 100;
    static const uint16_t PWM_MAX = 2000;
    static const uint16_t PWM_IDLE = 180;
    
    // Timing
    static const int MOTOR_PERIOD_MS = 100;
    static const int REPORT_PERIOD_MS = 1000;
    static const int MOTOR_WATCHDOG_MS = 500;
    
    // Event bits
    static const int MOTOR1_READY = (1 << 0);
    static const int MOTOR2_READY = (1 << 1);
    static const int MOTOR3_READY = (1 << 2);
    static const int ALL_MOTORS_READY = (MOTOR1_READY|MOTOR2_READY|MOTOR3_READY);
    
    // PID Gains
    static float KP_Z, KI_Z, KD_Z;
    static float KP_ROLL, KP_PITCH;
    static volatile float targetZ_cm;
};

// Définitions statiques
const char* Config::SSID = "YOY 3140";
const char* Config::PASSWORD = "1Xv501{0";
const char* Config::GROUND_IP = "192.168.137.1";
const int Config::MOTOR_PWM_PINS[Config::NUM_MOTORS] = {25, 26, 27};
const int Config::TACH_PINS[Config::NUM_MOTORS] = {15, 23, 22};
const int Config::PWM_CHANNELS[Config::NUM_MOTORS] = {LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2};
float Config::KP_Z = 1.2f, Config::KI_Z = 0.35f, Config::KD_Z = 0.05f;
float Config::KP_ROLL = 0.8f, Config::KP_PITCH = 0.8f;
volatile float Config::targetZ_cm = 100.0f;

// ====== CLASSE FILTRAGE ======
class LowPassFilter {
private:
    float alpha, prev;
    bool init;
    
public:
    LowPassFilter(float a = 0.3f) : alpha(a), prev(0), init(true) {}
    
    float filter(float value) {
        if (init) {
            init = false;
            prev = value;
            return value;
        }
        return prev = alpha * value + (1 - alpha) * prev;
    }
    
    void reset() {
        init = true;
        prev = 0;
    }
};

class KalmanFilter1D {
private:
    float qA, qB, rM;
    float angle, bias;
    float P[2][2];
    
public:
    KalmanFilter1D(float qa = 0.001f, float qb = 0.003f, float rm = 0.03f)
        : qA(qa), qB(qb), rM(rm), angle(0), bias(0) {
        memset(P, 0, sizeof(P));
    }
    
    float update(float rate, float measurement, float dt) {
        float unbiased_rate = rate - bias;
        angle += dt * unbiased_rate;
        
        // Predict covariance
        P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + qA);
        P[0][1] -= dt * P[1][1];
        P[1][0] -= dt * P[1][1];
        P[1][1] += qB * dt;
        
        // Update
        float S = P[0][0] + rM;
        float K0 = P[0][0] / S;
        float K1 = P[1][0] / S;
        float innovation = measurement - angle;
        
        angle += K0 * innovation;
        bias += K1 * innovation;
        
        // Update covariance
        float p00 = P[0][0], p01 = P[0][1];
        P[0][0] = p00 - K0 * p00;
        P[0][1] = p01 - K0 * p01;
        P[1][0] = P[1][0] - K1 * p00;
        P[1][1] = P[1][1] - K1 * p01;
        
        return angle;
    }
    
    float getAngle() const { return angle; }
    void reset() {
        angle = bias = 0;
        memset(P, 0, sizeof(P));
    }
};

// ====== CLASSE CAPTEUR ALTITUDE ======
class AltitudeSensor {
private:
    int trigPin, echoPin;
    float lastValidReading;
    
public:
    AltitudeSensor(int trig = Config::TRIG_PIN, int echo = Config::ECHO_PIN) 
        : trigPin(trig), echoPin(echo), lastValidReading(0) {
        pinMode(trigPin, OUTPUT);
        pinMode(echoPin, INPUT);
    }
    
    float readDistance() {
        digitalWrite(trigPin, LOW);
        delayMicroseconds(2);
        digitalWrite(trigPin, HIGH);
        delayMicroseconds(10);
        digitalWrite(trigPin, LOW);
        
        uint32_t duration = pulseIn(echoPin, HIGH, 25000);
        if (!duration) return lastValidReading;
        
        float distance = (duration * 0.0343f) / 2.0f;
        lastValidReading = distance;
        return distance;
    }
};

// ====== CLASSE IMU ======
class IMUProcessor {
private:
    LowPassFilter lpf_ax, lpf_ay, lpf_az, lpf_mx, lpf_my;
    mutable KalmanFilter1D kfRoll, kfPitch, kfYaw;  // mutable pour permettre l'accès const
    
    float ax, ay, az;
    float gx, gy, gz;
    float mx, my, mz;
    bool gotAcc, gotGyro, gotMag;
    
    inline float beFloat(const uint8_t* bytes) {
        uint32_t u = (uint32_t(bytes[0]) << 24) | (uint32_t(bytes[1]) << 16) |
                     (uint32_t(bytes[2]) << 8) | bytes[3];
        float f;
        memcpy(&f, &u, 4);
        return f;
    }
    
    inline float wrapDegrees(float radians) const {
        float degrees = radians * 180.0f / M_PI;
        return fmodf(degrees + 360.0f, 360.0f);
    }
    
public:
    IMUProcessor() : gotAcc(false), gotGyro(false), gotMag(false) {}
    
    void processSensorData(uint8_t type, const uint8_t* data) {
        float x = beFloat(data + 1);
        float y = beFloat(data + 5);
        float z = beFloat(data + 9);
        
        switch(type) {
            case 1: // Accelerometer
                ax = x; ay = y; az = z;
                gotAcc = true;
                break;
            case 2: // Gyroscope
                gx = x; gy = y; gz = z;
                gotGyro = true;
                break;
            case 3: // Magnetometer
                mx = x; my = y; mz = z;
                gotMag = true;
                break;
        }
    }
    
    void updateFilters(float dt) {
        if (gotAcc && gotGyro) {
            float axf = lpf_ax.filter(ax);
            float ayf = lpf_ay.filter(ay);
            float azf = lpf_az.filter(az);
            
            float rollAccel = atan2f(ayf, azf);
            float pitchAccel = atan2f(-axf, sqrtf(ayf * ayf + azf * azf));
            
            kfRoll.update(gx, rollAccel, dt);
            kfPitch.update(gy, pitchAccel, dt);
            
            if (gotMag) {
                float mxf = lpf_mx.filter(mx);
                float myf = lpf_my.filter(my);
                kfYaw.update(gz, atan2f(myf, mxf), dt);
                gotMag = false;
            } else {
                kfYaw.update(gz, 0, dt);
            }
            
            gotAcc = gotGyro = false;
        }
    }
    
    float getRoll() const { return wrapDegrees(kfRoll.getAngle()); }
    float getPitch() const { return wrapDegrees(kfPitch.getAngle()); }
    float getYaw() const { return wrapDegrees(kfYaw.getAngle()); }
};

// ====== CLASSE CONTRÔLEUR PID ======
class PIDController {
private:
    float kp, ki, kd;
    float integral, previousError;
    float integralMax;
    
public:
    PIDController(float p = 0, float i = 0, float d = 0, float iMax = 1000) 
        : kp(p), ki(i), kd(d), integral(0), previousError(0), integralMax(iMax) {}
    
    float compute(float setpoint, float processValue, float dt) {
        float error = setpoint - processValue;
        
        integral += error * dt;
        integral = constrain(integral, -integralMax, integralMax);
        
        float derivative = (error - previousError) / dt;
        previousError = error;
        
        return kp * error + ki * integral + kd * derivative;
    }
    
    void reset() {
        integral = 0;
        previousError = 0;
    }
    
    void setGains(float p, float i, float d) {
        kp = p; ki = i; kd = d;
    }
};

// ====== STRUCT COMMANDE MOTEUR ======
struct MotorControlCommand {
    uint16_t pwm_values[Config::NUM_MOTORS];
};

// Forward declarations
class MotorController;
void IRAM_ATTR onTach0();
void IRAM_ATTR onTach1();
void IRAM_ATTR onTach2();

// ====== CLASSE MOTEUR ======
class MotorController {
private:
    QueueHandle_t motorControlQueue;
    EventGroupHandle_t motorEventGroup;
    TimerHandle_t motorTimers[Config::NUM_MOTORS];
    TimerHandle_t reportTimer;
    
    volatile unsigned long pulseCount[Config::NUM_MOTORS];
    int actualRPM[Config::NUM_MOTORS];
    uint16_t motorPWM[Config::NUM_MOTORS];
    volatile unsigned long lastMotorTick[Config::NUM_MOTORS];
    
    void initializeLEDC() {
        ledc_timer_config_t timerConfig = {
            .speed_mode      = LEDC_HIGH_SPEED_MODE,
            .duty_resolution = Config::PWM_BITS,
            .timer_num       = LEDC_TIMER_0,
            .freq_hz         = Config::PWM_FREQ,
            .clk_cfg         = LEDC_AUTO_CLK
        };
        ledc_timer_config(&timerConfig);
        
        for (int i = 0; i < Config::NUM_MOTORS; i++) {
            ledc_channel_config_t channelConfig = {
                .gpio_num   = Config::MOTOR_PWM_PINS[i],
                .speed_mode = LEDC_HIGH_SPEED_MODE,
                .channel    = (ledc_channel_t)Config::PWM_CHANNELS[i],
                .intr_type  = LEDC_INTR_DISABLE,
                .timer_sel  = LEDC_TIMER_0,
                .duty       = 0,
                .hpoint     = 0
            };
            ledc_channel_config(&channelConfig);
            motorWrite(i, Config::PWM_IDLE);
        }
    }
    
    void setupTachometers() {
        for (int i = 0; i < Config::NUM_MOTORS; i++) {
            pinMode(Config::TACH_PINS[i], INPUT_PULLUP);
            pulseCount[i] = 0;
            lastMotorTick[i] = millis();
        }
        
        attachInterrupt(digitalPinToInterrupt(Config::TACH_PINS[0]), onTach0, RISING);
        attachInterrupt(digitalPinToInterrupt(Config::TACH_PINS[1]), onTach1, RISING);
        attachInterrupt(digitalPinToInterrupt(Config::TACH_PINS[2]), onTach2, RISING);
    }
    
public:
    MotorController() {
        for (int i = 0; i < Config::NUM_MOTORS; i++) {
            actualRPM[i] = 0;
            motorPWM[i] = Config::PWM_IDLE;
        }
    }
    
    void initialize() {
        motorControlQueue = xQueueCreate(4, sizeof(MotorControlCommand));
        motorEventGroup = xEventGroupCreate();
        
        initializeLEDC();
        setupTachometers();
        createTasks();
        startTimers();
    }
    
    void motorWrite(int motorIndex, uint16_t pwm_us) {
        pwm_us = constrain(pwm_us, Config::PWM_MIN, Config::PWM_MAX);
        motorPWM[motorIndex] = pwm_us;
        
        uint32_t duty = (pwm_us * ((1 << Config::PWM_BITS) - 1)) / 20000;
        
        ledc_set_duty(LEDC_HIGH_SPEED_MODE,
                      (ledc_channel_t)Config::PWM_CHANNELS[motorIndex],
                      duty);
        ledc_update_duty(LEDC_HIGH_SPEED_MODE,
                         (ledc_channel_t)Config::PWM_CHANNELS[motorIndex]);
    }
    
    void mixer(float baseThrottle, float rollCorrection, float pitchCorrection) {
        motorWrite(0, (uint16_t)(baseThrottle + pitchCorrection));           // M1
        motorWrite(1, (uint16_t)(baseThrottle - 0.5f * pitchCorrection + rollCorrection)); // M2
        motorWrite(2, (uint16_t)(baseThrottle - 0.5f * pitchCorrection - rollCorrection)); // M3
    }
    
    // Méthodes d'accès aux données
    int getRPM(int motor) const { return actualRPM[motor]; }
    uint16_t getPWM(int motor) const { return motorPWM[motor]; }
    volatile unsigned long* getPulseCountArray() { return pulseCount; }
    int* getRPMArray() { return actualRPM; }
    volatile unsigned long* getLastTickArray() { return lastMotorTick; }
    QueueHandle_t getQueue() { return motorControlQueue; }
    EventGroupHandle_t getEventGroup() { return motorEventGroup; }
    
    void createTasks();
    void startTimers();
};

// ====== CLASSE COMMUNICATION ======
class CommunicationManager {
private:
    WiFiUDP udp;
    WiFiServer tcpServer;
    
    inline void putBEFloat(uint8_t* dst, float value) {
        uint32_t u;
        memcpy(&u, &value, 4);
        dst[0] = u >> 24;
        dst[1] = u >> 16;
        dst[2] = u >> 8;
        dst[3] = u;
    }
    
    inline float beFloat(const uint8_t* bytes) {
        uint32_t u = (uint32_t(bytes[0]) << 24) | (uint32_t(bytes[1]) << 16) |
                     (uint32_t(bytes[2]) << 8) | bytes[3];
        float f;
        memcpy(&f, &u, 4);
        return f;
    }
    
public:
    CommunicationManager() : tcpServer(Config::TCP_Z_PORT) {}
    
    void initialize() {
        WiFi.mode(WIFI_STA);
        WiFi.begin(Config::SSID, Config::PASSWORD);
        while (WiFi.status() != WL_CONNECTED) {
            delay(200);
        }
        
        udp.begin(Config::IMU_PORT);
        tcpServer.begin();
        
        Serial.println("Communication initialized");
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
    }
    
    bool checkTCPAltitudeCommand() {
        WiFiClient client = tcpServer.available();
        if (client) {
            if (client.connected() && client.available() >= 4) {
                uint8_t buffer[4];
                client.read(buffer, 4);
                Config::targetZ_cm = beFloat(buffer);
                client.stop();
                return true;
            }
            client.stop();
        }
        return false;
    }
    
    bool processUDPIMU(IMUProcessor& imu, float altitudeCm) {
        int packetSize = udp.parsePacket();
        if (packetSize >= 13) {
            uint8_t packet[13];
            udp.read(packet, 13);
            
            // Forward packet with altitude data
            uint8_t outPacket[17];
            memcpy(outPacket, packet, 13);
            putBEFloat(outPacket + 13, altitudeCm);
            
            udp.beginPacket(Config::GROUND_IP, Config::IMU_PORT);
            udp.write(outPacket, 17);
            udp.endPacket();
            
            // Process sensor data
            imu.processSensorData(packet[0], packet);
            return true;
        }
        return false;
    }
};

// ====== CLASSE PRINCIPALE TRICOPTER ======
class Tricopter {
protected: // Changé de private à protected pour l'héritage
    CommunicationManager comm;
    AltitudeSensor altSensor;
    IMUProcessor imu;
    MotorController motors;
    PIDController pidZ, pidRoll, pidPitch;
    
    float currentAltitude;
    uint32_t lastControlUpdate;
    uint8_t altitudeCounter;
    
public:
    Tricopter() : pidZ(Config::KP_Z, Config::KI_Z, Config::KD_Z),
                  pidRoll(Config::KP_ROLL, 0, 0),
                  pidPitch(Config::KP_PITCH, 0, 0),
                  currentAltitude(0),
                  lastControlUpdate(0),
                  altitudeCounter(0) {}
    
    void initialize() {
        Serial.begin(115200);
        Serial.println("Initializing Tricopter System...");
        
        comm.initialize();
        motors.initialize();
        
        Serial.println("System ready: Unified tricopter with brushless motor control + RPM monitoring");
    }
    
    virtual void update() { // Ajout de virtual pour l'héritage
        // Check TCP altitude command
        comm.checkTCPAltitudeCommand();
        
        // Process UDP IMU data
        comm.processUDPIMU(imu, currentAltitude);
        
        // Control loop at 250Hz
        uint32_t now = micros();
        float dt = (now - lastControlUpdate) * 1e-6f;
        if (dt < 0.004f) return;
        lastControlUpdate = now;
        
        // Update IMU filters
        imu.updateFilters(dt);
        
        // Update altitude at 50Hz (every 5th cycle)
        if (++altitudeCounter >= 5) {
            currentAltitude = altSensor.readDistance();
            altitudeCounter = 0;
        }
        
        // Compute control outputs
        float baseThrottle = Config::PWM_IDLE + 200 + 
                           pidZ.compute(Config::targetZ_cm, currentAltitude, dt);
        
        float rollCorrection = pidRoll.compute(0, -imu.getRoll(), dt);
        float pitchCorrection = pidPitch.compute(0, -imu.getPitch(), dt);
        
        // Apply motor mixing
        motors.mixer(baseThrottle, rollCorrection, pitchCorrection);
    }
};

// ====== IMPLÉMENTATION DES TÂCHES FREERTOS ======

// Variables globales pour les interruptions
static MotorController* g_motorController = nullptr;

// Fonctions d'interruption pour les tachymètres
void IRAM_ATTR onTach0() {
    if (g_motorController) {
        g_motorController->getPulseCountArray()[0]++;
    }
}

void IRAM_ATTR onTach1() {
    if (g_motorController) {
        g_motorController->getPulseCountArray()[1]++;
    }
}

void IRAM_ATTR onTach2() {
    if (g_motorController) {
        g_motorController->getPulseCountArray()[2]++;
    }
}

// Tâche série pour contrôle manuel des moteurs
void SerialTask(void* parameter) {
    MotorController* motors = (MotorController*)parameter;
    
    for (;;) {
        if (Serial.available()) {
            String line = Serial.readStringUntil('\n');
            line.trim();
            
            if (line.startsWith("sp")) {
                int values[Config::NUM_MOTORS];
                if (sscanf(line.c_str(), "sp %d %d %d",
                          &values[0], &values[1], &values[2]) == Config::NUM_MOTORS) {
                    
                    MotorControlCommand cmd;
                    for (int i = 0; i < Config::NUM_MOTORS; i++) {
                        cmd.pwm_values[i] = constrain(values[i], Config::PWM_MIN, Config::PWM_MAX);
                    }
                    xQueueSend(motors->getQueue(), &cmd, portMAX_DELAY);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Structure pour les paramètres des tâches moteur
struct TaskParams {
    int motorIndex;
    MotorController* controller;
};

// Contrôle et comptage RPM pour chaque moteur
void MotorControlTask(void* parameter) {
    TaskParams* params = (TaskParams*)parameter;
    int idx = params->motorIndex;
    MotorController* motors = params->controller;
    
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        
        // Lecture RPM
        volatile unsigned long* pulseCount = motors->getPulseCountArray();
        int* actualRPM = motors->getRPMArray();
        volatile unsigned long* lastTick = motors->getLastTickArray();
        
        noInterrupts();
        unsigned long pulses = pulseCount[idx];
        pulseCount[idx] = 0;
        interrupts();
        
        actualRPM[idx] = (pulses * 600UL) / 1; // PULSES_PER_REV = 1
        lastTick[idx] = millis();
        
        // Traitement des commandes série
        MotorControlCommand cmd;
        if (xQueueReceive(motors->getQueue(), &cmd, 0) == pdPASS) {
            for (int i = 0; i < Config::NUM_MOTORS; i++) {
                motors->motorWrite(i, cmd.pwm_values[i]);
            }
        }
        
        // Signal que ce moteur est prêt
        EventBits_t bit = (idx == 0 ? Config::MOTOR1_READY :
                          idx == 1 ? Config::MOTOR2_READY :
                                    Config::MOTOR3_READY);
        xEventGroupSetBits(motors->getEventGroup(), bit);
    }
}

// Rapport périodique RPM et PWM
void ReportTask(void* parameter) {
    MotorController* motors = (MotorController*)parameter;
    
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xEventGroupWaitBits(motors->getEventGroup(), Config::ALL_MOTORS_READY,
                           pdTRUE, true, portMAX_DELAY);
        
        Serial.printf("RPM: %4d,%4d,%4d | PWM: %4d,%4d,%4d μs\n",
                     motors->getRPM(0), motors->getRPM(1), motors->getRPM(2),
                     motors->getPWM(0), motors->getPWM(1), motors->getPWM(2));
    }
}

// Watchdog pour détecter les moteurs en panne
void WatchdogTask(void* parameter) {
    MotorController* motors = (MotorController*)parameter;
    volatile unsigned long* lastTick = motors->getLastTickArray();
    
    for (;;) {
        unsigned long now = millis();
        for (int i = 0; i < Config::NUM_MOTORS; i++) {
            if (now - lastTick[i] > Config::MOTOR_WATCHDOG_MS) {
                Serial.printf("[WD] Motor %d no pulse! Restarting...\n", i);
                delay(100);
                ESP.restart();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// Callbacks des timers
void MotorTimerCallback(TimerHandle_t timer) {
    int idx = (intptr_t)pvTimerGetTimerID(timer);
    String taskName = "MotorTask" + String(idx);
    TaskHandle_t handle = xTaskGetHandle(taskName.c_str());
    if (handle) {
        xTaskNotifyGive(handle);
    }
}

void ReportTimerCallback(TimerHandle_t timer) {
    TaskHandle_t handle = xTaskGetHandle("ReportTask");
    if (handle) {
        xTaskNotifyGive(handle);
    }
}

// Variables statiques pour les paramètres des tâches
static TaskParams taskParams[Config::NUM_MOTORS];

// Implémentation des méthodes de MotorController
void MotorController::createTasks() {
    g_motorController = this; // Pour les interruptions
    
    // Créer les tâches de contrôle moteur
    for (int i = 0; i < Config::NUM_MOTORS; i++) {
        taskParams[i].motorIndex = i;
        taskParams[i].controller = this;
        
        String taskName = "MotorTask" + String(i);
        xTaskCreate(MotorControlTask, taskName.c_str(),
                   2048, &taskParams[i], 2, NULL);
    }
    
    // Autres tâches
    xTaskCreate(SerialTask, "SerialTask", 4096, this, 1, NULL);
    xTaskCreate(ReportTask, "ReportTask", 2048, this, 1, NULL);
    xTaskCreate(WatchdogTask, "WatchdogTask", 2048, this, 3, NULL);
}

void MotorController::startTimers() {
    // Timers pour chaque moteur
    for (int i = 0; i < Config::NUM_MOTORS; i++) {
        String timerName = "MotorTimer" + String(i);
        motorTimers[i] = xTimerCreate(timerName.c_str(),
                                     pdMS_TO_TICKS(Config::MOTOR_PERIOD_MS),
                                     pdTRUE, (void*)i, MotorTimerCallback);
        xTimerStart(motorTimers[i], 0);
        lastMotorTick[i] = millis();
    }
    
    // Timer de rapport
    reportTimer = xTimerCreate("ReportTimer",
                              pdMS_TO_TICKS(Config::REPORT_PERIOD_MS),
                              pdTRUE, NULL, ReportTimerCallback);
    xTimerStart(reportTimer, 0);
}

// ====== CLASSE DIAGNOSTIQUE ======
class DiagnosticManager {
private:
    unsigned long lastDiagnostic;
    static const unsigned long DIAGNOSTIC_INTERVAL = 5000; // 5 secondes
    
public:
    DiagnosticManager() : lastDiagnostic(0) {}
    
    void printSystemStatus(const MotorController& motors, const IMUProcessor& imu, float altitude) {
        unsigned long now = millis();
        if (now - lastDiagnostic >= DIAGNOSTIC_INTERVAL) {
            lastDiagnostic = now;
            
            Serial.println("=== SYSTEM DIAGNOSTIC ===");
            Serial.printf("Target Altitude: %.2f cm\n", Config::targetZ_cm);
            Serial.printf("Current Altitude: %.2f cm\n", altitude);
            Serial.printf("Attitude - Roll: %.2f°, Pitch: %.2f°, Yaw: %.2f°\n", 
                         imu.getRoll(), imu.getPitch(), imu.getYaw());
            
            Serial.print("Motor Status: ");
            for (int i = 0; i < Config::NUM_MOTORS; i++) {
                Serial.printf("M%d[%d RPM, %d μs] ", i+1, motors.getRPM(i), motors.getPWM(i));
            }
            Serial.println();
            
            Serial.printf("Free Heap: %d bytes\n", ESP.getFreeHeap());
            Serial.printf("Uptime: %lu seconds\n", now / 1000);
            Serial.println("========================\n");
        }
    }
    
    void checkCriticalValues(float altitude, const MotorController& motors) {
        // Vérification d'altitude critique
        if (altitude < 10.0f || altitude > 500.0f) {
            Serial.println("WARNING: Altitude out of safe range!");
        }
        
        // Vérification des RPM moteurs
        for (int i = 0; i < Config::NUM_MOTORS; i++) {
            if (motors.getRPM(i) < 100 && motors.getPWM(i) > Config::PWM_IDLE + 100) {
                Serial.printf("WARNING: Motor %d RPM too low for PWM setting!\n", i+1);
            }
        }
        
        // Vérification de la mémoire
        if (ESP.getFreeHeap() < 10000) {
            Serial.println("WARNING: Low memory!");
        }
    }
};

// ====== CLASSE CALIBRATION ======
class CalibrationManager {
private:
    bool isCalibrating;
    unsigned long calibrationStart;
    int calibrationStep;
    
public:
    CalibrationManager() : isCalibrating(false), calibrationStart(0), calibrationStep(0) {}
    
    void startCalibration() {
        isCalibrating = true;
        calibrationStart = millis();
        calibrationStep = 0;
        Serial.println("Starting system calibration...");
    }
    
    bool isCalibrationActive() const {
        return isCalibrating;
    }
    
    void updateCalibration(MotorController& motors) {
        if (!isCalibrating) return;
        
        unsigned long elapsed = millis() - calibrationStart;
        
        switch (calibrationStep) {
            case 0: // Test moteurs à vide
                Serial.println("Step 1: Testing motors at idle...");
                for (int i = 0; i < Config::NUM_MOTORS; i++) {
                    motors.motorWrite(i, Config::PWM_IDLE);
                }
                if (elapsed > 3000) {
                    calibrationStep++;
                    calibrationStart = millis();
                }
                break;
                
            case 1: // Test moteurs à puissance moyenne
                Serial.println("Step 2: Testing motors at medium power...");
                for (int i = 0; i < Config::NUM_MOTORS; i++) {
                    motors.motorWrite(i, Config::PWM_IDLE + 200);
                }
                if (elapsed > 3000) {
                    calibrationStep++;
                    calibrationStart = millis();
                }
                break;
                
            case 2: // Retour au ralenti et fin
                Serial.println("Step 3: Returning to idle...");
                for (int i = 0; i < Config::NUM_MOTORS; i++) {
                    motors.motorWrite(i, Config::PWM_IDLE);
                }
                if (elapsed > 2000) {
                    isCalibrating = false;
                    Serial.println("Calibration complete!");
                }
                break;
        }
    }
};

// ====== VERSION ÉTENDUE DU TRICOPTER AVEC DIAGNOSTICS ======
class AdvancedTricopter : public Tricopter {
private:
    DiagnosticManager diagnostics;
    CalibrationManager calibration;
    bool emergencyStop;
    
public:
    AdvancedTricopter() : emergencyStop(false) {}
    
    void handleSerialCommands() {
        if (Serial.available()) {
            String command = Serial.readStringUntil('\n');
            command.trim();
            command.toLowerCase();
            
            if (command == "calibrate") {
                calibration.startCalibration();
            }
            else if (command == "emergency") {
                emergencyStop = !emergencyStop;
                Serial.println(emergencyStop ? "EMERGENCY STOP ACTIVATED" : "Emergency stop deactivated");
            }
            else if (command == "status") {
                // Force un diagnostic immédiat
                diagnostics.printSystemStatus(motors, imu, currentAltitude);
            }
            else if (command.startsWith("setz ")) {
                float newTarget = command.substring(5).toFloat();
                if (newTarget >= 0 && newTarget <= 500) {
                    Config::targetZ_cm = newTarget;
                    Serial.printf("Target altitude set to %.2f cm\n", newTarget);
                } else {
                    Serial.println("Invalid altitude range (0-500 cm)");
                }
            }
            else if (command == "help") {
                printHelp();
            }
        }
    }
    
    void printHelp() {
        Serial.println("\n=== AVAILABLE COMMANDS ===");
        Serial.println("calibrate - Start motor calibration");
        Serial.println("emergency - Toggle emergency stop");
        Serial.println("status - Print system status");
        Serial.println("setz <value> - Set target altitude (0-500 cm)");
        Serial.println("sp <m1> <m2> <m3> - Set motor PWM values directly");
        Serial.println("help - Show this help");
        Serial.println("==========================\n");
    }
    
    void safetyCheck() {
        // Arrêt d'urgence
        if (emergencyStop) {
            motors.mixer(Config::PWM_IDLE, 0, 0);
            return;
        }
        
        // Autres vérifications de sécurité
        diagnostics.checkCriticalValues(currentAltitude, motors);
    }
    
    void update() override {
        handleSerialCommands();
        safetyCheck();
        
        if (!calibration.isCalibrationActive() && !emergencyStop) {
            // Appel de la méthode parent pour le contrôle normal
            Tricopter::update();
        } else {
            calibration.updateCalibration(motors);
        }
        
        // Diagnostics périodiques
        diagnostics.printSystemStatus(motors, imu, currentAltitude);
    }
};

// ====== CLASSE DE CONFIGURATION RUNTIME ======
class RuntimeConfig {
private:
    struct ConfigData {
        float kp_z, ki_z, kd_z;
        float kp_roll, kp_pitch;
        uint16_t pwm_min, pwm_max, pwm_idle;
        float target_altitude;
    };
    
    ConfigData currentConfig;
    
public:
    RuntimeConfig() {
        loadDefaults();
    }
    
    void loadDefaults() {
        currentConfig.kp_z = Config::KP_Z;
        currentConfig.ki_z = Config::KI_Z;
        currentConfig.kd_z = Config::KD_Z;
        currentConfig.kp_roll = Config::KP_ROLL;
        currentConfig.kp_pitch = Config::KP_PITCH;
        currentConfig.pwm_min = Config::PWM_MIN;
        currentConfig.pwm_max = Config::PWM_MAX;
        currentConfig.pwm_idle = Config::PWM_IDLE;
        currentConfig.target_altitude = Config::targetZ_cm;
    }
    
    void updatePIDGains(float kp_z, float ki_z, float kd_z) {
        currentConfig.kp_z = kp_z;
        currentConfig.ki_z = ki_z;
        currentConfig.kd_z = kd_z;
        
        Config::KP_Z = kp_z;
        Config::KI_Z = ki_z;
        Config::KD_Z = kd_z;
    }
    
    void updateAttitudeGains(float kp_roll, float kp_pitch) {
        currentConfig.kp_roll = kp_roll;
        currentConfig.kp_pitch = kp_pitch;
        
        Config::KP_ROLL = kp_roll;
        Config::KP_PITCH = kp_pitch;
    }
    
    void printCurrentConfig() {
        Serial.println("=== CURRENT CONFIGURATION ===");
        Serial.printf("PID Z: P=%.3f, I=%.3f, D=%.3f\n", 
                     currentConfig.kp_z, currentConfig.ki_z, currentConfig.kd_z);
        Serial.printf("Attitude: P_Roll=%.3f, P_Pitch=%.3f\n", 
                     currentConfig.kp_roll, currentConfig.kp_pitch);
        Serial.printf("PWM Range: %d - %d μs (Idle: %d μs)\n", 
                     currentConfig.pwm_min, currentConfig.pwm_max, currentConfig.pwm_idle);
        Serial.printf("Target Altitude: %.2f cm\n", currentConfig.target_altitude);
        Serial.println("=============================\n");
    }
};

// ====== FICHIER PRINCIPAL - SETUP ET LOOP ======

// Instance globale du tricopter (choisir l'une des deux versions)
// Tricopter tricopter;              // Version simple
AdvancedTricopter tricopter;         // Version avancée avec diagnostics

void setup() {
    // Initialisation du système complet
    tricopter.initialize();
}

void loop() {
    // Mise à jour continue du système
    tricopter.update();
}

/*
=== GUIDE D'UTILISATION ===

1. COMPILATION :
   - Assurez-vous d'avoir toutes les bibliothèques ESP32 installées
   - Sélectionnez la carte ESP32 appropriée
   - Compilez et téléversez

2. COMMANDES SÉRIE DISPONIBLES :
   - "calibrate" : Lance la calibration automatique des moteurs
   - "emergency" : Active/désactive l'arrêt d'urgence
   - "status" : Affiche l'état complet du système
   - "setz 150" : Définit l'altitude cible à 150 cm
   - "sp 200 200 200" : Définit directement les valeurs PWM des moteurs
   - "help" : Affiche la liste des commandes

3. DIAGNOSTICS AUTOMATIQUES :
   - Rapports d'état toutes les 5 secondes
   - Surveillance des RPM moteurs
   - Vérification de l'altitude de sécurité
   - Monitoring de la mémoire libre

4. SÉCURITÉ :
   - Watchdog automatique pour redémarrage en cas de panne moteur
   - Arrêt d'urgence disponible par commande série
   - Limitations PWM pour protéger les ESC
   - Vérifications d'altitude critique

5. PERSONNALISATION :
   - Modifiez les gains PID dans la classe Config
   - Ajustez les pins dans Config::MOTOR_PWM_PINS et Config::TACH_PINS
   - Changez les paramètres réseau dans Config::SSID et Config::PASSWORD

6. STRUCTURE MODULAIRE :
   - Chaque classe peut être testée indépendamment
   - Ajout facile de nouvelles fonctionnalités
   - Code réutilisable pour d'autres projets

7. PERFORMANCES :
   - Boucle de contrôle à 250Hz
   - Mise à jour altitude à 50Hz
   - Tâches FreeRTOS optimisées pour temps réel
   - Interruptions hardware pour les tachymètres

=== FIN DU GUIDE ===
*/
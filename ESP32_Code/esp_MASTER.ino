#include <Arduino.h>
#include <esp_now.h>
#include <WiFi.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_MLX90640.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include <Wire.h>

#define MAX_SPEED 1.5f
#define WHEEL_RADIUS 0.099f
#define L_MOTOR_RX 15
#define L_MOTOR_TX 16
#define R_MOTOR_RX 17
#define R_MOTOR_TX 18

#define IMU_SDA 6
#define IMU_SCL 7
#define MLX_SDA 8
#define MLX_SCL 9

#define Red_PIN 35
#define Green_PIN 0
#define Blue_PIN 45
#define LED_ON  LOW
#define LED_OFF HIGH

#define VOLTAGE_PIN 11

#define SEALEVELPRESSURE_HPA (1013.25)

const float BASELINE_UP_ALPHA = 0.08f;
const float BASELINE_DOWN_ALPHA = 0.002f;
const float BASELINE_RESYNC_ALPHA = 0.05f;
const float DERIV_ALPHA = 0.5f;
const float DROP_GAIN = 350.0f;
const float DROP_THRESH = -0.005f;
const float RECOVERY_THRESH = 0.003f;
const float RECOVERY_DECAY = 0.55f;

TwoWire I2C_IMU = TwoWire(0);
TwoWire I2C_MLX = TwoWire(1);

#pragma pack(push, 1)
struct ImuData {
    uint8_t header[2] = {0xAA, 0xA1};
    float ax, ay, az;
    float gx, gy, gz;
    float qr, qi, qj, qk;
    uint8_t checksum;
};

struct OdomData {
    uint8_t header[2] = {0xAA, 0xA2};
    float L_angle, L_vel;
    float R_angle, R_vel;
    uint8_t checksum;
};

struct BmeData {
    uint8_t header[2] = {0xAA, 0xA3};
    float temp, press, hum, gas;
    uint8_t checksum;
};

struct MlxData {
    uint8_t header[2] = {0xAA, 0x55};
    float pixels[768];
    uint8_t checksum;
};

struct Battery {
    uint8_t header[2] = {0xAA, 0xA4};
    float voltage, percent;
    uint8_t checksum;
};
#pragma pack(pop)

Adafruit_BNO08x bno08x;
sh2_SensorValue_t sensorValue;

Adafruit_MLX90640 mlx;
float mlxFrame[32 * 24];

Adafruit_BME680 bme(&I2C_IMU);

ImuData imuPacket;
OdomData odomPacket;
BmeData bmePacket;
MlxData mlxPacket;
Battery batteryPacket;

float imu_ax = 0, imu_ay = 0, imu_az = 0;
float imu_gx = 0, imu_gy = 0, imu_gz = 0;
float imu_qr = 1.0, imu_qi = 0, imu_qj = 0, imu_qk = 0;

float odom_L_angle = 0.0f, odom_L_vel = 0.0f;
float odom_R_angle = 0.0f, odom_R_vel = 0.0f;

bool bnoInitOk = false;
bool mlxInitOk = false;
bool bmeInitOk = false;
bool lastButton1 = 0;

typedef struct struct_message {
    uint16_t pot1;
    uint16_t pot2;
    uint8_t button1;
    uint8_t button2;
} struct_message;

volatile struct_message incomingData;
volatile unsigned long lastRcReceive = 0;

char inputBuffer[128];
uint8_t inputIdx = 0;

char lMotorBuffer[64];
uint8_t lMotorIdx = 0;

char rMotorBuffer[64];
uint8_t rMotorIdx = 0;

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
    if (len == sizeof(struct_message)) {
        memcpy((void*)&incomingData, data, sizeof(incomingData));
        lastRcReceive = millis();
    }
}

void setLed(bool r, bool g, bool b) {
    digitalWrite(Red_PIN,   r ? LED_ON : LED_OFF);
    digitalWrite(Green_PIN, g ? LED_ON : LED_OFF);
    digitalWrite(Blue_PIN,  b ? LED_ON : LED_OFF);
}

bool imuDataValid() {
    return !(imu_ax == 0 && imu_ay == 0 && imu_az == 0 &&
             imu_gx == 0 && imu_gy == 0 && imu_gz == 0 &&
             imu_qi == 0 && imu_qj == 0 && imu_qk == 0);
}

void updateStatusLed() {
    if (imuDataValid() && mlxInitOk && bmeInitOk) setLed(true, true, true);
    else if (!imuDataValid()) setLed(true, false, false);
    else if (!mlxInitOk) setLed(true, false, true);
    else if (!bmeInitOk) setLed(true, true, false);
}

void sendToMotors(float vL_ms, float vR_ms) {
    vL_ms = constrain(vL_ms, -MAX_SPEED, MAX_SPEED);
    vR_ms = constrain(vR_ms, -MAX_SPEED, MAX_SPEED);
    
    Serial0.print("T"); Serial0.println(-(vL_ms / WHEEL_RADIUS), 2);
    Serial1.print("T"); Serial1.println((vR_ms / WHEEL_RADIUS), 2);
}

void parseOdom(char* cmd, float &angle, float &vel) {
    if (cmd[0] == 'O' && cmd[1] == ' ') {
        char* space = strchr(cmd + 2, ' ');
        if (space) {
            *space = '\0';
            angle = atof(cmd + 2);
            vel = atof(space + 1);
        }
    }
}

void processRosCommand(char* cmd) {
    if (cmd[0] == 'M' && cmd[1] == ',' && incomingData.button1 == 1) {
        char* secondComma = strchr(cmd + 2, ',');
        if (secondComma) {
            *secondComma = '\0';
            float vL = atof(cmd + 2);
            float vR = atof(secondComma + 1);
            sendToMotors(vL, vR);
        }
    }
}

void applyChecksum(uint8_t *packet, size_t length) {
    uint8_t checksum = 0;
    for (size_t i = 0; i < length - 1; i++) {
        checksum ^= packet[i];
    }
    packet[length - 1] = checksum;
}

void setup() {
    pinMode(Red_PIN, OUTPUT);
    pinMode(Green_PIN, OUTPUT);
    pinMode(Blue_PIN, OUTPUT);
    pinMode(VOLTAGE_PIN, INPUT);
    setLed(false, true, false);

    Serial.setRxBufferSize(4096);
    Serial.setTxBufferSize(8192);
    Serial.setTxTimeoutMs(0);   
    Serial.begin(230400);

    Serial0.begin(115200, SERIAL_8N1, L_MOTOR_RX, L_MOTOR_TX);
    Serial1.begin(115200, SERIAL_8N1, R_MOTOR_RX, R_MOTOR_TX);

    delay(500);

    I2C_IMU.begin(IMU_SDA, IMU_SCL, 400000);
    I2C_MLX.begin(MLX_SDA, MLX_SCL, 400000);

    if (bme.begin(0x76)) {
        bmeInitOk = true;
        bme.setTemperatureOversampling(BME680_OS_8X);
        bme.setHumidityOversampling(BME680_OS_2X);
        bme.setPressureOversampling(BME680_OS_NONE);
        bme.setIIRFilterSize(BME680_FILTER_SIZE_0);
        bme.setGasHeater(400, 150);
    }

    delay(100);

    if (bno08x.begin_I2C(0x4A, &I2C_IMU)) {
        bnoInitOk = true;
        bno08x.enableReport(SH2_ACCELEROMETER, 100000);
        bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 100000);
        bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 100000);
    }

    if (mlx.begin(MLX90640_I2CADDR_DEFAULT, &I2C_MLX)) {
        mlxInitOk = true;
        mlx.setMode(MLX90640_CHESS);
        mlx.setResolution(MLX90640_ADC_18BIT);
        mlx.setRefreshRate(MLX90640_4_HZ);
    }

    WiFi.mode(WIFI_STA);
    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb((esp_now_recv_cb_t)OnDataRecv);
    }
}

void loop() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') { 
            inputBuffer[inputIdx] = '\0'; 
            processRosCommand(inputBuffer); 
            inputIdx = 0; 
        }
        else if (inputIdx < 127) {
            inputBuffer[inputIdx++] = c;
        } else {
            inputIdx = 0; 
        }
    }

    while (Serial0.available()) {
        char c = Serial0.read();
        if (c == '\n') { 
            lMotorBuffer[lMotorIdx] = '\0'; 
            parseOdom(lMotorBuffer, odom_L_angle, odom_L_vel); 
            lMotorIdx = 0; 
        }
        else if (lMotorIdx < 63) {
            lMotorBuffer[lMotorIdx++] = c;
        } else {
            lMotorIdx = 0; 
        }
    }

    while (Serial1.available()) {
        char c = Serial1.read();
        if (c == '\n') { 
            rMotorBuffer[rMotorIdx] = '\0'; 
            parseOdom(rMotorBuffer, odom_R_angle, odom_R_vel); 
            rMotorIdx = 0; 
        }
        else if (rMotorIdx < 63) {
            rMotorBuffer[rMotorIdx++] = c;
        } else {
            rMotorIdx = 0; 
        }
    }

    if (bnoInitOk && bno08x.wasReset()) {
        bno08x.enableReport(SH2_ACCELEROMETER, 100000);
        bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 100000);
        bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 100000);
    }

    while (bnoInitOk && bno08x.getSensorEvent(&sensorValue)) {
        switch (sensorValue.sensorId) {
            case SH2_ACCELEROMETER:
                imu_ax = sensorValue.un.accelerometer.x; imu_ay = sensorValue.un.accelerometer.y; imu_az = sensorValue.un.accelerometer.z; break;
            case SH2_GYROSCOPE_CALIBRATED:
                imu_gx = sensorValue.un.gyroscope.x; imu_gy = sensorValue.un.gyroscope.y; imu_gz = sensorValue.un.gyroscope.z; break;
            case SH2_GAME_ROTATION_VECTOR:
                imu_qr = sensorValue.un.gameRotationVector.real; imu_qi = sensorValue.un.gameRotationVector.i; 
                imu_qj = sensorValue.un.gameRotationVector.j; imu_qk = sensorValue.un.gameRotationVector.k; break;
        }
    }

    static unsigned long lastBmeRequest = 0;
    static unsigned long lastBmeReadMs = 0;
    static bool bmeReading = false;
    static uint32_t bmeEndTime = 0;

    static bool bmeFirstRead = true;
    static float gasBaseline = 0.0f;
    static float prevGas = 0.0f;
    static float relDerivFilt = 0.0f;
    static float gasIndex = 0.0f;

    if (bmeInitOk) {
        if (!bmeReading && millis() - lastBmeRequest >= 1500) {
            bmeEndTime = bme.beginReading();
            if (bmeEndTime != 0) bmeReading = true;
        } 
        else if (bmeReading && millis() >= bmeEndTime) {
            if (bme.endReading()) {
                unsigned long now = millis();
                float rawGas = bme.gas_resistance / 1000.0f;

                if (rawGas > 0.0f) {
                    if (bmeFirstRead) {
                        gasBaseline = rawGas;
                        prevGas = rawGas;
                        lastBmeReadMs = now;
                        bmeFirstRead = false;
                    }

                    float dt = (now - lastBmeReadMs) / 1000.0f;
                    if (dt < 0.1f) dt = 0.1f;
                    lastBmeReadMs = now;

                    float relDeriv = ((rawGas - prevGas) / prevGas) / dt;
                    relDerivFilt = DERIV_ALPHA * relDeriv + (1.0f - DERIV_ALPHA) * relDerivFilt;
                    prevGas = rawGas;

                    if (rawGas > gasBaseline) {
                        gasBaseline = BASELINE_UP_ALPHA * rawGas + (1.0f - BASELINE_UP_ALPHA) * gasBaseline;
                    } else if (gasIndex < 1.0f && relDerivFilt >= DROP_THRESH) {
                        gasBaseline = BASELINE_RESYNC_ALPHA * rawGas + (1.0f - BASELINE_RESYNC_ALPHA) * gasBaseline;
                    } else {
                        gasBaseline = BASELINE_DOWN_ALPHA * rawGas + (1.0f - BASELINE_DOWN_ALPHA) * gasBaseline;
                    }

                    float dropRatio = (gasBaseline - rawGas) / gasBaseline;
                    if (dropRatio < 0.0f) dropRatio = 0.0f;

                    if (relDerivFilt < DROP_THRESH) {
                        float target = dropRatio * 100.0f + (-relDerivFilt) * DROP_GAIN;
                        if (target > gasIndex) {
                            gasIndex = target;
                        }
                    } else if (relDerivFilt > RECOVERY_THRESH) {
                        gasIndex *= RECOVERY_DECAY;
                        if (gasIndex < 1.0f) gasIndex = 0.0f;
                    }

                    if (gasIndex > 100.0f) gasIndex = 100.0f;
                }

                bmePacket.temp = bme.temperature;
                bmePacket.press = 0.0f;
                bmePacket.hum = bme.humidity;
                bmePacket.gas = gasIndex;
                applyChecksum((uint8_t*)&bmePacket, sizeof(BmeData));
                Serial.write((uint8_t*)&bmePacket, sizeof(BmeData));
            }
            bmeReading = false;
            lastBmeRequest = millis();
        }
    }

    static unsigned long lastMlxOut = 0;
    if (mlxInitOk && millis() - lastMlxOut >= 2000) { 
        lastMlxOut = millis();
        if (mlx.getFrame(mlxFrame) == 0) {
            memcpy(mlxPacket.pixels, mlxFrame, sizeof(mlxPacket.pixels));
            applyChecksum((uint8_t*)&mlxPacket, sizeof(MlxData));
            Serial.write((uint8_t*)&mlxPacket, sizeof(MlxData));
        }
    }

    static unsigned long lastImu = 0;
    if (millis() - lastImu >= 5) {
        lastImu = millis();
        imuPacket.ax = imu_ax; imuPacket.ay = imu_ay; imuPacket.az = imu_az;
        imuPacket.gx = imu_gx; imuPacket.gy = imu_gy; imuPacket.gz = imu_gz;
        imuPacket.qr = imu_qr; imuPacket.qi = imu_qi; imuPacket.qj = imu_qj; imuPacket.qk = imu_qk;
        applyChecksum((uint8_t*)&imuPacket, sizeof(ImuData));
        Serial.write((uint8_t*)&imuPacket, sizeof(ImuData));
    }

    static unsigned long lastOdomOut = 0;
    if (millis() - lastOdomOut >= 10) {
        lastOdomOut = millis();
        odomPacket.L_angle = odom_L_angle;
        odomPacket.L_vel = odom_L_vel;
        odomPacket.R_angle = odom_R_angle;
        odomPacket.R_vel = odom_R_vel;
        applyChecksum((uint8_t*)&odomPacket, sizeof(OdomData));
        Serial.write((uint8_t*)&odomPacket, sizeof(OdomData));
    }

    static unsigned long lastBatteryOut = 0;
    if (millis() - lastBatteryOut >= 1000) {
        lastBatteryOut = millis();
        uint32_t sum_mv = 0;
        for (int i = 0; i < 32; i++) {
            sum_mv += analogReadMilliVolts(VOLTAGE_PIN);
        }
        float v_adc = (sum_mv / 32.0f) / 1000.0f;
        batteryPacket.voltage = v_adc * 22.6f;
        
        if (batteryPacket.voltage >= 42.0f) batteryPacket.percent = 100.0f;
        else if (batteryPacket.voltage <= 30.0f) batteryPacket.percent = 0.0f;
        else batteryPacket.percent = ((batteryPacket.voltage - 30.0f) / (42.0f - 30.0f)) * 100.0f;

        applyChecksum((uint8_t*)&batteryPacket, sizeof(Battery));
        Serial.write((uint8_t*)&batteryPacket, sizeof(Battery));
    }

    static unsigned long lastLedUpdate = 0;
    if (millis() - lastLedUpdate >= 200) {
        lastLedUpdate = millis();
        updateStatusLed();
    }

    static unsigned long lastMotorUpdate = 0;
    if (millis() - lastMotorUpdate > 50) {
        lastMotorUpdate = millis();

        if (millis() - lastRcReceive > 500) {
            sendToMotors(0, 0);
        } else if (incomingData.button1 == 0) {
            float throttle = map(incomingData.pot1, 0, 4095, -MAX_SPEED*100, MAX_SPEED*100) / 100.0f;
            float steering = map(incomingData.pot2, 0, 4095, -MAX_SPEED*50, MAX_SPEED*50) / 100.0f;

            if (abs(throttle) < 0.15) throttle = 0;
            if (abs(steering) < 0.15) steering = 0;

            sendToMotors(throttle + steering, throttle - steering);
        }
        lastButton1 = incomingData.button1;
    }
}
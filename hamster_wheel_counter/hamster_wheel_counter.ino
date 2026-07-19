/*
 * 仓鼠跑轮圈数计数器（Seeed Studio XIAO ESP32C3 / Arduino）
 *
 * 安装方式：
 *   1. 霍尔模块固定在跑轮上，随跑轮旋转。
 *   2. 磁铁固定在支架上。
 *   3. 霍尔模块每经过磁铁一次，计为一圈。
 *
 * 默认接线（数字霍尔模块）：
 *   VCC -> ESP32-C3 3V3
 *   GND -> ESP32-C3 GND
 *   DO  -> XIAO D2（芯片 GPIO4）
 *
 * SHT3x 温湿度模块接线：
 *   VCC -> XIAO 3V3
 *   GND -> XIAO GND
 *   SDA -> XIAO D4（芯片 GPIO6）
 *   SCL -> XIAO D5（芯片 GPIO7）
 *
 * 串口监视器：115200 波特率
 * 串口命令：输入 r 后回车，清零累计圈数。
 * Arduino IDE 板卡：XIAO_ESP32C3
 */

#include <Arduino.h>
#include <Wire.h>

// -------------------- 可修改参数 --------------------

// 霍尔模块数字输出接 XIAO 板上标注的 D2，对应 ESP32-C3 GPIO4。
// 请在 Arduino IDE 中选择 XIAO_ESP32C3，否则 D2 的板级定义可能不正确。
constexpr uint8_t HALL_PIN = D2;

// 当前霍尔模块检测到磁铁时 DO 变为低电平。
constexpr uint8_t HALL_ACTIVE_LEVEL = LOW;

// 跑轮直径，单位：米。当前跑轮直径为 26 cm。
constexpr float WHEEL_DIAMETER_M = 0.26f;

// 两圈之间允许的最小时间间隔，用来滤除同一次经过产生的重复脉冲。
// 150 ms 相当于最高约 400 圈/分钟；26 cm 跑轮在此转速下线速度
// 已超过 5.4 m/s，因此不会影响仓鼠正常跑动时的真实计数。
constexpr uint32_t MIN_TURN_INTERVAL_US = 150000;

// 检测到磁铁后，低电平必须连续稳定这么久才真正计数。
// 可过滤导线、电源或霍尔比较器造成的瞬间毛刺。
constexpr uint32_t HALL_ACTIVE_STABLE_US = 2000;

// 一次计数后，霍尔输出必须连续恢复高电平这么久，才允许计下一圈。
// 这可以过滤磁铁处在触发边缘时产生的高低电平抖动。
constexpr uint32_t HALL_RELEASE_STABLE_MS = 60;

// SHT30/SHT31/SHT35 等 SHT3x 系列使用 I2C 通信。
constexpr uint8_t SHT3X_SDA_PIN = D5;  // GPIO6
constexpr uint8_t SHT3X_SCL_PIN = D4;  // GPIO7
constexpr uint8_t SHT3X_ADDRESS_A = 0x44;
constexpr uint8_t SHT3X_ADDRESS_B = 0x45;
constexpr uint32_t SHT3X_I2C_FREQUENCY_HZ = 100000;
constexpr uint32_t SHT3X_I2C_TIMEOUT_MS = 5;

// 每 2 秒测量一次，减少传感器自热；高重复性测量最长等待 20 ms。
// 测量过程采用状态机等待，不会用 delay() 阻塞跑轮计数。
constexpr uint32_t SHT3X_SAMPLE_INTERVAL_MS = 2000;
constexpr uint32_t SHT3X_MEASUREMENT_TIME_MS = 20;
constexpr uint32_t SHT3X_RETRY_INTERVAL_MS = 5000;
constexpr uint8_t SHT3X_MAX_CONSECUTIVE_ERRORS = 3;

// 每隔多长时间向串口输出一次统计结果。
constexpr uint32_t REPORT_INTERVAL_MS = 1000;

// 超过这个时间没有新圈数时，当前转速显示为 0。
constexpr uint32_t STOP_TIMEOUT_MS = 3000;

// ----------------------------------------------------

constexpr float PI_F = 3.1415926f;
constexpr float WHEEL_CIRCUMFERENCE_M = PI_F * WHEEL_DIAMETER_M;

uint32_t totalTurns = 0;
uint32_t lastTriggerUs = 0;
uint32_t lastTurnPeriodUs = 0;
volatile bool hallRawActive = false;
volatile uint32_t hallRawChangedUs = 0;

uint32_t lastReportMs = 0;
uint32_t previousReportedTurns = 0;
bool hallArmed = true;

uint8_t sht3xAddress = 0;
bool sht3xMeasurementPending = false;
bool sht3xHasReading = false;
float temperatureC = 0.0f;
float humidityPercent = 0.0f;
uint32_t sht3xMeasurementStartedMs = 0;
uint32_t sht3xLastRequestMs = 0;
uint32_t sht3xLastProbeMs = 0;
uint8_t sht3xConsecutiveErrors = 0;

void IRAM_ATTR onHallChanged()
{
    // 中断只记录原始电平，不直接计数；稳定性判断在主循环中完成。
    hallRawActive = digitalRead(HALL_PIN) == HALL_ACTIVE_LEVEL;
    hallRawChangedUs = micros();
}

void serviceHallSensor()
{
    bool rawActiveSnapshot;
    uint32_t rawChangedSnapshotUs;

    noInterrupts();
    rawActiveSnapshot = hallRawActive;
    rawChangedSnapshotUs = hallRawChangedUs;
    interrupts();

    const uint32_t nowUs = micros();
    const uint32_t stableTimeUs = nowUs - rawChangedSnapshotUs;

    if (hallArmed &&
        rawActiveSnapshot &&
        stableTimeUs >= HALL_ACTIVE_STABLE_US) {
        // 无论这一脉冲最终是否通过最小圈周期判断，都先锁定。
        // 必须等磁铁稳定离开后，才可能记录下一圈。
        hallArmed = false;

        const uint32_t elapsedUs = nowUs - lastTriggerUs;

        if (lastTriggerUs == 0 || elapsedUs >= MIN_TURN_INTERVAL_US) {
            if (lastTriggerUs != 0) {
                lastTurnPeriodUs = elapsedUs;
            }

            lastTriggerUs = nowUs;
            totalTurns++;
        }
    }

    // 只有确认霍尔已经稳定回到无磁铁状态，才重新允许计数。
    if (!hallArmed &&
        !rawActiveSnapshot &&
        stableTimeUs >= HALL_RELEASE_STABLE_MS * 1000UL) {
        hallArmed = true;
    }
}

uint8_t calculateSht3xCrc(const uint8_t *data, size_t length)
{
    // Sensirion CRC-8：初始值 0xFF，多项式 0x31，无最终异或。
    uint8_t crc = 0xFF;

    for (size_t index = 0; index < length; index++) {
        crc ^= data[index];

        for (uint8_t bit = 0; bit < 8; bit++) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<uint8_t>((crc << 1U) ^ 0x31U);
            } else {
                crc = static_cast<uint8_t>(crc << 1U);
            }
        }
    }

    return crc;
}

bool isI2cDevicePresent(uint8_t address)
{
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

uint8_t findSht3xAddress()
{
    if (isI2cDevicePresent(SHT3X_ADDRESS_A)) {
        return SHT3X_ADDRESS_A;
    }

    if (isI2cDevicePresent(SHT3X_ADDRESS_B)) {
        return SHT3X_ADDRESS_B;
    }

    return 0;
}

void markSht3xCommunicationError(const char *reason)
{
    // 不继续展示上一次的旧数据；下一次有效测量后会自动恢复。
    sht3xHasReading = false;

    if (sht3xConsecutiveErrors < UINT8_MAX) {
        sht3xConsecutiveErrors++;
    }

    if (sht3xConsecutiveErrors == 1) {
        Serial.printf("SHT3x 读取失败：%s；将自动重试。\n", reason);
    }

    if (sht3xConsecutiveErrors >= SHT3X_MAX_CONSECUTIVE_ERRORS) {
        Serial.println("SHT3x 连续通信失败，暂时标记为离线。\n");
        sht3xAddress = 0;
        sht3xMeasurementPending = false;
        sht3xHasReading = false;
        sht3xLastProbeMs = millis();
    }
}

bool startSht3xMeasurement()
{
    // 0x2400：单次、高重复性、关闭时钟延展。
    Wire.beginTransmission(sht3xAddress);
    Wire.write(0x24);
    Wire.write(0x00);

    if (Wire.endTransmission() != 0) {
        return false;
    }

    sht3xMeasurementPending = true;
    sht3xMeasurementStartedMs = millis();
    return true;
}

bool finishSht3xMeasurement()
{
    uint8_t data[6];
    const size_t bytesRead = Wire.requestFrom(
        sht3xAddress,
        static_cast<size_t>(sizeof(data))
    );

    if (bytesRead != sizeof(data)) {
        while (Wire.available() > 0) {
            Wire.read();
        }
        return false;
    }

    for (size_t index = 0; index < sizeof(data); index++) {
        data[index] = static_cast<uint8_t>(Wire.read());
    }

    if (calculateSht3xCrc(&data[0], 2) != data[2] ||
        calculateSht3xCrc(&data[3], 2) != data[5]) {
        return false;
    }

    const uint16_t rawTemperature =
        (static_cast<uint16_t>(data[0]) << 8U) | data[1];
    const uint16_t rawHumidity =
        (static_cast<uint16_t>(data[3]) << 8U) | data[4];

    temperatureC = -45.0f + 175.0f * rawTemperature / 65535.0f;
    humidityPercent = 100.0f * rawHumidity / 65535.0f;

    // 理论转换范围为 0～100 %RH；再限制一次可避免显示浮点边界误差。
    if (humidityPercent < 0.0f) {
        humidityPercent = 0.0f;
    } else if (humidityPercent > 100.0f) {
        humidityPercent = 100.0f;
    }

    sht3xHasReading = true;
    sht3xConsecutiveErrors = 0;
    return true;
}

void serviceSht3xSensor()
{
    const uint32_t nowMs = millis();

    if (sht3xAddress == 0) {
        if (nowMs - sht3xLastProbeMs < SHT3X_RETRY_INTERVAL_MS) {
            return;
        }

        sht3xLastProbeMs = nowMs;
        sht3xAddress = findSht3xAddress();

        if (sht3xAddress != 0) {
            sht3xConsecutiveErrors = 0;
            sht3xLastRequestMs = nowMs - SHT3X_SAMPLE_INTERVAL_MS;
            Serial.printf(
                "已重新检测到 SHT3x，I2C 地址：0x%02X。\n",
                static_cast<unsigned>(sht3xAddress)
            );
        }

        return;
    }

    if (sht3xMeasurementPending) {
        if (nowMs - sht3xMeasurementStartedMs < SHT3X_MEASUREMENT_TIME_MS) {
            return;
        }

        sht3xMeasurementPending = false;
        if (!finishSht3xMeasurement()) {
            markSht3xCommunicationError("数据长度或 CRC 校验错误");
        }
        return;
    }

    if (nowMs - sht3xLastRequestMs >= SHT3X_SAMPLE_INTERVAL_MS) {
        sht3xLastRequestMs = nowMs;

        if (!startSht3xMeasurement()) {
            markSht3xCommunicationError("发送测量命令失败");
        }
    }
}

void resetCounter()
{
    const bool sensorIsActive = digitalRead(HALL_PIN) == HALL_ACTIVE_LEVEL;
    const uint32_t nowUs = micros();

    noInterrupts();
    totalTurns = 0;
    lastTriggerUs = 0;
    lastTurnPeriodUs = 0;
    hallRawActive = sensorIsActive;
    hallRawChangedUs = nowUs;
    interrupts();

    previousReportedTurns = 0;
    hallArmed = !sensorIsActive;
    Serial.println("累计圈数已清零。\n");
}

void handleSerialCommand()
{
    while (Serial.available() > 0) {
        const char command = static_cast<char>(Serial.read());

        if (command == 'r' || command == 'R') {
            resetCounter();
        }
    }
}

void printStatistics()
{
    uint32_t turnsSnapshot;
    uint32_t lastTriggerSnapshotUs;
    uint32_t periodSnapshotUs;

    // 创建一致的数据快照，避免读取时被中断函数修改。
    noInterrupts();
    turnsSnapshot = totalTurns;
    lastTriggerSnapshotUs = lastTriggerUs;
    periodSnapshotUs = lastTurnPeriodUs;
    interrupts();

    const uint32_t turnsSinceLastReport = turnsSnapshot - previousReportedTurns;
    previousReportedTurns = turnsSnapshot;

    const float totalDistanceM = turnsSnapshot * WHEEL_CIRCUMFERENCE_M;

    float currentRpm = 0.0f;
    const uint32_t nowUs = micros();
    const uint32_t timeSinceLastTurnUs = nowUs - lastTriggerSnapshotUs;

    if (lastTriggerSnapshotUs != 0 &&
        periodSnapshotUs != 0 &&
        timeSinceLastTurnUs <= STOP_TIMEOUT_MS * 1000UL) {
        currentRpm = 60000000.0f / periodSnapshotUs;
    }

    Serial.printf(
        "累计圈数: %lu | 最近1秒: %lu 圈 | 当前转速: %.1f RPM | 估算距离: %.2f m",
        static_cast<unsigned long>(turnsSnapshot),
        static_cast<unsigned long>(turnsSinceLastReport),
        currentRpm,
        totalDistanceM
    );

    if (sht3xHasReading) {
        Serial.printf(
            " | 温度: %.2f °C | 湿度: %.1f %%RH\n",
            temperatureC,
            humidityPercent
        );
    } else if (sht3xAddress != 0) {
        Serial.println(" | 温湿度: 等待有效测量");
    } else {
        Serial.println(" | 温湿度: 未检测到 SHT3x");
    }
}

void setup()
{
    Serial.begin(115200);

    // INPUT_PULLUP 适用于常见的低电平有效、开漏输出霍尔模块。
    pinMode(HALL_PIN, INPUT_PULLUP);
    hallRawActive = digitalRead(HALL_PIN) == HALL_ACTIVE_LEVEL;
    hallRawChangedUs = micros();
    hallArmed = !hallRawActive;
    attachInterrupt(
        digitalPinToInterrupt(HALL_PIN),
        onHallChanged,
        CHANGE
    );

    // 初始化 SHT3x 使用的 I2C 总线，并自动识别 0x44/0x45 地址。
    Wire.begin(SHT3X_SDA_PIN, SHT3X_SCL_PIN);
    Wire.setClock(SHT3X_I2C_FREQUENCY_HZ);
    Wire.setTimeOut(SHT3X_I2C_TIMEOUT_MS);
    sht3xAddress = findSht3xAddress();
    sht3xLastProbeMs = millis();

    if (sht3xAddress != 0) {
        // 让主循环立即发起第一次非阻塞测量。
        sht3xLastRequestMs = millis() - SHT3X_SAMPLE_INTERVAL_MS;
    }

    Serial.println();
    Serial.println("XIAO ESP32C3 仓鼠跑轮计数器已启动");
    Serial.printf("霍尔引脚: D2 (GPIO%u)\n", static_cast<unsigned>(HALL_PIN));
    Serial.printf("跑轮直径: %.1f cm\n", WHEEL_DIAMETER_M * 100.0f);
    Serial.printf("每圈距离: %.3f m\n", WHEEL_CIRCUMFERENCE_M);
    Serial.printf(
        "防重复计数: 最小圈周期 %lu ms，触发稳定 %lu us，释放稳定 %lu ms\n",
        static_cast<unsigned long>(MIN_TURN_INTERVAL_US / 1000UL),
        static_cast<unsigned long>(HALL_ACTIVE_STABLE_US),
        static_cast<unsigned long>(HALL_RELEASE_STABLE_MS)
    );

    if (sht3xAddress != 0) {
        Serial.printf(
            "SHT3x 已连接: SDA=D4, SCL=D5, I2C 地址=0x%02X\n",
            static_cast<unsigned>(sht3xAddress)
        );
    } else {
        Serial.println("未检测到 SHT3x；请检查 3V3/GND/SDA/SCL，程序将自动重试。");
    }

    Serial.println("输入 r 后回车可清零累计圈数。\n");

    lastReportMs = millis();
}

void loop()
{
    serviceHallSensor();
    serviceSht3xSensor();
    handleSerialCommand();

    const uint32_t nowMs = millis();
    if (nowMs - lastReportMs >= REPORT_INTERVAL_MS) {
        lastReportMs = nowMs;
        printStatistics();
    }
}

#ifndef MPU9250_H
#define MPU9250_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <string>

#include "GeneralTopic.h"
#include "MicroRosPublishers.h"
#include "MPU9250Registers.h"
#include "MPU9250Scaling.h"

#include "sensor_msgs/msg/imu.h"
#include "sensor_msgs/msg/magnetic_field.h"

// MPU-9250 / GY-9250 9-axis motion sensor over I2C.
//
// Publishes sensor_msgs/Imu (gyro in rad/s, accelerometer in m/s^2, real
// covariances derived from the datasheet noise densities) and, when the
// AK8963 magnetometer is enabled, sensor_msgs/MagneticField (tesla) on a
// second topic. The AK8963 is read through the MPU's internal I2C master:
// slave 0 is configured once to burst-read HXL..HZH+ST2 at the sample rate,
// and the callback just consumes EXT_SENS_DATA_00..06.
//
// Only I2C is implemented. The web UI no longer offers an SPI option; the
// MPU-9250 SPI path would need a separate driver (I2C_IF_DIS mode, CS/INT
// wiring) and is not part of this component.
class MPU9250
{
private:
    TwoWire *wire;
    uint8_t address;
    GeneralTopic *imuTopic;
    GeneralTopic *magTopic; // nullptr when the magnetometer is disabled
    MicroRosPublishers *publishers;
    std::string frame_id;

    int gyro_range_dps;
    int accel_range_g;
    bool magnetometer;
    uint8_t dlpf_cfg;

    // Per-axis covariance variances (rad^2/s^2, m^2/s^2, T^2).
    float gyro_var;
    float accel_var;
    float mag_var;

    // AK8963 factory sensitivity adjustment bytes (ASA X/Y/Z).
    uint8_t asa[3];

    bool initialized = false;

    bool initTopics();
    bool registerCallbacks();
    bool configureSensor();
    bool configureMagnetometer();
    bool writeReg(uint8_t reg, uint8_t value);
    bool readRegs(uint8_t reg, uint8_t *buffer, uint8_t count);
    bool readAccelGyro(int16_t *accel, int16_t *gyro);
    bool readMagRaw(int16_t *mag);

    void imuCallback(rcl_timer_t *timer, int64_t last_call_time);
    void magCallback(rcl_timer_t *timer, int64_t last_call_time);

public:
    struct MPU9250FactoryResult
    {
        MPU9250 *imu;
        GeneralTopic *imuTopic;
        GeneralTopic *magTopic;
    };

    MPU9250(TwoWire *wire, uint8_t address, GeneralTopic *imuTopic, GeneralTopic *magTopic,
            MicroRosPublishers *publishers, const std::string &frameId, int gyroRangeDps,
            int accelRangeG, bool magnetometer, uint8_t dlpfCfg, float gyroVar,
            float accelVar, float magVar);
    ~MPU9250();

    bool isInitialized() const { return initialized; }

    static MPU9250FactoryResult createFromJsonIMU(
        const char *name,
        JsonObject &component,
        MicroRosPublishers *publishers);
};

#endif // MPU9250_H

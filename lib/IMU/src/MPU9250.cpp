#include "MPU9250.h"

#include <rosidl_runtime_c/string_functions.h>

namespace
{
    void imuInit(void *msg)
    {
        sensor_msgs__msg__Imu__init((sensor_msgs__msg__Imu *)msg);
    }

    void imuFini(void *msg)
    {
        sensor_msgs__msg__Imu__fini((sensor_msgs__msg__Imu *)msg);
    }

    void magInit(void *msg)
    {
        sensor_msgs__msg__MagneticField__init((sensor_msgs__msg__MagneticField *)msg);
    }

    void magFini(void *msg)
    {
        sensor_msgs__msg__MagneticField__fini((sensor_msgs__msg__MagneticField *)msg);
    }
}

MPU9250::MPU9250(TwoWire *wire, uint8_t address, GeneralTopic *imuTopic, GeneralTopic *magTopic,
                 MicroRosPublishers *publishers, const std::string &frameId, int gyroRangeDps,
                 int accelRangeG, bool magnetometer, uint8_t dlpfCfg, float gyroVar,
                 float accelVar, float magVar)
    : wire(wire), address(address), imuTopic(imuTopic), magTopic(magTopic),
      publishers(publishers), frame_id(frameId), gyro_range_dps(gyroRangeDps),
      accel_range_g(accelRangeG), magnetometer(magnetometer), dlpf_cfg(dlpfCfg),
      gyro_var(gyroVar), accel_var(accelVar), mag_var(magVar)
{
    asa[0] = 128;
    asa[1] = 128;
    asa[2] = 128;

    if (wire == nullptr)
    {
        Serial.println("[MPU9250] Missing I2C bus.");
        return;
    }

    this->initialized = this->initTopics() &&
                        this->configureSensor() &&
                        (!this->magnetometer || this->configureMagnetometer()) &&
                        this->registerCallbacks();
}

MPU9250::~MPU9250()
{
}

bool MPU9250::initTopics()
{
    if (this->imuTopic == nullptr)
    {
        Serial.println("[MPU9250] Missing IMU topic storage.");
        return false;
    }

    sensor_msgs__msg__Imu *imu_msg = (sensor_msgs__msg__Imu *)this->imuTopic->getMsg();
    if (imu_msg == nullptr)
    {
        Serial.println("[MPU9250] Failed to allocate Imu message storage.");
        return false;
    }

    // No on-device fusion: orientation is not estimated, so the quaternion
    // stays zero and orientation_covariance[0] = -1 marks it invalid
    // (the convention EKF/imu_filter consumers use).
    imu_msg->orientation.x = 0.0;
    imu_msg->orientation.y = 0.0;
    imu_msg->orientation.z = 0.0;
    imu_msg->orientation.w = 0.0;
    for (int i = 0; i < 9; i++)
    {
        imu_msg->orientation_covariance[i] = 0.0;
    }
    imu_msg->orientation_covariance[0] = -1.0;

    // Diagonal (row-major 3x3) covariances from the datasheet noise model.
    imu_msg->angular_velocity_covariance[0] = (double)this->gyro_var;
    imu_msg->angular_velocity_covariance[4] = (double)this->gyro_var;
    imu_msg->angular_velocity_covariance[8] = (double)this->gyro_var;
    imu_msg->linear_acceleration_covariance[0] = (double)this->accel_var;
    imu_msg->linear_acceleration_covariance[4] = (double)this->accel_var;
    imu_msg->linear_acceleration_covariance[8] = (double)this->accel_var;

    if (!rosidl_runtime_c__String__assign(&imu_msg->header.frame_id, this->frame_id.c_str()))
    {
        Serial.println("[MPU9250] Failed to assign Imu frame_id.");
        return false;
    }

    if (this->magTopic != nullptr)
    {
        sensor_msgs__msg__MagneticField *mag_msg = (sensor_msgs__msg__MagneticField *)this->magTopic->getMsg();
        if (mag_msg == nullptr)
        {
            Serial.println("[MPU9250] Failed to allocate MagneticField message storage.");
            return false;
        }
        mag_msg->magnetic_field_covariance[0] = (double)this->mag_var;
        mag_msg->magnetic_field_covariance[4] = (double)this->mag_var;
        mag_msg->magnetic_field_covariance[8] = (double)this->mag_var;
        if (!rosidl_runtime_c__String__assign(&mag_msg->header.frame_id, this->frame_id.c_str()))
        {
            Serial.println("[MPU9250] Failed to assign MagneticField frame_id.");
            return false;
        }
    }

    return true;
}

bool MPU9250::registerCallbacks()
{
    if (!this->publishers->canRegisterPublisher())
    {
        Serial.println("[MPU9250] Not enough publisher capacity for the IMU topic.");
        return false;
    }

    Serial.println("[MPU9250] Registering Imu publisher callback");
    if (this->publishers->registerPublisher(
            this->imuTopic, [this](rcl_timer_t *timer, int64_t last_call_time)
            { this->imuCallback(timer, last_call_time); }) < 0)
    {
        return false;
    }

    if (this->magTopic != nullptr)
    {
        if (!this->publishers->canRegisterPublisher())
        {
            Serial.println("[MPU9250] Not enough publisher capacity for the magnetometer topic; rolling back.");
            this->publishers->unregisterLastPublisher();
            return false;
        }
        Serial.println("[MPU9250] Registering MagneticField publisher callback");
        if (this->publishers->registerPublisher(
                this->magTopic, [this](rcl_timer_t *timer, int64_t last_call_time)
                { this->magCallback(timer, last_call_time); }) < 0)
        {
            this->publishers->unregisterLastPublisher();
            return false;
        }
    }

    return true;
}

bool MPU9250::writeReg(uint8_t reg, uint8_t value)
{
    this->wire->beginTransmission(this->address);
    this->wire->write((uint8_t)reg);
    this->wire->write(value);
    return this->wire->endTransmission() == 0;
}

bool MPU9250::readRegs(uint8_t reg, uint8_t *buffer, uint8_t count)
{
    this->wire->beginTransmission(this->address);
    this->wire->write((uint8_t)reg);
    if (this->wire->endTransmission(false) != 0)
    {
        return false;
    }
    const uint8_t read = this->wire->requestFrom((int)this->address, (int)count);
    if (read != count)
    {
        return false;
    }
    for (uint8_t i = 0; i < count; i++)
    {
        buffer[i] = (uint8_t)this->wire->read();
    }
    return true;
}

bool MPU9250::configureSensor()
{
    // Verify the device is really an MPU-9250 before touching anything else.
    uint8_t who_am_i = 0;
    if (!this->readRegs(mpu9250::REG_WHO_AM_I, &who_am_i, 1) ||
        who_am_i != mpu9250::WHO_AM_I_VALUE)
    {
        Serial.printf("[MPU9250] WHO_AM_I mismatch at 0x%02X: got 0x%02X, expected 0x%02X.\n",
                      this->address, who_am_i, mpu9250::WHO_AM_I_VALUE);
        return false;
    }

    // Device reset, then wake up with the PLL (gyro Z) clock source.
    if (!this->writeReg(mpu9250::REG_PWR_MGMT_1, mpu9250::PWR_MGMT_1_RESET))
    {
        Serial.println("[MPU9250] Failed to reset the sensor.");
        return false;
    }
    delay(100);
    if (!this->writeReg(mpu9250::REG_PWR_MGMT_1, mpu9250::PWR_MGMT_1_CLKSEL_PLL_GYRO_Z) ||
        !this->writeReg(mpu9250::REG_PWR_MGMT_2, 0x00))
    {
        Serial.println("[MPU9250] Failed to wake up the sensor.");
        return false;
    }

    // Sample rate: 1 kHz / (1 + SMPLRT_DIV). DIV=9 gives 100 Hz, which also
    // drives how often the internal I2C master refreshes EXT_SENS_DATA.
    if (!this->writeReg(mpu9250::REG_SMPLRT_DIV, 9))
    {
        Serial.println("[MPU9250] Failed to set SMPLRT_DIV.");
        return false;
    }

    // DLPF: gyro and accelerometer both at the configured bandwidth.
    const uint8_t dlpf = (uint8_t)(this->dlpf_cfg & 0x07);
    if (!this->writeReg(mpu9250::REG_CONFIG, dlpf) ||
        !this->writeReg(mpu9250::REG_ACCEL_CONFIG2, dlpf))
    {
        Serial.println("[MPU9250] Failed to configure the DLPF.");
        return false;
    }

    // Full-scale ranges. GYRO_FS_SEL / AFS_SEL: 0=+-250 dps / +-2 g,
    // 1=+-500 / +-4, 2=+-1000 / +-8, 3=+-2000 / +-16. (A division shortcut
    // would be wrong here: the select codes are log2 steps, not linear.)
    int gyro_fs = 0;
    switch (this->gyro_range_dps)
    {
    case 500: gyro_fs = 1; break;
    case 1000: gyro_fs = 2; break;
    case 2000: gyro_fs = 3; break;
    default: gyro_fs = 0; break; // 250 (validated in the factory)
    }
    int accel_fs = 0;
    switch (this->accel_range_g)
    {
    case 4: accel_fs = 1; break;
    case 8: accel_fs = 2; break;
    case 16: accel_fs = 3; break;
    default: accel_fs = 0; break; // 2 (validated in the factory)
    }
    if (!this->writeReg(mpu9250::REG_GYRO_CONFIG, (uint8_t)(gyro_fs << mpu9250::FS_SEL_SHIFT)) ||
        !this->writeReg(mpu9250::REG_ACCEL_CONFIG, (uint8_t)(accel_fs << mpu9250::FS_SEL_SHIFT)))
    {
        Serial.println("[MPU9250] Failed to configure the full-scale ranges.");
        return false;
    }

    Serial.printf("[MPU9250] Configured: gyro +-%d dps, accel +-%d g, DLPF cfg %u (%.0f Hz).\n",
                  this->gyro_range_dps, this->accel_range_g, dlpf,
                  mpu9250::dlpfBandwidthHz(dlpf));
    return true;
}

bool MPU9250::configureMagnetometer()
{
    // Enable the MPU's internal I2C master and isolate ES_DA/ES_SCL.
    if (!this->writeReg(mpu9250::REG_USER_CTRL, mpu9250::USER_CTRL_I2C_MST_EN) ||
        !this->writeReg(mpu9250::REG_I2C_MST_CTRL, mpu9250::I2C_MST_CTRL_400KHZ))
    {
        Serial.println("[MPU9250] Failed to enable the internal I2C master.");
        return false;
    }

    // Helper lambda: one master-mode transaction against the AK8963.
    // Write order matters: ADDR, REG, DO, then CTRL (EN|len) triggers the
    // transfer with the data byte already latched.
    auto akWrite = [this](uint8_t reg, uint8_t value) -> bool
    {
        return this->writeReg(mpu9250::REG_I2C_SLV0_ADDR, mpu9250::AK8963_ADDRESS) &&
               this->writeReg(mpu9250::REG_I2C_SLV0_REG, reg) &&
               this->writeReg(mpu9250::REG_I2C_SLV0_DO, value) &&
               this->writeReg(mpu9250::REG_I2C_SLV0_CTRL, (uint8_t)(mpu9250::I2C_SLV0_CTRL_EN | 1));
    };

    auto akRead = [this](uint8_t reg, uint8_t count, uint8_t *dest) -> bool
    {
        if (!this->writeReg(mpu9250::REG_I2C_SLV0_ADDR, (uint8_t)(mpu9250::AK8963_ADDRESS | mpu9250::I2C_SLV_ADDR_READ)) ||
            !this->writeReg(mpu9250::REG_I2C_SLV0_REG, reg) ||
            !this->writeReg(mpu9250::REG_I2C_SLV0_CTRL, (uint8_t)(mpu9250::I2C_SLV0_CTRL_EN | count)))
        {
            return false;
        }
        // The internal master transfers at the sample rate (100 Hz with
        // SMPLRT_DIV=9, i.e. every 10 ms), so wait a full sample period plus
        // margin before consuming EXT_SENS_DATA.
        delay(15);
        return this->readRegs(mpu9250::REG_EXT_SENS_DATA_00, dest, count);
    };

    // Sanity check: the AK8963 must identify itself (WIA = 0x48) before we
    // trust anything it says.
    uint8_t wia = 0;
    if (!akRead(mpu9250::AK8963_REG_WIA, 1, &wia) || wia != mpu9250::AK8963_WIA_VALUE)
    {
        Serial.printf("[MPU9250] AK8963 WIA mismatch: got 0x%02X, expected 0x%02X.\n",
                      wia, mpu9250::AK8963_WIA_VALUE);
        return false;
    }

    // Power down, then read the factory sensitivity adjustment (ASA) bytes.
    if (!akWrite(mpu9250::AK8963_REG_CNTL1, mpu9250::AK8963_MODE_POWERDOWN))
    {
        Serial.println("[MPU9250] Failed to power down the AK8963.");
        return false;
    }
    delay(50);
    if (!akWrite(mpu9250::AK8963_REG_CNTL1, mpu9250::AK8963_MODE_FUSEROM))
    {
        Serial.println("[MPU9250] Failed to enter AK8963 fuse ROM mode.");
        return false;
    }
    delay(50);

    uint8_t fuse[3] = {128, 128, 128};
    if (!akRead(mpu9250::AK8963_REG_ASAX, 3, fuse))
    {
        Serial.println("[MPU9250] Failed to read the AK8963 ASA bytes; keeping 128 defaults.");
    }
    else
    {
        this->asa[0] = fuse[0];
        this->asa[1] = fuse[1];
        this->asa[2] = fuse[2];
        Serial.printf("[MPU9250] AK8963 ASA: %u %u %u.\n", fuse[0], fuse[1], fuse[2]);
    }

    if (!akWrite(mpu9250::AK8963_REG_CNTL1, mpu9250::AK8963_MODE_POWERDOWN))
    {
        Serial.println("[MPU9250] Failed to power down the AK8963 after fuse read.");
        return false;
    }
    delay(50);

    // 16-bit output, continuous measurement mode 2 (100 Hz).
    if (!akWrite(mpu9250::AK8963_REG_CNTL1,
                 (uint8_t)(mpu9250::AK8963_CNTL1_BIT_16 | mpu9250::AK8963_MODE_CONT2)))
    {
        Serial.println("[MPU9250] Failed to start AK8963 continuous mode.");
        return false;
    }
    delay(50);

    // Point slave 0 at the HXL..HZH+ST2 burst. From now on the MPU master
    // refreshes EXT_SENS_DATA_00..06 at the sample rate; the callback just
    // consumes them.
    if (!this->writeReg(mpu9250::REG_I2C_SLV0_ADDR, (uint8_t)(mpu9250::AK8963_ADDRESS | mpu9250::I2C_SLV_ADDR_READ)) ||
        !this->writeReg(mpu9250::REG_I2C_SLV0_REG, mpu9250::AK8963_REG_HXL) ||
        !this->writeReg(mpu9250::REG_I2C_SLV0_CTRL, (uint8_t)(mpu9250::I2C_SLV0_CTRL_EN | mpu9250::AK8963_BURST_BYTES)))
    {
        Serial.println("[MPU9250] Failed to configure the AK8963 burst read.");
        return false;
    }

    Serial.println("[MPU9250] Magnetometer enabled (AK8963, 100 Hz continuous).");
    return true;
}

bool MPU9250::readAccelGyro(int16_t *accel, int16_t *gyro)
{
    // Burst: ACCEL_XOUT_H..ACCEL_ZOUT_L (0x3B..0x40), TEMP (0x41..0x42),
    // GYRO_XOUT_H..GYRO_ZOUT_L (0x43..0x48). 14 bytes in one transaction.
    uint8_t buffer[14];
    if (!this->readRegs(0x3B, buffer, 14))
    {
        return false;
    }
    for (int i = 0; i < 3; i++)
    {
        accel[i] = (int16_t)(((uint16_t)buffer[2 * i] << 8) | buffer[2 * i + 1]);
        gyro[i] = (int16_t)(((uint16_t)buffer[8 + 2 * i] << 8) | buffer[9 + 2 * i]);
    }
    return true;
}

bool MPU9250::readMagRaw(int16_t *mag)
{
    // EXT_SENS_DATA_00..06 hold HXL,HXH,HYL,HYH,HZL,HZH,ST2 from the
    // burst the internal I2C master keeps refreshing at the sample rate.
    uint8_t buffer[mpu9250::AK8963_BURST_BYTES];
    if (!this->readRegs(mpu9250::REG_EXT_SENS_DATA_00, buffer, mpu9250::AK8963_BURST_BYTES))
    {
        return false;
    }
    // ST2 bit 3 (HOFL) signals a magnetic sensor overflow; the raw sample
    // is invalid in that case, so discard it like a failed I2C read.
    if (buffer[6] & 0x08)
    {
        return false;
    }
    // Unlike the MPU-9250 accel/gyro (big-endian), the AK8963 data
    // registers are little-endian (low byte first).
    for (int i = 0; i < 3; i++)
    {
        mag[i] = (int16_t)(((uint16_t)buffer[2 * i + 1] << 8) | buffer[2 * i]);
    }
    return true;
}

void MPU9250::imuCallback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)timer;
    (void)last_call_time;

    int16_t accel[3];
    int16_t gyro[3];
    if (!this->readAccelGyro(accel, gyro))
    {
        Serial.println("[MPU9250] Failed to read accel/gyro; skipping publish.");
        return;
    }

    int64_t time_ns = rmw_uros_epoch_nanos();
    // An unsynced epoch (boot sync failed) yields sec <= 0 and a wrapped
    // nanosec field: stamps billions of seconds off, which message filters
    // and tf2 drop. Skip the publish instead of flooding the host with
    // unusable samples; syncTimeIfDue() keeps retrying.
    if (time_ns <= 0)
    {
        static bool warned_unsynced = false;
        if (!warned_unsynced)
        {
            warned_unsynced = true;
            Serial.println("[MPU9250] Epoch not synchronized; skipping IMU publishes until the next successful time sync.");
        }
        return;
    }
    sensor_msgs__msg__Imu *msg = (sensor_msgs__msg__Imu *)this->imuTopic->getMsg();
    msg->header.stamp.sec = (int32_t)(time_ns / 1000000000);
    msg->header.stamp.nanosec = (uint32_t)(time_ns % 1000000000);

    msg->angular_velocity.x = mpu9250::rawGyroToRadPerSec(gyro[0], this->gyro_range_dps);
    msg->angular_velocity.y = mpu9250::rawGyroToRadPerSec(gyro[1], this->gyro_range_dps);
    msg->angular_velocity.z = mpu9250::rawGyroToRadPerSec(gyro[2], this->gyro_range_dps);

    msg->linear_acceleration.x = mpu9250::rawAccelToMps2(accel[0], this->accel_range_g);
    msg->linear_acceleration.y = mpu9250::rawAccelToMps2(accel[1], this->accel_range_g);
    msg->linear_acceleration.z = mpu9250::rawAccelToMps2(accel[2], this->accel_range_g);

    RCSOFTCHECK(rcl_publish(this->publishers->getPublisher(this->imuTopic->getID()), msg, NULL));
}

void MPU9250::magCallback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)timer;
    (void)last_call_time;

    int16_t mag[3];
    if (!this->readMagRaw(mag))
    {
        Serial.println("[MPU9250] Failed to read magnetometer; skipping publish.");
        return;
    }

    int64_t time_ns = rmw_uros_epoch_nanos();
    if (time_ns <= 0)
    {
        // Same guard as imuCallback(): never publish an unsynced stamp.
        return;
    }
    sensor_msgs__msg__MagneticField *msg = (sensor_msgs__msg__MagneticField *)this->magTopic->getMsg();
    msg->header.stamp.sec = (int32_t)(time_ns / 1000000000);
    msg->header.stamp.nanosec = (uint32_t)(time_ns % 1000000000);

    // Scale each raw sample with its own AK8963 ASA first, then align the
    // axes with the MPU-9250 accel/gyro frame (RM-MPU-9250A-00 §9.1): the
    // magnetometer is mounted rotated, so X_imu = Y_mag, Y_imu = X_mag and
    // Z_imu = -Z_mag. Publishing the raw AK8963 axes under frame_id imu_link
    // would feed future mag fusion (madgwick/EKF) a mirrored heading.
    const double mx = mpu9250::rawMagToTesla(mag[0], this->asa[0], true);
    const double my = mpu9250::rawMagToTesla(mag[1], this->asa[1], true);
    const double mz = mpu9250::rawMagToTesla(mag[2], this->asa[2], true);
    msg->magnetic_field.x = my;
    msg->magnetic_field.y = mx;
    msg->magnetic_field.z = -mz;

    RCSOFTCHECK(rcl_publish(this->publishers->getPublisher(this->magTopic->getID()), msg, NULL));
}

namespace
{
    // Parse the I2C address from either "0x68"-style strings or plain
    // numbers; returns false when the field is unusable.
    bool parseAddress(JsonVariant value, uint8_t &out)
    {
        if (value.is<const char *>())
        {
            const char *text = value.as<const char *>();
            if (text == nullptr || text[0] == '\0')
            {
                return false;
            }
            char *end = nullptr;
            const unsigned long parsed = strtoul(text, &end, 0);
            if (end == text || *end != '\0')
            {
                return false;
            }
            out = (uint8_t)parsed;
            return true;
        }
        if (value.is<int>())
        {
            out = (uint8_t)value.as<int>();
            return true;
        }
        return false;
    }
}

MPU9250::MPU9250FactoryResult MPU9250::createFromJsonIMU(
    const char *name,
    JsonObject &component,
    MicroRosPublishers *publishers)
{
    MPU9250FactoryResult result = {nullptr, nullptr, nullptr};

    Serial.printf("[createComponentIMU] Called for name: %s\n", name);

    // Extract the configuration. Every field is optional so a minimal
    // config keeps working; defaults follow the datasheet (DLPF 92 Hz,
    // +-250 dps, +-2 g, magnetometer on).
    int updateInterval = component["config"]["topicUpdateInterval"] | 20;
    const char *frameIdValue = component["config"]["frameId"] | "imu_link";
    int gyroRangeDps = component["config"]["gyroRangeDps"] | 250;
    int accelRangeG = component["config"]["accelRangeG"] | 2;
    bool magnetometer = component["config"]["publishMagnetometer"] | true;
    int dlpfCfg = component["config"]["dlpfCfg"] | 2;
    double gyroNoiseDps = component["config"]["gyroNoiseDpsSqrtHz"] | 0.01;
    double accelNoiseUg = component["config"]["accelNoiseUgSqrtHz"] | 300.0;
    double magNoiseUt = component["config"]["magNoiseUtRms"] | 1.0;

    uint8_t address = mpu9250::DEFAULT_ADDRESS;
    if (!parseAddress(component["config"]["address"], address))
    {
        address = mpu9250::DEFAULT_ADDRESS;
    }

    Serial.printf("[createComponentIMU] address: 0x%02X, gyro: +%d dps, accel: +%d g, "
                  "dlpf: %d, magnetometer: %s, frame: %s\n",
                  address, gyroRangeDps, accelRangeG, dlpfCfg,
                  magnetometer ? "on" : "off",
                  frameIdValue != nullptr ? frameIdValue : "<missing>");

    if (updateInterval <= 0)
    {
        Serial.println("[createComponentIMU] Invalid topic update interval.");
        return result;
    }
    if (gyroRangeDps != 250 && gyroRangeDps != 500 && gyroRangeDps != 1000 && gyroRangeDps != 2000)
    {
        Serial.println("[createComponentIMU] gyroRangeDps must be 250, 500, 1000 or 2000.");
        return result;
    }
    if (accelRangeG != 2 && accelRangeG != 4 && accelRangeG != 8 && accelRangeG != 16)
    {
        Serial.println("[createComponentIMU] accelRangeG must be 2, 4, 8 or 16.");
        return result;
    }
    if (dlpfCfg < 0 || dlpfCfg > 7)
    {
        Serial.println("[createComponentIMU] dlpfCfg must be within 0..7.");
        return result;
    }
    if (gyroNoiseDps <= 0.0 || accelNoiseUg <= 0.0 || magNoiseUt <= 0.0)
    {
        Serial.println("[createComponentIMU] Noise settings must be positive.");
        return result;
    }
    if (address != mpu9250::DEFAULT_ADDRESS && address != mpu9250::ALTERNATE_ADDRESS)
    {
        Serial.println("[createComponentIMU] The MPU-9250 only answers at 0x68 (AD0 low) or 0x69 (AD0 high).");
        return result;
    }

    // Extract the pin configuration. Prefer explicit sda/scl roles; fall
    // back to the order (SDA first, SCL second) for configs saved without
    // capabilities.
    JsonArray pinArray = component["pins"];
    Serial.printf("[createComponentIMU] pinArray size: %d\n", pinArray.size());
    if (pinArray.size() != 2)
    {
        Serial.println("[createComponentIMU] Exactly two I2C pins are required (SDA and SCL).");
        return result;
    }

    int sdaPin = -1;
    int sclPin = -1;
    for (int i = 0; i < pinArray.size(); i++)
    {
        const char *capability = pinArray[i]["capability"];
        int number = pinArray[i]["number"] | -1;
        if (capability != nullptr && strcmp(capability, "sda") == 0)
        {
            sdaPin = number;
        }
        else if (capability != nullptr && strcmp(capability, "scl") == 0)
        {
            sclPin = number;
        }
    }
    if (sdaPin < 0 || sclPin < 0)
    {
        sdaPin = pinArray[0]["number"] | -1;
        sclPin = pinArray[1]["number"] | -1;
    }

    if (sdaPin < 0 || sclPin < 0 || sdaPin == sclPin || sdaPin > 48 || sclPin > 48)
    {
        Serial.println("[createComponentIMU] sda and scl must be two different valid GPIO numbers (0-48).");
        return result;
    }

    // Covariance model: white noise density x sqrt(bandwidth), per axis.
    const float bandwidth = mpu9250::dlpfBandwidthHz((uint8_t)dlpfCfg);
    const float gyroVar = mpu9250::varianceFromDensity(
        (float)(gyroNoiseDps * 3.14159265358979 / 180.0), bandwidth);
    const float accelVar = mpu9250::varianceFromDensity(
        (float)(accelNoiseUg * 1.0e-6 * mpu9250::GRAVITY_M_S2), bandwidth);
    const float magVar = (float)(magNoiseUt * magNoiseUt * 1.0e-12); // uT^2 -> T^2

    // I2C bus. The ESP32-S3 supports Wire on any two GPIOs; 400 kHz matches
    // the MPU-9250 fast-mode limit.
    Wire.begin(sdaPin, sclPin);
    Wire.setClock(400000);

    // IMU topic: <name>_info carries sensor_msgs/Imu.
    std::string imuTopicName = std::string(name) + "_info";
    Serial.printf("[createComponentIMU] imuTopicName: %s\n", imuTopicName.c_str());
    result.imuTopic = new GeneralTopic(
        const_cast<char *>(imuTopicName.c_str()), imuTopicName.size() + 1,
        sizeof(sensor_msgs__msg__Imu), updateInterval,
        *rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__Imu(),
        imuInit, imuFini);

    // Magnetometer topic: <name>_mag carries sensor_msgs/MagneticField.
    if (magnetometer)
    {
        std::string magTopicName = std::string(name) + "_mag";
        Serial.printf("[createComponentIMU] magTopicName: %s\n", magTopicName.c_str());
        result.magTopic = new GeneralTopic(
            const_cast<char *>(magTopicName.c_str()), magTopicName.size() + 1,
            sizeof(sensor_msgs__msg__MagneticField), updateInterval,
            *rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__MagneticField(),
            magInit, magFini);
    }

    Serial.println("[createComponentIMU] Creating MPU9250 instance...");
    result.imu = new MPU9250(&Wire, address, result.imuTopic, result.magTopic, publishers,
                             frameIdValue != nullptr ? frameIdValue : "imu_link",
                             gyroRangeDps, accelRangeG, magnetometer, (uint8_t)dlpfCfg,
                             gyroVar, accelVar, magVar);
    if (!result.imu->isInitialized())
    {
        delete result.imu;
        delete result.imuTopic;
        delete result.magTopic;
        result = {nullptr, nullptr, nullptr};
        return result;
    }

    Serial.printf("[createComponentIMU] MPU9250 '%s' initialized.\n", name);
    return result;
}

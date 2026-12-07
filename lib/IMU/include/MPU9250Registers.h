#ifndef MPU9250_REGISTERS_H
#define MPU9250_REGISTERS_H

// Register map for the MPU-9250 9-axis sensor (gyro + accelerometer +
// AK8963 magnetometer) used by GY-9250 breakout boards.
//
// Sources: RM-MPU-9250A-00 (register map, rev 1.4), PS-MPU-9250A-01
// (product spec), MS1356-E-02 (AK8963C datasheet).
//
// Deliberately free of Arduino/micro-ROS dependencies so the host-side
// unit tests (test/test_mpu9250_scaling) can compile against it.

#include <stdint.h>

namespace mpu9250
{
    // --- I2C addresses -----------------------------------------------------
    constexpr uint8_t DEFAULT_ADDRESS = 0x68;   // AD0/SDO low
    constexpr uint8_t ALTERNATE_ADDRESS = 0x69; // AD0/SDO high
    constexpr uint8_t WHO_AM_I_VALUE = 0x68;    // MPU-9250 register 0x75

    // AK8963, reached through the MPU's internal I2C master.
    constexpr uint8_t AK8963_ADDRESS = 0x0C;
    constexpr uint8_t AK8963_WIA_VALUE = 0x48;

    // --- MPU-9250 registers ------------------------------------------------
    constexpr uint8_t REG_SMPLRT_DIV = 0x19;
    constexpr uint8_t REG_CONFIG = 0x1A;
    constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
    constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    constexpr uint8_t REG_ACCEL_CONFIG2 = 0x1D;
    constexpr uint8_t REG_I2C_MST_CTRL = 0x24;
    constexpr uint8_t REG_I2C_SLV0_ADDR = 0x25;
    constexpr uint8_t REG_I2C_SLV0_REG = 0x26;
    constexpr uint8_t REG_I2C_SLV0_DO = 0x63;
    constexpr uint8_t REG_I2C_SLV0_CTRL = 0x27;
    constexpr uint8_t REG_EXT_SENS_DATA_00 = 0x49;
    constexpr uint8_t REG_USER_CTRL = 0x6A;
    constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
    constexpr uint8_t REG_PWR_MGMT_2 = 0x6C;
    constexpr uint8_t REG_WHO_AM_I = 0x75;

    // --- MPU-9250 bit fields ------------------------------------------------
    constexpr uint8_t USER_CTRL_I2C_MST_EN = 0x20; // bit 5
    constexpr uint8_t PWR_MGMT_1_RESET = 0x80;    // bit 7, device reset
    constexpr uint8_t PWR_MGMT_1_CLKSEL_PLL_GYRO_Z = 0x01; // auto/PLL via gyro Z

    constexpr uint8_t I2C_MST_CTRL_400KHZ = 0x0D; // I2C_MST_CLK=13 -> 8MHz/20

    constexpr uint8_t I2C_SLV0_CTRL_EN = 0x80; // bit 7
    constexpr uint8_t I2C_SLV_ADDR_READ = 0x80; // R/W bit for SLV0_ADDR

    // Gyro/accel full-scale select bits [4:3] of GYRO_CONFIG / ACCEL_CONFIG.
    constexpr uint8_t FS_SEL_SHIFT = 3;

    // --- AK8963 registers and modes (CNTL1: D4=BIT, D3:0=MODE) ------------
    constexpr uint8_t AK8963_REG_WIA = 0x00;
    constexpr uint8_t AK8963_REG_ST1 = 0x02;
    constexpr uint8_t AK8963_REG_HXL = 0x03; // burst read: HXL..HZH + ST2
    constexpr uint8_t AK8963_REG_CNTL1 = 0x0A;
    constexpr uint8_t AK8963_REG_CNTL2 = 0x0B;
    constexpr uint8_t AK8963_REG_ASAX = 0x10; // ASAX/ASAY/ASAZ follow

    constexpr uint8_t AK8963_CNTL1_BIT_16 = 0x10; // D4: 16-bit output
    constexpr uint8_t AK8963_MODE_POWERDOWN = 0x00;
    constexpr uint8_t AK8963_MODE_SINGLE = 0x01;
    constexpr uint8_t AK8963_MODE_CONT1 = 0x02; // continuous measurement mode 1
    constexpr uint8_t AK8963_MODE_CONT2 = 0x06; // continuous measurement mode 2
    constexpr uint8_t AK8963_MODE_FUSEROM = 0x0F;
    constexpr uint8_t AK8963_CNTL2_SRST = 0x01;

    constexpr uint8_t AK8963_ST1_DRDY = 0x01; // data ready
    constexpr uint8_t AK8963_ST2_HOFL = 0x08; // magnetic overflow

    // Magnetometer burst length: HXL,HXH,HYL,HZH,HZL,HZH,ST2.
    constexpr uint8_t AK8963_BURST_BYTES = 7;
}

#endif // MPU9250_REGISTERS_H

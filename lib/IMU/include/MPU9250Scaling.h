#ifndef MPU9250_SCALING_H
#define MPU9250_SCALING_H

// Pure unit conversions for MPU-9250 / AK8963 raw register values.
//
// No Arduino/micro-ROS dependencies: the host-side unit test
// (test/test_mpu9250_scaling) compiles MPU9250Scaling.cpp directly and
// exercises exactly the math the firmware uses at publish time.
//
// Sensitivities from PS-MPU-9250A-01 and MS1356-E-02:
//   gyro: 131 LSB/(deg/s) at +-250 dps, scaled by range
//   accel: 16384 LSB/g at +-2 g, scaled by range
//   mag: 0.15 uT/LSB in 16-bit mode (0.6 uT/LSB in 14-bit mode),
//        corrected by the factory ASA sensitivity adjustment:
//        H_adj = H * ((ASA - 128) * 0.5 / 128 + 1)

#include <stdint.h>

namespace mpu9250
{
    // Gravity for the LSB/g -> m/s^2 conversion.
    constexpr float GRAVITY_M_S2 = 9.80665f;

    // Base sensitivities (LSB per unit) at the smallest full-scale range.
    // The 16-bit ADC maps full scale to +-32768 counts.
    constexpr float GYRO_LSB_PER_DPS_250 = 32768.0f / 250.0f; // 131.072
    constexpr float ACCEL_LSB_PER_G_2G = 16384.0f;            // exact

    // AK8963 sensitivity in uT/LSB.
    constexpr float MAG_UT_PER_LSB_16BIT = 0.15f;
    constexpr float MAG_UT_PER_LSB_14BIT = 0.6f;

    // LSB per (deg/s) for a gyro full-scale range in dps (250/500/1000/2000).
    float gyroLsbPerDps(int rangeDps);

    // LSB per g for an accelerometer full-scale range in g (2/4/8/16).
    float accelLsbPerG(int rangeG);

    // Raw signed 16-bit gyro count -> rad/s.
    float rawGyroToRadPerSec(int16_t raw, int rangeDps);

    // Raw signed 16-bit accel count -> m/s^2.
    float rawAccelToMps2(int16_t raw, int rangeG);

    // Factory sensitivity adjustment factor from one ASA fuse byte.
    float asaAdjustment(uint8_t asa);

    // Raw signed 16-bit mag count -> tesla for one axis, using that axis's
    // ASA fuse byte. 16-bit output mode: count x 0.15 uT/LSB. 14-bit mode:
    // the register already holds the 14-bit count (range +-8190), so it is
    // also used directly with 0.6 uT/LSB (MS1356-E-02 section 8.3.3).
    float rawMagToTesla(int16_t raw, uint8_t asa, bool sixteenBit);

    // DLPF bandwidth in Hz for a CONFIG/A_DLPF_CFG value (RM-MPU-9250A-00
    // table 3, FCHOICE_B=00 rows). Unknown values fall back to 0 (no filter
    // information), which callers treat as "unknown variance".
    float dlpfBandwidthHz(uint8_t dlpfCfg);

    // Per-axis covariance variance from a white noise density and the filter
    // bandwidth: var = density^2 * bandwidth. Densities use SI units
    // (rad/s/sqrt(Hz), m/s^2/sqrt(Hz), T/sqrt(Hz)).
    float varianceFromDensity(float density, float bandwidthHz);
}

#endif // MPU9250_SCALING_H

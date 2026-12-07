// Native unit tests for the MPU-9250 / AK8963 unit conversions
// (lib/IMU/src/MPU9250Scaling.cpp).
//
// Same isolation strategy as test_n10_parser: compile the REAL
// implementation file directly so the shipped code is exercised without
// the ESP32/Arduino/micro-ROS stack. MPU9250Scaling is deliberately
// dependency-free (only <stdint.h>), which is what makes this possible;
// see test/README and platformio.ini [env:native].
//
// Reference values come from PS-MPU-9250A-01 (sensitivity tables, noise
// densities) and MS1356-E-02 (AK8963 sensitivity and the ASA equation).

#include <unity.h>

#include <math.h>

// Compile the real unit under test into this translation unit.
#include "../../lib/IMU/src/MPU9250Scaling.cpp"

using namespace mpu9250;

// --- gyro ------------------------------------------------------------------

void test_gyro_sensitivity_scales_with_range()
{
    // Exact 16-bit sensitivity: 32768 counts per full scale.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 131.072f, gyroLsbPerDps(250));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 65.536f, gyroLsbPerDps(500));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 32.768f, gyroLsbPerDps(1000));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 16.384f, gyroLsbPerDps(2000));
    // Invalid ranges fall back to the +-250 dps sensitivity.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 131.072f, gyroLsbPerDps(0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 131.072f, gyroLsbPerDps(-1));
}

void test_gyro_raw_to_rad_per_sec()
{
    // Full scale +-250 dps maps to 32768 counts -> 250 deg/s. 32767 is one
    // count short, so allow a small tolerance.
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 250.0f * (float)(M_PI / 180.0), rawGyroToRadPerSec(32767, 250));
    // One LSB at +-2000 dps is 2000/32768 deg/s.
    TEST_ASSERT_FLOAT_WITHIN(1e-7f,
                             (float)((2000.0f / 32768.0f) * (M_PI / 180.0)),
                             rawGyroToRadPerSec(1, 2000));
    // Negative counts map to negative rates.
    TEST_ASSERT_TRUE(rawGyroToRadPerSec(-131, 250) < 0.0f);
}

// --- accelerometer -----------------------------------------------------------

void test_accel_sensitivity_scales_with_range()
{
    TEST_ASSERT_EQUAL_FLOAT(16384.0f, accelLsbPerG(2));
    TEST_ASSERT_EQUAL_FLOAT(8192.0f, accelLsbPerG(4));
    TEST_ASSERT_EQUAL_FLOAT(4096.0f, accelLsbPerG(8));
    TEST_ASSERT_EQUAL_FLOAT(2048.0f, accelLsbPerG(16));
    TEST_ASSERT_EQUAL_FLOAT(16384.0f, accelLsbPerG(0));
}

void test_accel_raw_to_mps2()
{
    // 16384 LSB = 1 g at +-2 g -> one Earth gravity.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, GRAVITY_M_S2, rawAccelToMps2(16384, 2));
    // Z-up at rest reads 16384 LSB on the Z axis.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 9.80665f, rawAccelToMps2(16384, 2));
    // Full scale +-8 g maps to 32768 counts, so 4096 LSB is again 1 g.
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, GRAVITY_M_S2, rawAccelToMps2(4096, 8));
    TEST_ASSERT_TRUE(rawAccelToMps2(-16384, 2) < 0.0f);
}

// --- magnetometer -------------------------------------------------------------

void test_asa_adjustment()
{
    // ASA = 128 is the neutral factory value -> factor 1.0.
    TEST_ASSERT_EQUAL_FLOAT(1.0f, asaAdjustment(128));
    // MS1356-E-02: factor = (ASA - 128) * 0.5 / 128 + 1.
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f + 127.0f * 0.5f / 128.0f, asaAdjustment(255));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f - 127.0f * 0.5f / 128.0f, asaAdjustment(1));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, asaAdjustment(0));
}

void test_mag_raw_to_tesla()
{
    // 16-bit mode: 0.15 uT/LSB, neutral ASA.
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.15e-6f, rawMagToTesla(1, 128, true));
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 100.0f * 0.15e-6f, rawMagToTesla(100, 128, true));
    // 14-bit mode: 0.6 uT/LSB, neutral ASA.
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.6e-6f, rawMagToTesla(1, 128, false));
    // ASA correction: ASA=160 -> (32*0.5/128+1) = 1.125.
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 100 * 0.15e-6f * 1.125f, rawMagToTesla(100, 160, true));
    // Negative counts map to negative fields.
    TEST_ASSERT_TRUE(rawMagToTesla(-100, 128, true) < 0.0f);
}

// --- DLPF / covariance ---------------------------------------------------------

void test_dlpf_bandwidth_table()
{
    TEST_ASSERT_EQUAL_FLOAT(250.0f, dlpfBandwidthHz(0));
    TEST_ASSERT_EQUAL_FLOAT(184.0f, dlpfBandwidthHz(1));
    TEST_ASSERT_EQUAL_FLOAT(92.0f, dlpfBandwidthHz(2));
    TEST_ASSERT_EQUAL_FLOAT(41.0f, dlpfBandwidthHz(3));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, dlpfBandwidthHz(4));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, dlpfBandwidthHz(5));
    TEST_ASSERT_EQUAL_FLOAT(5.0f, dlpfBandwidthHz(6));
    TEST_ASSERT_EQUAL_FLOAT(3600.0f, dlpfBandwidthHz(7));
}

void test_variance_from_density()
{
    // var = density^2 * bandwidth.
    TEST_ASSERT_EQUAL_FLOAT(4.0f, varianceFromDensity(2.0f, 1.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, varianceFromDensity(2.0f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, varianceFromDensity(2.0f, -1.0f));

    // Datasheet cross-check at DLPF_CFG=2 (92 Hz):
    // gyro 0.01 deg/s/sqrt(Hz) -> 0.096 deg/s RMS ~ the 0.1 deg/s-rms spec.
    const float gyro_density = 0.01f * (float)(M_PI / 180.0);
    const float gyro_var = varianceFromDensity(gyro_density, dlpfBandwidthHz(2));
    const float gyro_rms_dps = sqrtf(gyro_var) * 180.0f / (float)M_PI;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.1f, gyro_rms_dps);

    // accel 300 ug/sqrt(Hz) -> 2.88 mg RMS at 92 Hz (white-noise part of
    // the 8 mg-rms total spec).
    const float accel_density = 300.0e-6f * GRAVITY_M_S2;
    const float accel_var = varianceFromDensity(accel_density, dlpfBandwidthHz(2));
    const float accel_rms_mg = sqrtf(accel_var) / GRAVITY_M_S2 * 1000.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 2.88f, accel_rms_mg);
}

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_gyro_sensitivity_scales_with_range);
    RUN_TEST(test_gyro_raw_to_rad_per_sec);
    RUN_TEST(test_accel_sensitivity_scales_with_range);
    RUN_TEST(test_accel_raw_to_mps2);
    RUN_TEST(test_asa_adjustment);
    RUN_TEST(test_mag_raw_to_tesla);
    RUN_TEST(test_dlpf_bandwidth_table);
    RUN_TEST(test_variance_from_density);
    return UNITY_END();
}
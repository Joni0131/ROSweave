#include "MPU9250Scaling.h"

namespace mpu9250
{
    float gyroLsbPerDps(int rangeDps)
    {
        // The 16-bit ADC maps full scale to +-32768 counts, so the exact
        // sensitivity is 32768/range (131.07 LSB/(deg/s) at +-250 dps,
        // which the datasheet rounds to 131/65.5/32.8/16.4).
        if (rangeDps <= 0)
        {
            return GYRO_LSB_PER_DPS_250;
        }
        return 32768.0f / (float)rangeDps;
    }

    float accelLsbPerG(int rangeG)
    {
        // 16384 LSB/g at +-2 g, 2048 at +-16 g.
        if (rangeG <= 0)
        {
            return ACCEL_LSB_PER_G_2G;
        }
        return ACCEL_LSB_PER_G_2G * 2.0f / (float)rangeG;
    }

    float rawGyroToRadPerSec(int16_t raw, int rangeDps)
    {
        return ((float)raw / gyroLsbPerDps(rangeDps)) * (3.14159265358979f / 180.0f);
    }

    float rawAccelToMps2(int16_t raw, int rangeG)
    {
        return ((float)raw / accelLsbPerG(rangeG)) * GRAVITY_M_S2;
    }

    float asaAdjustment(uint8_t asa)
    {
        // MS1356-E-02: Hadj = H * ((ASA - 128) * 0.5 / 128 + 1).
        return ((float)((int)asa - 128) * 0.5f / 128.0f) + 1.0f;
    }

    float rawMagToTesla(int16_t raw, uint8_t asa, bool sixteenBit)
    {
        const float utPerLsb = sixteenBit ? MAG_UT_PER_LSB_16BIT : MAG_UT_PER_LSB_14BIT;
        return (float)raw * utPerLsb * asaAdjustment(asa) * 1.0e-6f;
    }

    float dlpfBandwidthHz(uint8_t dlpfCfg)
    {
        // RM-MPU-9250A-00 table 3 (FCHOICE_B = 00 rows).
        switch (dlpfCfg)
        {
        case 0: return 250.0f;
        case 1: return 184.0f;
        case 2: return 92.0f;
        case 3: return 41.0f;
        case 4: return 20.0f;
        case 5: return 10.0f;
        case 6: return 5.0f;
        case 7: return 3600.0f;
        default: return 0.0f;
        }
    }

    float varianceFromDensity(float density, float bandwidthHz)
    {
        if (bandwidthHz <= 0.0f)
        {
            return 0.0f;
        }
        return density * density * bandwidthHz;
    }
}

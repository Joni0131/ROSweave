#include "N10Parser.h"

#include <math.h>
#include <string.h>

namespace n10
{

    namespace
    {
        // Big-endian 16-bit load, as used for the angle and distance fields.
        inline uint16_t loadBE16(const uint8_t *p)
        {
            return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
        }

        // Vendor checksum: plain byte sum over bytes 0..56 (the vendor function
        // is named N10_CalCRC8 but does NOT compute a CRC).
        inline uint8_t byteSumChecksum(const uint8_t *pkt)
        {
            uint8_t sum = 0;
            for (size_t i = 0; i < kPacketSize - 1; i++)
            {
                sum = (uint8_t)(sum + pkt[i]);
            }
            return sum;
        }

        inline bool isFrameStart(const uint8_t *pkt)
        {
            return pkt[0] == 0xA5 && pkt[1] == 0x5A && pkt[2] == kPacketSize;
        }

        inline bool checksumOk(const uint8_t *pkt)
        {
            return byteSumChecksum(pkt) == pkt[kPacketSize - 1];
        }

        // Decode one checksum-validated 58-byte frame into a Packet.
        // Mirrors the reference parser in tools/n10_offline_test.py:
        //   - 0xFFFF distance means "no return" and the point is dropped;
        //   - packets with two or fewer valid points carry no angles (the
        //     vendor divides by valid_count - 1 and bails out early);
        //   - valid points are spread evenly across [start, end].
        void decodePacket(const uint8_t *pkt, Packet *out)
        {
            out->start_angle_deg = (float)loadBE16(pkt + 5) / 100.0f;
            out->end_angle_deg = (float)loadBE16(pkt + 55) / 100.0f;

            // Gather the valid points first so they can be spread evenly.
            uint16_t ranges[kPointsPerPacket];
            uint8_t intensities[kPointsPerPacket];
            size_t valid = 0;
            for (size_t k = 0; k < kPointsPerPacket; k++)
            {
                uint16_t raw = loadBE16(pkt + 7 + k * 3);
                if (raw == kNoReturn)
                {
                    continue;
                }
                ranges[valid] = raw;
                intensities[valid] = pkt[9 + k * 3];
                valid++;
            }

            out->point_count = 0;
            if (valid <= 2)
            {
                return;
            }

            float start = out->start_angle_deg;
            float end = out->end_angle_deg;
            float span = end - start;
            if (span < 0.0f)
            {
                span += 360.0f;
            }
            const float denom = (float)(valid - 1);

            for (size_t k = 0; k < valid; k++)
            {
                float angle = start + (span / denom) * (float)k;
                if (angle >= 360.0f)
                {
                    angle -= 360.0f;
                }
                out->points[k].angle_deg = angle;
                out->points[k].range_m = (float)ranges[k] / 1000.0f;
                out->points[k].intensity = intensities[k];
            }
            out->point_count = valid;
        }
    } // namespace

    // ------------------------------------------------------------ FrameDecoder

    void FrameDecoder::reset()
    {
        fill_ = 0;
        checksum_fail_ = 0;
        resync_bytes_ = 0;
    }

    size_t FrameDecoder::feed(const uint8_t *data, size_t len, Packet *out, size_t max_out)
    {
        size_t decoded = 0;

        for (size_t i = 0; i < len; i++)
        {
            buffer_[fill_++] = data[i];

            if (fill_ < kPacketSize)
            {
                continue;
            }

            // The buffer holds a full candidate frame. Accept it when the
            // magic, length byte and checksum all agree; otherwise drop the
            // oldest byte and keep the rest so a magic sequence straddling
            // the buffer edge is not lost.
            if (isFrameStart(buffer_) && checksumOk(buffer_))
            {
                if (decoded < max_out)
                {
                    decodePacket(buffer_, &out[decoded]);
                    decoded++;
                }
                fill_ = 0;
            }
            else
            {
                // The candidate window is not a valid frame. If its magic and
                // length byte were right, only the checksum failed - that is
                // corruption, not missing bytes. Discard one byte and retry
                // with the next, counting both for link triage.
                if (isFrameStart(buffer_))
                {
                    checksum_fail_++;
                }
                resync_bytes_++;
                memmove(buffer_, buffer_ + 1, kPacketSize - 1);
                fill_ = kPacketSize - 1;
            }
        }

        return decoded;
    }

    // ---------------------------------------------------------- ScanAccumulator

    ScanAccumulator::ScanAccumulator(size_t bins, float *ranges, float *intensities)
        : bins_(bins), ranges_(ranges), intensities_(intensities)
    {
        resetBins();
    }

    bool ScanAccumulator::willWrap(const Packet &pkt) const
    {
        if (!have_prev_)
        {
            return false;
        }
        // A real wrap moves the start angle backwards by nearly a full
        // revolution; require a jump larger than the guard band so jitter or
        // a duplicated packet cannot fake a revolution boundary.
        return pkt.start_angle_deg < prev_start_deg_ &&
               (prev_start_deg_ - pkt.start_angle_deg) >= kWrapGuardDeg;
    }

    void ScanAccumulator::addPacket(const Packet &pkt)
    {
        for (size_t k = 0; k < pkt.point_count; k++)
        {
            size_t bin = binFor(pkt.points[k].angle_deg);
            ranges_[bin] = pkt.points[k].range_m;
            intensities_[bin] = (float)pkt.points[k].intensity;
        }
        prev_start_deg_ = pkt.start_angle_deg;
        have_prev_ = true;
    }

    void ScanAccumulator::resetBins()
    {
        if (ranges_ == nullptr || intensities_ == nullptr)
        {
            return;
        }
        for (size_t i = 0; i < bins_; i++)
        {
            ranges_[i] = (float)INFINITY;
            intensities_[i] = 0.0f;
        }
    }

    void ScanAccumulator::reset()
    {
        resetBins();
        prev_start_deg_ = 0.0f;
        have_prev_ = false;
    }

    size_t ScanAccumulator::binFor(float angle_deg) const
    {
        // The N10 reports angles CLOCKWISE viewed from above (the vendor
        // driver's point cloud uses y = -range*sin(angle)), while
        // sensor_msgs/LaserScan defines +angle to the LEFT (counter-clockwise,
        // REP 103/105). Mirror the device angle through 360 - angle before
        // binning: device 0 deg stays on bin 0 (forward), but device 90 deg
        // (car's right) lands at -90 deg in the scan instead of +90 deg.
        // Without this the scan is mirrored left/right in RViz while the
        // front and rear still line up.
        float ros_deg = 360.0f - angle_deg;
        if (ros_deg >= 360.0f)
        {
            ros_deg -= 360.0f; // angle_deg == 0
        }
        if (ros_deg < 0.0f)
        {
            ros_deg = 0.0f;
        }
        size_t bin = (size_t)(ros_deg * (float)bins_ / 360.0f);
        if (bin >= bins_)
        {
            bin = bins_ - 1;
        }
        return bin;
    }

} // namespace n10
#ifndef N10_PARSER_H
#define N10_PARSER_H

// Pure, dependency-free parser for the LSLIDAR N10 UART protocol.
//
// This header intentionally includes nothing but <stddef.h>/<stdint.h> so the
// implementation can be compiled into host unit tests without the
// ESP32/Arduino/micro-ROS stack (see test/test_n10_parser). The Arduino-side
// component that owns the UART lives in N10Lidar.h.
//
// Wire format (58-byte packets, verified against a real capture with
// tools/n10_offline_test.py):
//
//   0..1    0xA5 0x5A            magic
//   2       58                   packet length
//   3..4    opaque               version/type
//   5..6    start angle          degrees * 100, big-endian
//   7..54   16 x 3-byte points   distance mm (big-endian, 0xFFFF = no return)
//                               + 1 intensity byte
//   55..56  end angle            degrees * 100, big-endian
//   57      checksum             sum of bytes 0..56, & 0xFF
//
// NOTE: the checksum is a plain byte sum. The vendor function is misleadingly
// named N10_CalCRC8 but does not compute a CRC; the plan table's "CRC8 poly
// 0x4D" does NOT match the device (0/2824 frames vs 2824/2824 for the byte
// sum on the 2026-12 capture).

#include <stddef.h>
#include <stdint.h>

namespace n10
{

    constexpr size_t kPacketSize = 58;
    constexpr size_t kPointsPerPacket = 16;
    constexpr uint16_t kNoReturn = 0xFFFF;

    // One decoded range measurement. Angles are device degrees in [0, 360).
    struct Point
    {
        float angle_deg;
        float range_m;
        uint8_t intensity;
    };

    // One decoded UART packet. Points are the *valid* measurements only
    // (no-return points dropped), spread evenly across the packet's sweep in
    // packet order, mirroring the vendor driver's data_processing().
    struct Packet
    {
        float start_angle_deg;
        float end_angle_deg;
        size_t point_count;
        Point points[kPointsPerPacket];
    };

    // Byte-level frame decoder. Feed it arbitrary chunks of UART bytes; it
    // resynchronises on the 0xA5 0x5A magic, validates the length byte and
    // the byte-sum checksum, and emits well-formed packets. State persists
    // between feed() calls so a packet split across UART reads still decodes.
    class FrameDecoder
    {
    public:
        // Drop any partially received frame.
        void reset();

        // Decode as many complete, checksum-valid frames as possible from
        // [data, data + len) into out[0 .. max_out). Returns the number of
        // packets written. Undecodable bytes are discarded while resynchronising.
        size_t feed(const uint8_t *data, size_t len, Packet *out, size_t max_out);

        // Rejection accounting, for triage of a lossy link:
        //  - checksum_fail: windows that had valid magic+length but a bad
        //    byte sum. High values mean line corruption (baud/electrical);
        //    low values with high resync_bytes mean bytes are missing.
        //  - resync_bytes: bytes discarded one-by-one while hunting for the
        //    next magic. Each lost FIFO byte corrupts one frame and creates
        //    up to 57 resync discards.
        uint32_t stat_checksum_fail() const { return checksum_fail_; }
        uint32_t stat_resync_bytes() const { return resync_bytes_; }

        // Zero the rejection counters without touching the partial-frame
        // buffer (unlike reset(), which would drop a frame mid-receipt).
        void resetStats()
        {
            checksum_fail_ = 0;
            resync_bytes_ = 0;
        }

    private:
        uint8_t buffer_[kPacketSize];
        size_t fill_ = 0;
        uint32_t checksum_fail_ = 0;
        uint32_t resync_bytes_ = 0;
    };

    // Maps decoded packets onto fixed angular bins and detects revolution
    // boundaries. Bin i corresponds to LaserScan angle i * 2pi/bins, with
    // +angle to the left in the robot frame. The N10 reports its angles
    // clockwise, so an input device angle is mirrored through 360 - angle:
    // device 0 deg (forward) lands on bin 0, device 90 deg (right) on the bin
    // for -90 deg, and device 180 deg (behind) on the middle bin. Bins with no
    // return read as +INFINITY.
    //
    // The accumulator does not own memory: the caller supplies two float
    // arrays of `bins` elements (ranges and intensities) and must keep them
    // alive. The firmware component uses the very same arrays as the
    // LaserScan message's ranges/intensities sequences, so publishing is
    // zero-copy. The constructor fills both arrays with the +INFINITY "no
    // return" baseline, so no extra initialisation is needed before the first
    // addPacket().
    //
    // Revolution handling: the device's per-packet start angle advances
    // monotonically (~12.76 deg/packet on the reference capture) and wraps at
    // 360 deg. willWrap() detects that wrap; the caller publishes the bins,
    // calls resetBins(), and then adds the wrapping packet's points to the
    // fresh revolution. A small guard band (kWrapGuardDeg) rejects jitter.
    class ScanAccumulator
    {
    public:
        // Guard band, in degrees, for the wrap detection. A real wrap moves
        // the start angle backwards by ~350 deg; motor/UART jitter never
        // exceeds a fraction of a degree and a lost packet only moves it
        // forwards, so anything below this is not a wrap.
        static constexpr float kWrapGuardDeg = 30.0f;

        ScanAccumulator(size_t bins, float *ranges, float *intensities);

        size_t bins() const { return bins_; }

        // True if pkt's start angle wrapped past the previous packet's, i.e.
        // the previous revolution is complete once pkt is added.
        bool willWrap(const Packet &pkt) const;

        // Add pkt's valid points to the bins (later packets overwrite earlier
        // ones in the same bin) and remember its start angle.
        void addPacket(const Packet &pkt);

        // Clear the bin data (ranges -> +INFINITY, intensities -> 0) without
        // forgetting the previous start angle. Call after publishing a
        // completed revolution and before addPacket() of the next one.
        void resetBins();

        // Full reset: bins and revolution tracking.
        void reset();

        // Bin accessors. ranges() holds metres (+INFINITY = no return);
        // intensities() holds the raw 0..255 intensity byte as a float.
        const float *ranges() const { return ranges_; }
        const float *intensities() const { return intensities_; }

    private:
        size_t binFor(float angle_deg) const;

        size_t bins_;
        float *ranges_ = nullptr;
        float *intensities_ = nullptr;
        float prev_start_deg_ = 0.0f;
        bool have_prev_ = false;
    };

} // namespace n10

#endif // N10_PARSER_H
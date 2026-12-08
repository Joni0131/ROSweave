// Native unit tests for the LSLIDAR N10 parser
// (lib/RangeSensor/src/N10Parser.cpp).
//
// Like test_general_topic, this compiles the REAL implementation file
// directly so the shipped code is exercised without the ESP32/Arduino/
// micro-ROS stack. N10Parser is deliberately dependency-free (only
// <stddef.h>/<stdint.h>/<math.h>/<string.h>), which is what makes this
// possible; see test/README and platformio.ini [env:native].
//
// The synthetic packets below mirror the reference parser in
// tools/n10_offline_test.py, which was validated against a real N10
// capture (2824/2824 frames, byte-sum checksum).

#include <unity.h>

#include <math.h>
#include <string.h>

// Compile the real unit under test into this translation unit.
#include "../../lib/RangeSensor/src/N10Parser.cpp"

using namespace n10;

// --- test helpers ---------------------------------------------------------

namespace
{
    uint16_t be16(float degrees)
    {
        return (uint16_t)((int)(degrees * 100.0f) & 0xFFFF);
    }

    // Build a synthetic 58-byte packet. `ranges`/`intensities` hold 16
    // entries; 0xFFFF means "no return". Angles are in degrees.
    void makePacket(uint8_t *pkt, float start_deg, float end_deg,
                    const uint16_t *ranges, const uint8_t *intensities)
    {
        memset(pkt, 0, kPacketSize);
        pkt[0] = 0xA5;
        pkt[1] = 0x5A;
        pkt[2] = kPacketSize;
        uint16_t start = be16(start_deg);
        pkt[5] = (uint8_t)(start >> 8);
        pkt[6] = (uint8_t)(start & 0xFF);
        for (size_t k = 0; k < kPointsPerPacket; k++)
        {
            pkt[7 + k * 3] = (uint8_t)(ranges[k] >> 8);
            pkt[8 + k * 3] = (uint8_t)(ranges[k] & 0xFF);
            pkt[9 + k * 3] = intensities[k];
        }
        uint16_t end = be16(end_deg);
        pkt[55] = (uint8_t)(end >> 8);
        pkt[56] = (uint8_t)(end & 0xFF);
        uint8_t sum = 0;
        for (size_t i = 0; i < kPacketSize - 1; i++)
        {
            sum = (uint8_t)(sum + pkt[i]);
        }
        pkt[kPacketSize - 1] = sum;
    }

    void fillAllRanges(uint16_t *ranges, uint16_t base_mm)
    {
        for (size_t k = 0; k < kPointsPerPacket; k++)
        {
            ranges[k] = (uint16_t)(base_mm + k);
        }
    }

    void fillIntensities(uint8_t *intensities)
    {
        for (size_t k = 0; k < kPointsPerPacket; k++)
        {
            intensities[k] = (uint8_t)(k + 1);
        }
    }
} // namespace

// --- FrameDecoder ----------------------------------------------------------

// A single well-formed packet decodes with the right angles, ranges and
// intensities, spread evenly across the sweep.
void test_decoder_single_packet(void)
{
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 1000); // 1000..1015 mm
    fillIntensities(intensities);
    makePacket(pkt, 0.0f, 12.0f, ranges, intensities);

    FrameDecoder decoder;
    Packet out;
    size_t got = decoder.feed(pkt, kPacketSize, &out, 1);

    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.start_angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(12.0f, out.end_angle_deg);
    TEST_ASSERT_EQUAL_UINT(kPointsPerPacket, out.point_count);
    // 16 points across [0, 12] deg with divisor valid-1 = 15.
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.points[0].angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(12.0f, out.points[15].angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out.points[0].range_m);
    TEST_ASSERT_EQUAL_FLOAT(1.015f, out.points[15].range_m);
    TEST_ASSERT_EQUAL_UINT8(1, out.points[0].intensity);
    TEST_ASSERT_EQUAL_UINT8(16, out.points[15].intensity);
}

// 0xFFFF points are dropped and the remaining points are re-spread evenly
// across the full sweep (vendor data_processing() behaviour).
void test_decoder_drops_no_return_points(void)
{
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 500);
    fillIntensities(intensities);
    ranges[0] = kNoReturn;  // first point: no return
    ranges[15] = kNoReturn; // last point: no return
    makePacket(pkt, 0.0f, 15.0f, ranges, intensities);

    FrameDecoder decoder;
    Packet out;
    size_t got = decoder.feed(pkt, kPacketSize, &out, 1);

    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_UINT(14, out.point_count);
    // Valid points now span the whole sweep: first at start, last at end.
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.points[0].angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, out.points[13].angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(0.501f, out.points[0].range_m);
    TEST_ASSERT_EQUAL_UINT8(2, out.points[0].intensity);
    TEST_ASSERT_EQUAL_UINT8(15, out.points[13].intensity);
}

// Packets with two or fewer valid points carry no usable angles and are
// emitted with point_count == 0 (the vendor bails out before dividing).
void test_decoder_two_valid_points_yields_no_angles(void)
{
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 700);
    fillIntensities(intensities);
    for (size_t k = 2; k < kPointsPerPacket; k++)
    {
        ranges[k] = kNoReturn;
    }
    makePacket(pkt, 30.0f, 42.0f, ranges, intensities);

    FrameDecoder decoder;
    Packet out;
    size_t got = decoder.feed(pkt, kPacketSize, &out, 1);

    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_UINT(0, out.point_count);
    TEST_ASSERT_EQUAL_FLOAT(30.0f, out.start_angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(42.0f, out.end_angle_deg);
}

// Angles that run past 360 deg wrap into [0, 360).
void test_decoder_wraps_angles_past_360(void)
{
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 2000);
    fillIntensities(intensities);
    // Sweep 350 -> 2 deg (i.e. across the 0/360 boundary).
    makePacket(pkt, 350.0f, 362.0f, ranges, intensities);

    FrameDecoder decoder;
    Packet out;
    size_t got = decoder.feed(pkt, kPacketSize, &out, 1);

    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_UINT(kPointsPerPacket, out.point_count);
    TEST_ASSERT_EQUAL_FLOAT(350.0f, out.points[0].angle_deg);
    // Last point: 362 deg wrapped to 2 deg.
    TEST_ASSERT_EQUAL_FLOAT(2.0f, out.points[15].angle_deg);
}

// Garbage before a valid frame is discarded; the frame still decodes.
void test_decoder_resyncs_on_garbage(void)
{
    uint8_t stream[64 + kPacketSize];
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 300);
    fillIntensities(intensities);
    makePacket(pkt, 90.0f, 102.0f, ranges, intensities);

    memset(stream, 0xC3, 64); // noise that never forms a valid frame
    memcpy(stream + 64, pkt, kPacketSize);

    FrameDecoder decoder;
    Packet out;
    size_t got = decoder.feed(stream, sizeof(stream), &out, 1);

    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_FLOAT(90.0f, out.start_angle_deg);
}

// A frame split across two feed() calls still decodes: decoder state must
// persist between calls.
void test_decoder_handles_frame_split_across_feeds(void)
{
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 900);
    fillIntensities(intensities);
    makePacket(pkt, 180.0f, 192.0f, ranges, intensities);

    FrameDecoder decoder;
    Packet out;

    // First 20 bytes: nothing decodable yet.
    size_t got = decoder.feed(pkt, 20, &out, 1);
    TEST_ASSERT_EQUAL_UINT(0, got);

    // The remaining 38 bytes complete the frame.
    got = decoder.feed(pkt + 20, kPacketSize - 20, &out, 1);
    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, out.start_angle_deg);
}

// A frame whose checksum byte was corrupted is rejected, and the decoder
// recovers on the next valid frame.
void test_decoder_rejects_bad_checksum(void)
{
    uint8_t pkt[kPacketSize];
    uint8_t good[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 100);
    fillIntensities(intensities);
    makePacket(pkt, 45.0f, 57.0f, ranges, intensities);
    memcpy(good, pkt, kPacketSize);

    FrameDecoder decoder;
    Packet out;

    uint8_t corrupt[kPacketSize];
    memcpy(corrupt, pkt, kPacketSize);
    corrupt[kPacketSize - 1] ^= 0xFF; // flip every checksum bit
    size_t got = decoder.feed(corrupt, kPacketSize, &out, 1);
    TEST_ASSERT_EQUAL_UINT(0, got);

    // The corrupted window had valid magic+length but a bad byte sum: the
    // rejection accounting must classify it as a checksum failure.
    TEST_ASSERT_EQUAL_UINT(1, decoder.stat_checksum_fail());
    TEST_ASSERT_TRUE(decoder.stat_resync_bytes() >= 1);

    // The good frame that follows must still decode.
    got = decoder.feed(good, kPacketSize, &out, 1);
    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_FLOAT(45.0f, out.start_angle_deg);

    decoder.resetStats();
    TEST_ASSERT_EQUAL_UINT(0, decoder.stat_checksum_fail());
    TEST_ASSERT_EQUAL_UINT(0, decoder.stat_resync_bytes());
}

// Wrong magic or wrong length byte: the frame is rejected without hanging
// or emitting anything.
void test_decoder_rejects_bad_magic_and_length(void)
{
    uint8_t pkt[kPacketSize];
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 100);
    fillIntensities(intensities);
    makePacket(pkt, 10.0f, 22.0f, ranges, intensities);

    FrameDecoder decoder;
    Packet out;

    uint8_t bad_magic[kPacketSize];
    memcpy(bad_magic, pkt, kPacketSize);
    bad_magic[0] = 0xA6;
    TEST_ASSERT_EQUAL_UINT(0, decoder.feed(bad_magic, kPacketSize, &out, 1));

    uint8_t bad_length[kPacketSize];
    memcpy(bad_length, pkt, kPacketSize);
    bad_length[2] = 57;
    // Recompute nothing: the length byte is wrong, so the frame must be
    // rejected even though the checksum would then also mismatch.
    TEST_ASSERT_EQUAL_UINT(0, decoder.feed(bad_length, kPacketSize, &out, 1));
}

// More packets in the stream than max_out: the extras are dropped, the
// decoder stays consistent, and no memory outside `out` is touched.
void test_decoder_max_out_limits_output(void)
{
    uint16_t ranges[kPointsPerPacket];
    uint8_t intensities[kPointsPerPacket];
    fillAllRanges(ranges, 200);
    fillIntensities(intensities);

    uint8_t stream[3 * kPacketSize];
    for (int i = 0; i < 3; i++)
    {
        uint8_t pkt[kPacketSize];
        makePacket(pkt, (float)(i * 12), (float)(i * 12 + 12), ranges, intensities);
        memcpy(stream + i * kPacketSize, pkt, kPacketSize);
    }

    FrameDecoder decoder;
    Packet out[2];
    size_t got = decoder.feed(stream, sizeof(stream), out, 2);

    TEST_ASSERT_EQUAL_UINT(2, got);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out[0].start_angle_deg);
    TEST_ASSERT_EQUAL_FLOAT(12.0f, out[1].start_angle_deg);

    // A following frame still decodes normally (state is not corrupted).
    uint8_t pkt[kPacketSize];
    makePacket(pkt, 24.0f, 36.0f, ranges, intensities);
    got = decoder.feed(pkt, kPacketSize, out, 2);
    TEST_ASSERT_EQUAL_UINT(1, got);
    TEST_ASSERT_EQUAL_FLOAT(24.0f, out[0].start_angle_deg);
}

// --- ScanAccumulator -------------------------------------------------------

// Device angle -> bin mapping. The N10 sweeps clockwise, so the accumulator
// mirrors device angles through 360 - angle onto the counter-clockwise
// LaserScan. Device 0 deg (forward) lands on bin 0 and 180 deg on the middle
// bin; the two sides swap relative to the raw device angle.
void test_accumulator_bin_mapping(void)
{
    const size_t bins = 36;
    float ranges[bins];
    float intensities[bins];
    ScanAccumulator acc(bins, ranges, intensities);

    // Baseline: every bin starts as "no return".
    for (size_t i = 0; i < bins; i++)
    {
        TEST_ASSERT_TRUE(isinf((double)acc.ranges()[i]));
        TEST_ASSERT_EQUAL_FLOAT(0.0f, acc.intensities()[i]);
    }

    Packet pkt;
    pkt.start_angle_deg = 0.0f;
    pkt.end_angle_deg = 0.0f;
    pkt.point_count = 4;
    pkt.points[0].angle_deg = 0.0f;   // forward -> bin 0
    pkt.points[1].angle_deg = 10.0f;  // device 10 deg (right) -> -10 deg -> bin 35
    pkt.points[2].angle_deg = 180.0f; // behind -> bin 18
    pkt.points[3].angle_deg = 350.0f; // device 350 deg (left) -> +10 deg -> bin 1
    for (int i = 0; i < 4; i++)
    {
        pkt.points[i].range_m = 1.0f + (float)i;
        pkt.points[i].intensity = (uint8_t)(i + 1);
    }
    acc.addPacket(pkt);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, acc.ranges()[0]);
    TEST_ASSERT_EQUAL_UINT8(1, (uint8_t)acc.intensities()[0]);
    TEST_ASSERT_EQUAL_FLOAT(2.0f, acc.ranges()[35]);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, acc.ranges()[18]);
    TEST_ASSERT_EQUAL_FLOAT(4.0f, acc.ranges()[1]);
    // Untouched bins keep the no-return baseline.
    TEST_ASSERT_TRUE(isinf((double)acc.ranges()[5]));
}

// Later packets overwrite earlier ones in the same bin (last write wins).
void test_accumulator_overwrite(void)
{
    const size_t bins = 360;
    static float ranges[bins];
    static float intensities[bins];
    ScanAccumulator acc(bins, ranges, intensities);

    Packet pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.point_count = 1;
    pkt.points[0].angle_deg = 90.0f; // device right -> ROS -90 deg -> bin 270
    pkt.points[0].range_m = 2.5f;
    pkt.points[0].intensity = 10;
    acc.addPacket(pkt);

    pkt.points[0].range_m = 7.25f;
    pkt.points[0].intensity = 200;
    acc.addPacket(pkt);

    TEST_ASSERT_EQUAL_FLOAT(7.25f, acc.ranges()[270]);
    TEST_ASSERT_EQUAL_UINT8(200, (uint8_t)acc.intensities()[270]);
}

// resetBins() restores the no-return baseline but keeps the revolution
// tracking (the previous start angle), so wrap detection survives it.
void test_accumulator_reset_bins_keeps_tracking(void)
{
    const size_t bins = 360;
    static float ranges[bins];
    static float intensities[bins];
    ScanAccumulator acc(bins, ranges, intensities);

    Packet pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.start_angle_deg = 300.0f;
    pkt.point_count = 1;
    pkt.points[0].angle_deg = 300.0f; // mirrored to +60 deg -> bin 60
    pkt.points[0].range_m = 3.0f;
    acc.addPacket(pkt);

    acc.resetBins();
    TEST_ASSERT_TRUE(isinf((double)acc.ranges()[60]));

    // Tracking kept: a packet that wraps past 300 deg backwards is a wrap.
    Packet wrapped;
    memset(&wrapped, 0, sizeof(wrapped));
    wrapped.start_angle_deg = 5.0f;
    TEST_ASSERT_TRUE(acc.willWrap(wrapped));
}

// Wrap detection: a backwards start-angle jump of nearly a full revolution
// is a wrap; small backward jitter and forward jumps are not.
void test_accumulator_wrap_detection(void)
{
    const size_t bins = 360;
    static float ranges[bins];
    static float intensities[bins];
    ScanAccumulator acc(bins, ranges, intensities);

    Packet pkt;
    memset(&pkt, 0, sizeof(pkt));

    // First packet: no previous angle, never a wrap.
    pkt.start_angle_deg = 100.0f;
    TEST_ASSERT_FALSE(acc.willWrap(pkt));
    acc.addPacket(pkt);

    // Normal forward step.
    pkt.start_angle_deg = 112.76f;
    TEST_ASSERT_FALSE(acc.willWrap(pkt));

    // Small backward jitter (UART noise): not a wrap.
    pkt.start_angle_deg = 112.5f;
    TEST_ASSERT_FALSE(acc.willWrap(pkt));

    // A jump below the guard band: not a wrap.
    pkt.start_angle_deg = 90.0f;
    TEST_ASSERT_FALSE(acc.willWrap(pkt));

    // The real wrap: 355 -> 2 deg.
    pkt.start_angle_deg = 355.0f;
    acc.addPacket(pkt);
    pkt.start_angle_deg = 2.0f;
    TEST_ASSERT_TRUE(acc.willWrap(pkt));
}

// End-to-end: simulate one full revolution (28 packets x ~12.76 deg step,
// like the reference capture) and check that exactly one wrap is detected,
// at the right packet, with the bins populated.
void test_accumulator_full_revolution(void)
{
    const size_t bins = 360;
    static float ranges[bins];
    static float intensities[bins];
    ScanAccumulator acc(bins, ranges, intensities);

    const int packets_per_rev = 28;
    const float step = 360.0f / (float)packets_per_rev;
    int wraps = 0;
    int populated_bins = 0;

    for (int p = 0; p <= packets_per_rev; p++)
    {
        float start = fmodf((float)p * step, 360.0f);
        Packet pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.start_angle_deg = start;
        pkt.end_angle_deg = fmodf(start + step * 0.95f, 360.0f);
        pkt.point_count = kPointsPerPacket;
        for (size_t k = 0; k < kPointsPerPacket; k++)
        {
            float angle = start + (step * 0.95f) * (float)k / (float)(kPointsPerPacket - 1);
            pkt.points[k].angle_deg = fmodf(angle, 360.0f);
            pkt.points[k].range_m = 1.0f + (float)p / 100.0f;
            pkt.points[k].intensity = 42;
        }

        bool wrap = acc.willWrap(pkt);
        if (wrap)
        {
            wraps++;
            // Publish point: bins must be fully populated at this moment.
            for (size_t i = 0; i < bins; i++)
            {
                if (!isinf((double)acc.ranges()[i]))
                {
                    populated_bins++;
                }
            }
            acc.resetBins();
        }
        acc.addPacket(pkt);
    }

    // One wrap per full revolution + the initial packets: the loop runs
    // packets_per_rev + 1 packets, so exactly one wrap must occur (at the
    // packet whose start angle passes 360 -> 0).
    TEST_ASSERT_EQUAL_INT(1, wraps);
    // 28 packets x 16 points = 448 angle samples over 360 bins; with the
    // 0.95 step coverage the great majority of bins must be hit.
    TEST_ASSERT_TRUE(populated_bins >= 300);
    // After the wrap the bins were reset: only the wrapping packet's points
    // remain. 16 points spread over ~12 deg can share 1-deg bins, so expect
    // a handful of collisions but not a lost packet.
    int fresh = 0;
    for (size_t i = 0; i < bins; i++)
    {
        if (!isinf((double)acc.ranges()[i]))
        {
            fresh++;
        }
    }
    TEST_ASSERT_TRUE(fresh >= 10 && fresh <= (int)kPointsPerPacket);
}

// --- runner ---------------------------------------------------------------

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_decoder_single_packet);
    RUN_TEST(test_decoder_drops_no_return_points);
    RUN_TEST(test_decoder_two_valid_points_yields_no_angles);
    RUN_TEST(test_decoder_wraps_angles_past_360);
    RUN_TEST(test_decoder_resyncs_on_garbage);
    RUN_TEST(test_decoder_handles_frame_split_across_feeds);
    RUN_TEST(test_decoder_rejects_bad_checksum);
    RUN_TEST(test_decoder_rejects_bad_magic_and_length);
    RUN_TEST(test_decoder_max_out_limits_output);
    RUN_TEST(test_accumulator_bin_mapping);
    RUN_TEST(test_accumulator_overwrite);
    RUN_TEST(test_accumulator_reset_bins_keeps_tracking);
    RUN_TEST(test_accumulator_wrap_detection);
    RUN_TEST(test_accumulator_full_revolution);
    return UNITY_END();
}
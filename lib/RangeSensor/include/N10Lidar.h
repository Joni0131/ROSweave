#ifndef N10_LIDAR_H
#define N10_LIDAR_H

#include <Arduino.h>
#include <ArduinoJson.h>
#include <string>

#include "GeneralTopic.h"
#include "MicroRosPublishers.h"
#include "N10Parser.h"

#include "sensor_msgs/msg/laser_scan.h"

// LSLIDAR N10 360 deg scanner over UART.
//
// Owns one hardware UART (230400 8N1), feeds the byte stream into the pure
// n10::FrameDecoder / n10::ScanAccumulator pair (lib/RangeSensor, unit-tested
// on the host in test/test_n10_parser), and publishes one
// sensor_msgs/LaserScan per completed revolution on a configurable topic
// (default /scan) so several scanners can run side by side.
//
// Scheduling: the UART is drained from the publisher timer callback, which
// runs inside Configuration::spin(). The Arduino UART driver empties the
// hardware FIFO into a 16 kB ring buffer in its ISR, so draining once per
// spin tick (default 100 ms, ~3.4 kB at ~21 rev/s) never blocks the loop.
class N10Lidar
{
private:
    HardwareSerial *uart;
    GeneralTopic *scanTopic;
    MicroRosPublishers *publishers;
    std::string frame_id;
    size_t bins;
    double range_min;
    double range_max;

    // Bin storage. Owned by this component and also used as the LaserScan
    // message's ranges/intensities sequences (zero-copy publishing).
    float *range_bins;
    float *intensity_bins;

    n10::FrameDecoder decoder;
    n10::ScanAccumulator accumulator;

    // Decoded packets waiting to be folded into the bins. A member (not
    // stack) because the timer callback runs on the Arduino loop task.
    n10::Packet pending_packets[8];

    // Diagnostics: surfaced on the serial monitor every ~10 s so a dead
    // scanner (wiring, baud, agent) is distinguishable from a slow one.
    // Byte/packet counters are PER WINDOW (reset after each print) so the
    // rate is directly visible; identical consecutive windows mean the
    // stream stalled.
    uint32_t diag_bytes = 0;
    uint32_t diag_packets = 0;
    uint32_t diag_publishes = 0;
    uint32_t diag_publish_errors = 0;
    uint32_t diag_ticks = 0;

    // One-shot hex dump of the first bytes received: a valid stream starts
    // with the 0xA5 0x5A magic, random-looking bytes mean baud/wiring noise.
    bool diag_dump_done = false;
    uint8_t diag_first[8];
    size_t diag_first_len = 0;

    // Boot triage: dump the first decoded packets (start/end angle, point
    // count) to reveal the device's real angle structure - step size and
    // packets-per-revolution - instead of guessing from aggregate counters.
    uint32_t diag_boot_logged = 0;

    bool initialized = false;

    bool initTopics();
    bool registerCallbacks();
    void publishScan();
    void drainUart();
    void scanCallback(rcl_timer_t *timer, int64_t last_call_time);

public:
    struct N10FactoryResult
    {
        N10Lidar *lidar;
        GeneralTopic *scanTopic;
    };

    N10Lidar(HardwareSerial *uart, int rxPin, int txPin, GeneralTopic *scanTopic,
             MicroRosPublishers *publishers, float *range_bins, float *intensity_bins,
             const std::string &frameId, size_t bins, double rangeMin, double rangeMax);
    ~N10Lidar();

    bool isInitialized() const { return initialized; }

    static N10FactoryResult createFromJsonN10(
        const char *name,
        JsonObject &component,
        MicroRosPublishers *publishers);
};

#endif // N10_LIDAR_H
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
// hardware FIFO into a 16 kB ring buffer in its ISR. The N10 pushes
// ~16.3 kB/s (28 packets x 58 B x ~10 rev/s), i.e. ~3.7 kB per 230 ms spin
// period, so the ring buffer only overflows if the loop stalls for >1 s.
class N10Lidar
{
private:
    HardwareSerial *uart;
    GeneralTopic *scanTopic;
    MicroRosPublishers *publishers;
    int rx_pin;
    int tx_pin;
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
    uint32_t diag_window_start_ms = 0;

    // Scheduling diagnostics. The UART driver drops whole FIFOs when its ring
    // buffer fills, so the time between drains and the backlog at each drain
    // are the direct evidence for "the loop stopped draining" versus "the
    // driver/ISR is being starved" (see docs/n10_investigation.md).
    // A healthy 100 ms timer shows gap ~100 ms and backlog <2 kB.
    uint32_t diag_last_drain_ms = 0;
    uint32_t diag_max_drain_gap_ms = 0;
    uint32_t diag_max_backlog = 0;

    // UART driver error events, counted from the driver's event task. These
    // are the decisive discriminator between the two ways frames can be
    // rejected:
    //   fifo_ovf / buffer_full > 0 : bytes were LOST (consumer too slow,
    //                                ring buffer or hardware FIFO overrun);
    //   frame / parity / break   > 0 : the line/baud is electrically
    //                                marginal (framing damage);
    //   all zero but checksum fails: silent data-bit corruption (signal
    //                                integrity), not byte loss.
    volatile uint32_t diag_uart_break = 0;
    volatile uint32_t diag_uart_buffer_full = 0;
    volatile uint32_t diag_uart_fifo_ovf = 0;
    volatile uint32_t diag_uart_frame_err = 0;
    volatile uint32_t diag_uart_parity_err = 0;

    void countUartError(hardwareSerial_error_t err);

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

    // The UART is intentionally started from the first timer callback, not
    // from the constructor. setupHW() creates components before setup()
    // enters loop(), and Wi-Fi/agent setup plus the 1 s startup delay can
    // take >1 s - longer than the 16 kB ring buffer survives at 16.3 kB/s.
    // Starting here guarantees the very first scanCallback drains what it
    // starts, so no lidar data is lost during boot.
    bool uart_started = false;
    void startUart();

    // Wall-clock time of the previous published revolution, used to fill in
    // LaserScan.scan_time/time_increment with real seconds instead of 0 or
    // (wrongly) the angular increment.
    uint32_t last_publish_ms = 0;
    bool have_last_publish = false;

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
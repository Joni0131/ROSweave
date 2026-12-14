#include "N10Lidar.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <rosidl_runtime_c/string_functions.h>

// ---------------------------------------------------------------------------
// Debug aid: set to 1, rebuild and flash to transmit ONE valid N10 frame on
// TX at startup. Combine with a loopback jumper between the configured TX and
// RX GPIOs (lidar unplugged) to prove the ESP32 RX path end-to-end: the
// status window should then show ~58 bytes and >=1 packet per 10 s.
// Set back to 0 for normal operation - with the lidar connected the frame
// would be sent to its "function control" input.
// ---------------------------------------------------------------------------
#define N10_TX_SELFTEST 0

namespace
{
    // The N10 UART link is fixed at 230400 baud, 8 data bits, no parity,
    // 1 stop bit (verified against the vendor driver and the 2026-12
    // hardware capture).
    constexpr uint32_t kN10Baud = 230400;

    // Ring-buffer size for the UART. The N10 pushes ~16.3 kB/s
    // (4500 points/s / 16 points per packet x 58 bytes, i.e. ~280 packets/s
    // and ~10 rev/s at 28 packets/rev), so even a 230 ms spin period only
    // drains ~3.7 kB. 16 kB survives a >1 s stall of the Arduino loop task
    // (e.g. Wi-Fi reconnects) without losing frames. An earlier 8 kB buffer
    // appeared to lose frames, but the loss did not change when it was
    // doubled, so buffer overflow was not the cause.
    constexpr size_t kN10RxBufferSize = 16384;

    // RX FIFO-full interrupt threshold. For every baud rate above 57600 the
    // Arduino core overrides the requested threshold with 120 bytes, leaving
    // only SOC_UART_FIFO_LEN - 120 = 8 bytes (0.35 ms at 230400) before the
    // hardware FIFO overflows. Any interrupt latency above that (Wi-Fi/BT
    // activity, flash cache stalls) silently discards a full FIFO. 32 bytes
    // keeps ~4.2 ms of headroom without generating an unreasonable number of
    // UART events.
    constexpr uint8_t kN10RxFifoFull = 32;

    // GPIOs that must not be used for the scanner UART:
    //   0      BOOT strap (pulled low at reset = download mode)
    //   19/20  USB D-/D+ on the ESP32-S3
    //   43/44  UART0, the debug console (Serial monitor would collide)
    //   45/46  VDD_SPI / LOG straps
    bool isReservedPin(int pin)
    {
        return pin == 0 || pin == 19 || pin == 20 ||
               pin == 43 || pin == 44 || pin == 45 || pin == 46;
    }
} // namespace

N10Lidar::N10Lidar(HardwareSerial *uart, int rxPin, int txPin, GeneralTopic *scanTopic,
                   MicroRosPublishers *publishers, float *range_bins, float *intensity_bins,
                   const std::string &frameId, size_t bins, double rangeMin, double rangeMax)
    : uart(uart), scanTopic(scanTopic), publishers(publishers),
      rx_pin(rxPin), tx_pin(txPin), frame_id(frameId),
      bins(bins), range_min(rangeMin), range_max(rangeMax),
      range_bins(range_bins), intensity_bins(intensity_bins),
      accumulator(bins, range_bins, intensity_bins)
{
    if (uart == nullptr || scanTopic == nullptr || publishers == nullptr ||
        range_bins == nullptr || intensity_bins == nullptr)
    {
        Serial.println("[N10Lidar] Missing UART, topic, publishers or bin storage.");
        return;
    }

    // The pins were validated by the factory; route them through the GPIO
    // matrix on whichever hardware UART the configuration picked.
    // setRxBufferSize() must run BEFORE begin(): the Arduino core refuses to
    // resize the ring buffer once the UART is running, and the 256-byte
    // default overflows within ~1 ms at 230400 baud.
    size_t rx_buf = uart->setRxBufferSize(kN10RxBufferSize);
    if (rx_buf != kN10RxBufferSize)
    {
        Serial.printf("[N10Lidar] setRxBufferSize(%u) failed (got %u); scans will lose data.\n",
                      (unsigned)kN10RxBufferSize, (unsigned)rx_buf);
    }

    // Do NOT begin() here. The component is constructed inside setupHW(),
    // before setup() enters loop(); Wi-Fi/agent setup and the 1 s startup
    // delay can easily exceed the ~1 s the 16 kB ring buffer survives at
    // 16.3 kB/s. Starting from the first scanCallback means the first drain
    // happens immediately and nothing is lost during boot.
    this->initialized = this->initTopics() && this->registerCallbacks();
}

void N10Lidar::startUart()
{
    if (this->uart_started || this->uart == nullptr)
    {
        return;
    }

    this->uart->begin(kN10Baud, SERIAL_8N1, (int8_t)this->rx_pin, (int8_t)this->tx_pin);

    // begin() forces the FIFO-full threshold to 120 bytes at this baud, so it
    // must be lowered *after* the driver is installed. Without this, 8 bytes
    // of headroom means a ~0.35 ms interrupt latency already overflows the
    // hardware FIFO.
    this->uart->setRxFIFOFull(kN10RxFifoFull);

    // Count the UART driver's own error events. The Arduino core only logs
    // them through log_w(), which is compiled out at the default log level,
    // and they are the only direct evidence of *why* bytes are wrong:
    // dropped bytes (FIFO/buffer overflow) versus damaged framing.
    this->uart->onReceiveError([this](hardwareSerial_error_t err) { this->countUartError(err); });
    this->diag_window_start_ms = millis();
    this->diag_last_drain_ms = this->diag_window_start_ms;
    this->uart_started = true;

    // Pin-state triage: the UART RX idles HIGH. If the level reads low
    // right after begin(), something else is driving/loading the pin
    // (pin conflict, board hardware, or a 5 V source clamped by the
    // ESP32's ESD diodes) - exactly the failure mode where the lidar
    // transmits but the ESP receives 0 bytes.
    Serial.printf("[N10Lidar] pin levels after begin(): rx(GPIO%d)=%d tx(GPIO%d)=%d "
                  "(rx should idle at 1)\n",
                  this->rx_pin, gpio_get_level((gpio_num_t)this->rx_pin),
                  this->tx_pin, gpio_get_level((gpio_num_t)this->tx_pin));

#if N10_TX_SELFTEST
    {
        // One valid 58-byte frame: start 0.00 deg, end 12.76 deg, 16 points
        // at 1000 mm. Byte-sum checksum over bytes 0..56, like the device.
        uint8_t frame[n10::kPacketSize];
        memset(frame, 0, sizeof(frame));
        frame[0] = 0xA5;
        frame[1] = 0x5A;
        frame[2] = (uint8_t)n10::kPacketSize;
        frame[55] = 0x04; // end angle 1276 = 12.76 deg
        frame[56] = 0xFC;
        for (size_t k = 0; k < n10::kPointsPerPacket; k++)
        {
            frame[7 + k * 3] = 0x03; // 1000 mm, high byte
            frame[8 + k * 3] = 0xE8; // 1000 mm, low byte
            frame[9 + k * 3] = 0x64; // intensity
        }
        uint8_t sum = 0;
        for (size_t i = 0; i < n10::kPacketSize - 1; i++)
        {
            sum = (uint8_t)(sum + frame[i]);
        }
        frame[n10::kPacketSize - 1] = sum;

        this->uart->write(frame, sizeof(frame));
        this->uart->flush();
        Serial.println("[N10Lidar] TX self-test frame sent - jumper TX<->RX to "
                       "verify the RX path, then set N10_TX_SELFTEST back to 0");
    }
#endif
}

N10Lidar::~N10Lidar()
{
    // The UART error callback captures `this`; detach it before the object
    // memory goes away (matters on the init-failure rollback path).
    if (this->uart != nullptr)
    {
        this->uart->onReceiveError(nullptr);
    }
    // initTopics() assigned a heap string to header.frame_id; free it so a
    // rollback (component destroyed at boot) does not leak.
    if (this->scanTopic != nullptr && this->scanTopic->getMsg() != nullptr)
    {
        auto *msg = (sensor_msgs__msg__LaserScan *)this->scanTopic->getMsg();
        rosidl_runtime_c__String__fini(&msg->header.frame_id);
    }
    free(this->range_bins);
    free(this->intensity_bins);
}

bool N10Lidar::initTopics()
{
    sensor_msgs__msg__LaserScan *msg =
        (sensor_msgs__msg__LaserScan *)this->scanTopic->getMsg();
    if (msg == nullptr)
    {
        Serial.println("[N10Lidar] Failed to allocate message storage.");
        return false;
    }

    // Full-circle scan: bin i covers [i * 2pi/bins, (i+1) * 2pi/bins) with
    // +angle to the left (REP 103/105), and the device's 0 deg lands on bin 0.
    // The accumulator mirrors the N10's clockwise device angles onto this
    // counter-clockwise scan (see N10Parser.h).
    const float increment = (float)(2.0 * M_PI / (double)this->bins);
    msg->angle_min = 0.0f;
    msg->angle_increment = increment;
    msg->angle_max = increment * (float)(this->bins - 1);
    // time_increment and scan_time are durations in SECONDS, not radians.
    // Both are filled in from measured wall-clock time on the first full
    // revolution (see publishScan).
    msg->time_increment = 0.0f;
    msg->scan_time = 0.0f;
    msg->range_min = (float)this->range_min;
    msg->range_max = (float)this->range_max;

    // The bin arrays double as the message sequences: publishing is
    // zero-copy and the component (not the topic) owns the memory.
    msg->ranges.data = this->range_bins;
    msg->ranges.size = (int)this->bins;
    msg->ranges.capacity = (int)this->bins;
    msg->intensities.data = this->intensity_bins;
    msg->intensities.size = (int)this->bins;
    msg->intensities.capacity = (int)this->bins;

    if (!rosidl_runtime_c__String__assign(&msg->header.frame_id, this->frame_id.c_str()))
    {
        Serial.println("[N10Lidar] Failed to assign frame_id.");
        return false;
    }

    msg->header.stamp.sec = 0;
    msg->header.stamp.nanosec = 0;
    return true;
}

void N10Lidar::publishScan()
{
    int64_t time_ns = rmw_uros_epoch_nanos();
    // An unsynced epoch (boot sync failed) would stamp the scan billions of
    // seconds off; consumers drop such frames and their filter queues
    // overflow. Skip the publish instead; syncTimeIfDue() keeps retrying.
    if (time_ns <= 0)
    {
        static bool warned_unsynced = false;
        if (!warned_unsynced)
        {
            warned_unsynced = true;
            Serial.println("[N10Lidar] Epoch not synchronized; skipping scan publishes until the next successful time sync.");
        }
        return;
    }
    sensor_msgs__msg__LaserScan *msg =
        (sensor_msgs__msg__LaserScan *)this->scanTopic->getMsg();
    msg->header.stamp.sec = (int32_t)(time_ns / 1000000000);
    msg->header.stamp.nanosec = (uint32_t)(time_ns % 1000000000);

    // scan_time is the time between two consecutive revolutions, and
    // time_increment is the nominal time between adjacent beams. The first
    // publication is a partial revolution, so only trust intervals inside
    // the N10's plausible range: it is a 10 Hz device (~0.1 s per
    // revolution), so anything outside 0.05..0.25 s means the publish loop
    // stalled (Wi-Fi/UART pause), not a real revolution. Keeping the last
    // good values then avoids stamping beams seconds into the past, which
    // tf2/slam_toolbox drop.
    //
    // time_increment is NEGATIVE: ScanAccumulator mirrors the clockwise
    // device angles (360 - angle), so the bin index DEcreases with
    // acquisition time - bin 0 is filled last (at header.stamp) and the
    // last bin first (scan_time earlier). A positive increment would place
    // the final beam scan_time in the FUTURE and break motion deskewing.
    uint32_t now_ms = millis();
    if (this->have_last_publish)
    {
        double scan_time = (double)(now_ms - this->last_publish_ms) / 1000.0;
        if (scan_time > 0.05 && scan_time < 0.25)
        {
            msg->scan_time = (float)scan_time;
            msg->time_increment = (float)(-scan_time / (double)this->bins);
        }
    }
    this->last_publish_ms = now_ms;
    this->have_last_publish = true;

    this->diag_publishes++;
    rcl_ret_t rc = rcl_publish(this->publishers->getPublisher(this->scanTopic->getID()), msg, NULL);
    if (rc != RCL_RET_OK)
    {
        this->diag_publish_errors++;
        // Print the real return code, not rcl_get_error_state(): the rmw
        // layer does not always populate the rcl error string, which made
        // earlier diagnostics print garbage.
        Serial.printf("[N10Lidar] rcl_publish failed on %s (rc=%d)\n",
                      this->scanTopic->getName(), (int)rc);
    }
}

void N10Lidar::drainUart()
{
    uint8_t buffer[256];

    for (;;)
    {
        size_t want = (size_t)this->uart->available();
        if (want == 0)
        {
            // Always issue read() at least once, even when available() says
            // the ring buffer is empty. The ESP-IDF UART driver stashes the
            // FIFO contents and disables RX interrupts when its ring buffer
            // fills (UART_BUFFER_FULL). It only retries that stash from
            // uart_check_buf_full(), which the Arduino read() path calls
            // when the ring buffer comes up empty. Reading exactly
            // available() bytes and stopping therefore leaves the driver
            // permanently stalled: the stash is not counted in available(),
            // the FIFO overflows forever, and each overflow resets the FIFO.
            // One 1-byte probe read lets it recover.
            want = 1;
        }
        else if (want > sizeof(buffer))
        {
            want = sizeof(buffer);
        }
        // HardwareSerial::read(buf, n) is non-blocking: it returns whatever
        // is in the ring buffer, so the spin loop is never held up.
        size_t got = this->uart->read(buffer, want);
        if (got == 0)
        {
            break;
        }
        this->diag_bytes += (uint32_t)got;

        // Hex-dump the first bytes ever received once, for baud/wiring
        // triage: valid N10 frames begin with A5 5A.
        if (!this->diag_dump_done)
        {
            size_t take = got < (sizeof(this->diag_first) - this->diag_first_len)
                                ? got
                                : (sizeof(this->diag_first) - this->diag_first_len);
            memcpy(this->diag_first + this->diag_first_len, buffer, take);
            this->diag_first_len += take;
            if (this->diag_first_len >= sizeof(this->diag_first))
            {
                this->diag_dump_done = true;
                Serial.print("[N10Lidar] first bytes:");
                for (size_t i = 0; i < sizeof(this->diag_first); i++)
                {
                    Serial.printf(" %02X", this->diag_first[i]);
                }
                Serial.println();
            }
        }

        size_t decoded = this->decoder.feed(buffer, got, this->pending_packets, 8);
        this->diag_packets += (uint32_t)decoded;
        for (size_t i = 0; i < decoded; i++)
        {
            // Boot triage: the first packets reveal the device's angle step
            // and packets-per-revolution, which aggregate counters cannot.
            if (this->diag_boot_logged < 40)
            {
                this->diag_boot_logged++;
                const n10::Packet &pkt = this->pending_packets[i];
                Serial.printf("[N10Lidar] boot pkt %u: start=%.2f end=%.2f points=%u\n",
                              (unsigned)this->diag_boot_logged,
                              pkt.start_angle_deg, pkt.end_angle_deg,
                              (unsigned)pkt.point_count);
            }
            if (this->accumulator.willWrap(this->pending_packets[i]))
            {
                // The previous revolution is complete: publish it, then start
                // a fresh set of bins for the wrapping packet's revolution.
                this->publishScan();
                this->accumulator.resetBins();
            }
            this->accumulator.addPacket(this->pending_packets[i]);
        }
    }
}

void N10Lidar::scanCallback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)timer;
    (void)last_call_time;
    // Start receiving on the first loop-driven tick (see the header comment
    // in startUart), then drain immediately so the first bytes are parsed.
    this->startUart();

    // Record how late this callback is and how much data had accumulated.
    // If the max gap is ~100 ms the executor is healthy and the loss is in
    // the UART driver/ISR; if it is hundreds of ms to seconds, something
    // else in the loop (Wi-Fi/micro-ROS/I2C) is blocking the drain.
    uint32_t now_ms = millis();
    if (this->diag_last_drain_ms != 0)
    {
        uint32_t gap_ms = now_ms - this->diag_last_drain_ms;
        if (gap_ms > this->diag_max_drain_gap_ms)
        {
            this->diag_max_drain_gap_ms = gap_ms;
        }
    }
    this->diag_last_drain_ms = now_ms;
    uint32_t backlog = (uint32_t)this->uart->available();
    if (backlog > this->diag_max_backlog)
    {
        this->diag_max_backlog = backlog;
    }

    this->drainUart();

    // One status line per ~10 s of WALL-CLOCK time, not per 100 callbacks.
    // The timer is nominal 100 ms, but Configuration::spin() used to run
    // three blocking rclc_executor_spin_some(100 ms) calls plus a 100 ms
    // delay, so the callback actually ran at ~4 Hz and 100 callbacks covered
    // ~23 s. Counting callbacks as "10 s" over-reported every rate by ~2.3x
    // in the earlier investigation. Elapsed time keeps this correct no
    // matter how the loop is scheduled.
    uint32_t elapsed_ms = now_ms - this->diag_window_start_ms;
    if (elapsed_ms < 10000)
    {
        return;
    }
    this->diag_window_start_ms = now_ms;
    const double seconds = (double)elapsed_ms / 1000.0;
    const double bytes_per_s = (double)this->diag_bytes / seconds;
    const double packets_per_s = (double)this->diag_packets / seconds;
    const double scans_per_s = (double)this->diag_publishes / seconds;

    Serial.printf("[N10Lidar] status (%.2f s): %u bytes (%.1f kB/s), "
                  "%u packets (%.1f pkt/s), %u scans (%.2f Hz), "
                  "%u publish errors total\n",
                  seconds, this->diag_bytes, bytes_per_s / 1000.0,
                  this->diag_packets, packets_per_s,
                  this->diag_publishes, scans_per_s,
                  this->diag_publish_errors);
    // A healthy N10: ~16.3 kB/s, ~280 pkt/s, ~10 rev/s at 28 packets/rev.
    // More than the 230400-baud line rate (23.04 kB/s) is physically
    // impossible and means the window/counter logic is wrong, not the link.
    if (bytes_per_s > 23040.0)
    {
        Serial.println("[N10Lidar] WARNING: measured byte rate exceeds the "
                       "230400-baud line rate; the status window is wrong.");
    }
    if (this->diag_publishes > 0)
    {
        // Packets per published scan: the device sends ~28 packets per
        // revolution, so a value far below that means frame loss, and a
        // value above it means spurious wraps.
        Serial.printf("[N10Lidar] packets per scan: %.1f (expected ~28)\n",
                      (double)this->diag_packets / (double)this->diag_publishes);
    }
    // Loss mechanism triage: checksum failures mean frames arrived but
    // were rejected; resync bytes are the garbage burned while hunting for
    // the next magic. The counters alone CANNOT distinguish a corrupted
    // byte from a single dropped byte (both destroy exactly one frame).
    // Scheduling evidence: >~200 ms means the loop stopped calling the drain
    // (Wi-Fi/micro-ROS/I2C blocked it); ~100 ms with a large backlog means
    // the UART ISR/driver is losing bytes even though the loop is on time.
    Serial.printf("[N10Lidar] scheduling: max drain gap %lu ms, max backlog %lu B\n",
                  (unsigned long)this->diag_max_drain_gap_ms,
                  (unsigned long)this->diag_max_backlog);
    Serial.printf("[N10Lidar] rejects: %u checksum-fail, %u resync bytes\n",
                  (unsigned)this->decoder.stat_checksum_fail(),
                  (unsigned)this->decoder.stat_resync_bytes());
    // UART driver events settle that question: overflow means bytes were
    // lost, frame/parity/break means the line or baud is damaged.
    Serial.printf("[N10Lidar] uart errors: fifo_ovf=%lu buffer_full=%lu "
                  "frame=%lu parity=%lu break=%lu\n",
                  (unsigned long)this->diag_uart_fifo_ovf,
                  (unsigned long)this->diag_uart_buffer_full,
                  (unsigned long)this->diag_uart_frame_err,
                  (unsigned long)this->diag_uart_parity_err,
                  (unsigned long)this->diag_uart_break);

    this->decoder.resetStats(); // per-window counters, like the others
    this->diag_bytes = 0;
    this->diag_packets = 0;
    this->diag_publishes = 0;
    this->diag_uart_fifo_ovf = 0;
    this->diag_uart_buffer_full = 0;
    this->diag_uart_frame_err = 0;
    this->diag_uart_parity_err = 0;
    this->diag_uart_break = 0;
    this->diag_max_drain_gap_ms = 0;
    this->diag_max_backlog = 0;
}

void N10Lidar::countUartError(hardwareSerial_error_t err)
{
    // Runs in the Arduino UART event task, not the main loop. Keep it to a
    // counter increment: 32-bit aligned stores are atomic on the ESP32.
    switch (err)
    {
    case UART_FIFO_OVF_ERROR:
        this->diag_uart_fifo_ovf++;
        break;
    case UART_BUFFER_FULL_ERROR:
        this->diag_uart_buffer_full++;
        break;
    case UART_FRAME_ERROR:
        this->diag_uart_frame_err++;
        break;
    case UART_PARITY_ERROR:
        this->diag_uart_parity_err++;
        break;
    case UART_BREAK_ERROR:
        this->diag_uart_break++;
        break;
    default:
        break;
    }
}

bool N10Lidar::registerCallbacks()
{
    if (!this->publishers->canRegisterPublisher())
    {
        Serial.println("[N10Lidar] Not enough publisher capacity.");
        return false;
    }

    Serial.println("[N10Lidar] Registering publisher callback");
    return this->publishers->registerPublisher(
               this->scanTopic,
               [this](rcl_timer_t *timer, uint64_t currentTime)
               { this->scanCallback(timer, (int64_t)currentTime); }) >= 0;
}

N10Lidar::N10FactoryResult N10Lidar::createFromJsonN10(
    const char *name,
    JsonObject &component,
    MicroRosPublishers *publishers)
{
    N10FactoryResult result = {nullptr, nullptr};

    Serial.printf("[createComponentN10] Called for name: %s\n", name);

    // Extract the configuration. Every field is optional so a minimal config
    // keeps working; defaults follow docs/README.md.
    int updateInterval = component["config"]["topicUpdateInterval"] | 100;
    // This timer is the only thing that drains the UART, so it must stay
    // well below the ~1 s the 16 kB ring buffer survives at 16.3 kB/s. A
    // 250 ms period accumulates ~4 kB; anything slower risks a buffer-full
    // stall (the driver itself is also hardened against that now).
    if (updateInterval > 250)
    {
        Serial.printf("[createComponentN10] topicUpdateInterval %d ms is too slow "
                      "for UART draining; clamping to 250 ms.\n", updateInterval);
        updateInterval = 250;
    }
    const char *topicName = component["config"]["topic"] | "/scan";
    const char *frameIdValue = component["config"]["frameId"] | "laser_link";
    int bins = component["config"]["bins"] | 360;
    double rangeMin = component["config"]["rangeMin"] | 0.05;
    double rangeMax = component["config"]["rangeMax"] | 12.0;

    Serial.printf("[createComponentN10] topic: %s, frame: %s, bins: %d, range: %.2f..%.2f m\n",
                  topicName != nullptr ? topicName : "<missing>",
                  frameIdValue != nullptr ? frameIdValue : "<missing>",
                  bins, rangeMin, rangeMax);

    if (!topicName || topicName[0] == '\0' || updateInterval <= 0)
    {
        Serial.println("[createComponentN10] Invalid topic or update interval.");
        return result;
    }
    if (bins < 32 || bins > 360)
    {
        // 360 bins already match the device's ~1 deg native resolution;
        // beyond that the ~5.8 kB LaserScan (ranges + intensities) grows
        // without adding information and stresses the micro-ROS transport.
        Serial.println("[createComponentN10] bins must be within 32..360.");
        return result;
    }
    if (rangeMin < 0.0 || rangeMax <= rangeMin || rangeMax > 30.0)
    {
        Serial.println("[createComponentN10] Invalid range limits.");
        return result;
    }

    // Extract the pin configuration. Prefer explicit rx/tx roles; fall back
    // to the historical order (tx first, rx second) for configs saved without
    // capabilities.
    JsonArray pinArray = component["pins"];
    Serial.printf("[createComponentN10] pinArray size: %d\n", pinArray.size());
    if (pinArray.size() != 2)
    {
        Serial.println("[createComponentN10] Exactly two pins are required.");
        return result;
    }

    // Resolve the TX/RX roles. Explicit rx/tx capabilities win; otherwise
    // infer from the pin name (TXD*/RXD*); only if that fails, fall back to
    // the array order (tx first). Order-only resolution is dangerous: a
    // config saved with RXD1 listed first would silently swap the roles.
    int txPin = -1;
    int rxPin = -1;
    for (int i = 0; i < pinArray.size(); i++)
    {
        const char *capability = pinArray[i]["capability"];
        const char *pinName = pinArray[i]["name"];
        int number = pinArray[i]["number"] | -1;

        int role = 0; // 1 = tx, 2 = rx
        if (capability != nullptr)
        {
            if (strcmp(capability, "rx") == 0)
            {
                role = 2;
            }
            else if (strcmp(capability, "tx") == 0)
            {
                role = 1;
            }
        }
        if (role == 0 && pinName != nullptr)
        {
            // Case-insensitive scan for TX/RX in names like TXD1, RXD0.
            bool hasTx = false, hasRx = false;
            for (const char *p = pinName; *p != '\0'; p++)
            {
                char c = *p | 0x20;
                if (c == 't' && p[1] != '\0' && ((p[1] | 0x20) == 'x'))
                {
                    hasTx = true;
                }
                if (c == 'r' && p[1] != '\0' && ((p[1] | 0x20) == 'x'))
                {
                    hasRx = true;
                }
            }
            if (hasTx && !hasRx)
            {
                role = 1;
            }
            else if (hasRx && !hasTx)
            {
                role = 2;
            }
        }

        if (role == 1 && txPin < 0)
        {
            txPin = number;
        }
        else if (role == 2 && rxPin < 0)
        {
            rxPin = number;
        }
    }
    if (txPin < 0 || rxPin < 0)
    {
        // Last resort: array order (tx first, rx second).
        txPin = pinArray[0]["number"] | -1;
        rxPin = pinArray[1]["number"] | -1;
    }

    if (rxPin < 0 || txPin < 0 || rxPin == txPin)
    {
        Serial.println("[createComponentN10] rx and tx must be two different valid pins.");
        return result;
    }
    if (isReservedPin(rxPin) || isReservedPin(txPin) || rxPin > 48 || txPin > 48)
    {
        Serial.println("[createComponentN10] A scanner pin is reserved (0, 19, 20, 43-46). "
                       "Use another GPIO pair.");
        return result;
    }

    // The selected pins are wired explicitly in uart->begin(), and the
    // ESP32-S3 GPIO matrix routes any pin to any UART, so no UART instance
    // needs to be configured. Pick a free hardware peripheral automatically:
    // the first scanner gets Serial1, the second Serial2 (UART0 is the debug
    // console and stays reserved for it).
    static int s_nextUart = 1;
    HardwareSerial *uart = nullptr;
    if (s_nextUart == 1)
    {
        uart = &Serial1;
        s_nextUart = 2;
    }
    else if (s_nextUart == 2)
    {
        uart = &Serial2;
        s_nextUart = 3;
    }
    if (uart == nullptr)
    {
        Serial.println("[createComponentN10] No free hardware UART for a third scanner "
                       "(UART0 is the console, UART1/UART2 are taken).");
        return result;
    }
    Serial.printf("[createComponentN10] wiring: lidar TX -> ESP32 GPIO%d (rx) on %s, "
                  "ESP32 GPIO%d (tx) -> lidar RX\n",
                  rxPin, uart == &Serial1 ? "Serial1" : "Serial2", txPin);

    // Bin storage. These arrays become the message's ranges/intensities
    // sequences; the component frees them again.
    float *range_bins = (float *)malloc((size_t)bins * sizeof(float));
    float *intensity_bins = (float *)malloc((size_t)bins * sizeof(float));
    if (range_bins == nullptr || intensity_bins == nullptr)
    {
        Serial.println("[createComponentN10] Out of memory for scan bins.");
        free(range_bins);
        free(intensity_bins);
        return result;
    }

    std::string topic(topicName);
    result.scanTopic = new GeneralTopic(
        const_cast<char *>(topic.c_str()), topic.size() + 1,
        sizeof(sensor_msgs__msg__LaserScan), updateInterval,
        *rosidl_typesupport_c__get_message_type_support_handle__sensor_msgs__msg__LaserScan());

    Serial.println("[createComponentN10] Creating N10Lidar instance...");
    result.lidar = new N10Lidar(uart, rxPin, txPin, result.scanTopic, publishers,
                                range_bins, intensity_bins,
                                frameIdValue != nullptr ? frameIdValue : "laser_link",
                                (size_t)bins, rangeMin, rangeMax);
    if (!result.lidar->isInitialized())
    {
        delete result.lidar;
        delete result.scanTopic;
        result = {nullptr, nullptr};
        return result;
    }

    Serial.printf("[createComponentN10] N10 '%s' initialized on %s.\n",
                  name, topic.c_str());
    return result;
}
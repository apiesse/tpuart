#include "TPUart/DataLinkLayer.h"
#include "TPUart/Interface/EspIdf.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

// Model the IDF boundary that matters to Receiver: available() sees only the
// ring buffer, never the hardware FIFO. TP bytes arrive 13 bits apart at 9600
// bit/s; a UART timeout is measured in 11-bit 8E1 characters at the UART baud.
static uint64_t nowUs = 0;
unsigned long millis() { return nowUs / 1000; }
unsigned long micros() { return nowUs; }
void vTaskDelay(TickType_t ticks) { nowUs += ticks * 1000; }

struct MockUart {
    bool installed = false;
    int baud = 19200;
    int fullThreshold = 120;
    int timeoutSymbols = 10;
    int eventCapacity = 0;
    size_t ringCapacity = 0;
    int deleteCount = 0;
    int failAt = 0;
    int configStep = 0;
    size_t largestEventCount = 0;
    uint64_t lastByteUs = 0;
    std::deque<std::pair<uint64_t, uint8_t>> wire;
    std::deque<uint8_t> fifo, ring;
    std::deque<uart_event_t> events;

    uint64_t timeoutUs() const { return (11000000ULL * timeoutSymbols + baud - 1) / baud; }
    void flushFifo() {
        if (fifo.empty()) return;
        // As the driver: a full ring buffer refuses the chunk and the bytes are lost
        // once the FIFO overruns. The notice needs room in the event queue.
        const bool refused = ring.size() + fifo.size() > ringCapacity;
        if (!refused) ring.insert(ring.end(), fifo.begin(), fifo.end());
        fifo.clear();
        if (refused) {
            if (events.size() < static_cast<size_t>(eventCapacity)) events.push_back({UART_BUFFER_FULL});
            return;
        }
        if (events.size() < static_cast<size_t>(eventCapacity))
            events.push_back({UART_DATA});
        largestEventCount = std::max(largestEventCount, events.size());
    }
    void pump() {
        while (!wire.empty() && wire.front().first <= nowUs) {
            auto byte = wire.front(); wire.pop_front();
            if (!fifo.empty() && byte.first - lastByteUs >= timeoutUs()) flushFifo();
            fifo.push_back(byte.second);
            lastByteUs = byte.first;
            if (fifo.size() >= static_cast<size_t>(fullThreshold)) flushFifo();
        }
        if (!fifo.empty() && nowUs - lastByteUs >= timeoutUs()) flushFifo();
    }
    esp_err_t configure() { return ++configStep == failAt ? ESP_FAIL : ESP_OK; }
} uart;

unsigned uxQueueSpacesAvailable(QueueHandle_t) {
    uart.pump();
    return uart.eventCapacity - uart.events.size();
}
int xQueueReceive(QueueHandle_t, void *event, TickType_t) {
    uart.pump();
    if (uart.events.empty()) return pdFALSE;
    *static_cast<uart_event_t *>(event) = uart.events.front(); uart.events.pop_front();
    return pdTRUE;
}
void xQueueReset(QueueHandle_t) { uart.events.clear(); }
esp_err_t uart_driver_install(uart_port_t, int rxSize, int, int capacity, QueueHandle_t *queue, int) {
    assert(!uart.installed);
    uart.installed = true;
    uart.fullThreshold = 120;
    uart.timeoutSymbols = 10;
    uart.eventCapacity = capacity;
    uart.ringCapacity = rxSize;
    uart.configStep = 0;
    *queue = &uart;
    return ESP_OK;
}
esp_err_t uart_driver_delete(uart_port_t) {
    assert(uart.installed);
    uart.installed = false;
    ++uart.deleteCount;
    uart.wire.clear(); uart.fifo.clear(); uart.ring.clear(); uart.events.clear();
    return ESP_OK;
}
esp_err_t uart_param_config(uart_port_t, const uart_config_t *config) {
    uart.baud = config->baud_rate;
    return uart.configure();
}
esp_err_t uart_set_pin(uart_port_t, int, int, int, int) { return uart.configure(); }
esp_err_t uart_set_rx_full_threshold(uart_port_t, int threshold) {
    if (uart.configure() != ESP_OK) return ESP_FAIL;
    uart.fullThreshold = threshold;
    return ESP_OK;
}
esp_err_t uart_set_rx_timeout(uart_port_t, uint8_t timeout) {
    if (uart.configure() != ESP_OK) return ESP_FAIL;
    uart.timeoutSymbols = timeout;
    return ESP_OK;
}
esp_err_t uart_get_buffered_data_len(uart_port_t, size_t *length) {
    uart.pump(); *length = uart.ring.size(); return ESP_OK;
}
esp_err_t uart_get_tx_buffer_free_size(uart_port_t, size_t *length) {
    *length = 512; return ESP_OK;
}
int uart_write_bytes(uart_port_t, const void *data, size_t length) {
    const auto *bytes = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < length; ++i) {
        if (bytes[i] == U_RESET_REQ) uart.ring.push_back(U_RESET_IND);
    }
    return length;
}
int uart_read_bytes(uart_port_t, void *data, uint32_t length, TickType_t) {
    uart.pump();
    const size_t size = std::min<size_t>(length, uart.ring.size());
    for (size_t i = 0; i < size; ++i) {
        static_cast<uint8_t *>(data)[i] = uart.ring.front(); uart.ring.pop_front();
    }
    return size;
}
esp_err_t uart_flush_input(uart_port_t) {
    uart.wire.clear(); uart.fifo.clear(); uart.ring.clear(); return ESP_OK;
}

static std::vector<uint8_t> longFrame(size_t size = 135) {
    // Extended TP frame for the OTA DATA112 envelope (126 APDU bytes).
    assert(size >= 10 && size <= 264);
    std::vector<uint8_t> bytes(size, 0xFF);
    const uint8_t header[] = {0x30, 0x60, 0x11, 0x62, 0x11, 0x27,
                             static_cast<uint8_t>(size - 9), 0x62, 0xC7};
    std::copy(std::begin(header), std::end(header), bytes.begin());
    uint8_t checksum = 0xFF;
    for (size_t i = 0; i + 1 < bytes.size(); ++i) checksum ^= bytes[i];
    bytes.back() = checksum;
    TPUart::Frame frame(reinterpret_cast<const char *>(bytes.data()), bytes.size(), false);
    assert(frame.isValid());
    return bytes;
}

static void receiveLongFrame(bool legacyThresholds, int baud, unsigned phaseMs = 4,
                             size_t size = 135) {
    uart = MockUart{};
    nowUs = 0;
    TPUart::Interface::EspIdf interface(1, 2, 3, baud);
    TPUart::DataLinkLayer dll;
    std::vector<std::vector<uint8_t>> received;
    std::vector<std::string> errors;
    dll.registerMessage([&](const char *message, bool error) {
        if (error) errors.emplace_back(message);
    });
    dll.registerReceivedFrame([&](TPUart::Frame &frame) {
        received.emplace_back(frame.data(), frame.data() + frame.size());
    });
    dll.begin(TPUart::BCU_NCN5120, &interface);
    dll.process();
    assert(uart.installed);
    // The DLL probes at 19200 first. Reopen the real backend at either supported
    // UART speed without changing the physical TP byte rate.
    interface.end();
    interface.begin(baud);
    if (legacyThresholds) { uart.fullThreshold = 120; uart.timeoutSymbols = 10; }
    const auto bytes = longFrame(size);
    const uint64_t base = nowUs;
    for (size_t i = 0; i < bytes.size(); ++i)
        uart.wire.emplace_back(base + 1000 + i * 1354, bytes[i]);
    // At 164 ms the legacy FIFO has exposed 120 bytes. At 184 ms its
    // remaining 15 bytes are still hidden, so the real Receiver marks a
    // timeout. When the tail finally arrives it discards the valid frame.
    // Keep the original 240 ms legacy reproduction, but allow the longer
    // length-boundary frames to finish plus at least two more polling periods.
    const uint64_t durationMs = std::max<uint64_t>(240, (1000 + (bytes.size() - 1) * 1354 + 999) / 1000 + 60);
    for (uint64_t ms = phaseMs; ms <= durationMs + phaseMs; ms += 20) {
        nowUs = base + ms * 1000;
        dll.process();
    }
    if (legacyThresholds && baud == 19200) {
        assert(received.empty());
        assert(dll.getStatistics().getRxDiscardedBytes() > 0);
    }
    else {
        const std::vector<std::vector<uint8_t>> expected{bytes};
        if (received != expected) {
            std::fprintf(stderr, "Receive mismatch: baud=%d phase=%u expected=%zu bytes received=%zu frames\n",
                         baud, phaseMs, bytes.size(), received.size());
            for (const auto &error : errors) std::fprintf(stderr, "%s\n", error.c_str());
        }
        assert(received == expected);
    }
    assert(!interface.overflow());
    dll.end(false);
}

static void checkConfigurationFailure() {
    for (const int failAt : {1, 2, 3, 4}) {
        uart = MockUart{};
        uart.failAt = failAt;
        TPUart::Interface::EspIdf interface(1, 2, 3);
        interface.begin(19200);
        assert(!uart.installed && uart.deleteCount == 1);
        assert(!interface.available() && !interface.write(0));
        uart.failAt = 0;
        interface.begin(19200);
        assert(uart.installed && uart.fullThreshold == 1 && uart.timeoutSymbols == 2);
        interface.end();
        assert(uart.deleteCount == 2);
    }
}

static void checkEventQueueMarginAndErrors() {
    uart = MockUart{};
    nowUs = 0;
    TPUart::Interface::EspIdf interface(1, 2, 3);
    interface.begin(19200);
    // A 20 ms poll plus a 20 ms transmitter slice at TP1 speed must not
    // exhaust the queue and falsely invalidate a continuous byte stream.
    for (unsigned i = 0; i < 31; ++i) uart.wire.emplace_back(i * 1354, 0xFF);
    nowUs = 42000;
    assert(interface.available());
    assert(!interface.overflow());
    assert(uart.largestEventCount == 31);
    assert(uart.largestEventCount < static_cast<size_t>(uart.eventCapacity));
    // Allow one additional delayed poll without the old 32-event queue's false
    // overflow; genuine queue exhaustion below remains conservatively invalid.
    for (unsigned i = 0; i < 45; ++i) uart.wire.emplace_back(nowUs + i * 1354, 0xFF);
    nowUs += 61000;
    assert(interface.available());
    assert(!interface.overflow());
    assert(uart.largestEventCount == 45);
    // Real overflow notifications must still invalidate the stream.
    for (const int type : {UART_FIFO_OVF, UART_BUFFER_FULL}) {
        uart.events.push_back({type});
        assert(interface.overflow());
        assert(!interface.overflow());
    }
    interface.flush();
    // 200 ms of unserved traffic fill the event queue but lose no byte.
    const auto unserved = [&](unsigned bytes) {
        for (unsigned i = 0; i < bytes; ++i) uart.wire.emplace_back(nowUs + i * 1354, 0xFF);
        nowUs += bytes * 1354 + 2000;
    };
    unserved(150);
    assert(interface.pending() == 150);
    assert(uart.largestEventCount == static_cast<size_t>(uart.eventCapacity));
#if CONFIG_UART_ISR_IN_IRAM
    assert(!interface.overflow());
#else
    // Without the IRAM ISR a FIFO overrun may hide behind the full queue.
    assert(interface.overflow());
#endif
    assert(!interface.overflow());
    // The ring buffer filled up: the notice was dropped with the queue full, the
    // buffer level still tells.
    unserved(512);
    assert(interface.overflow());
    interface.flush();
    assert(!interface.overflow());
}

static void checkRepetitionWithHighBytes() {
    auto bytes = longFrame();
    TPUart::Frame frame(reinterpret_cast<const char *>(bytes.data()), bytes.size(), false);
    TPUart::RepetitionFilter filter;
    const auto updateChecksum = [&]() {
        uint8_t checksum = 0xFF;
        for (size_t i = 0; i + 1 < bytes.size(); ++i) checksum ^= bytes[i];
        bytes.back() = checksum;
        assert(frame.isValid());
    };

    // Exercise the public filter contract with CRC input bytes above 0x7f,
    // under both signed- and unsigned-char builds. The retry bit is ignored,
    // but a changed high-bit payload byte must produce a different identity.
    assert(!filter.check(frame));
    assert(filter.check(frame));
    bytes[0] ^= 0x20;
    updateChecksum();
    assert(filter.check(frame));
    bytes[12] = 0x80;
    updateChecksum();
    assert(!filter.check(frame));
    assert(filter.check(frame));
    bytes[12] = 0xFF;
    updateChecksum();
    assert(!filter.check(frame));
    assert(filter.check(frame));
    assert(filter.size() == 1);
}

int main() {
    receiveLongFrame(true, 19200); // Regression reproduction with IDF defaults.
    for (unsigned phaseMs = 0; phaseMs < 20; ++phaseMs) {
        receiveLongFrame(false, 19200, phaseMs);
        receiveLongFrame(false, 38400, phaseMs);
        // Each queue entry adds three bytes. Cover 0x7f/0x80, 0xff/0x100,
        // and the maximum extended frame so both length bytes are exercised.
        for (const size_t size : {124U, 125U, 252U, 253U, 264U}) {
            receiveLongFrame(false, 19200, phaseMs, size);
            receiveLongFrame(false, 38400, phaseMs, size);
        }
    }
    checkConfigurationFailure();
    checkEventQueueMarginAndErrors();
    checkRepetitionWithHighBytes();
}

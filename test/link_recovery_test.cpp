#include "TPUart/DataLinkLayer.h"
#include <algorithm>
#include <cassert>
#include <deque>
#include <functional>
#include <string>
#include <vector>

// The receiver against a simulated NCN5130 on a bus with real timing: TP bytes 1354 us
// apart, UART bytes 573 us long, and a host that runs process() when a byte arrives or
// after 20 ms, as knx_task does.
static uint64_t nowUs = 0;
unsigned long millis() { return nowUs / 1000; }
unsigned long micros() { return nowUs; }
void vTaskDelay(TickType_t ticks) { nowUs += ticks * 1000; }

static const uint64_t TP_BYTE = 1354, UART_BYTE = 573;

class Bcu : public TPUart::Interface::Abstract
{
public:
    std::deque<std::pair<uint64_t, uint8_t>> wire; // towards the host, by arrival time
    std::vector<uint64_t> acknowledges;            // time the BCU has the complete byte
    bool crc = false, answers = true, confirms = true;
    uint16_t address = 0;
    unsigned resetRequests = 0, stateRequests = 0, telegrams = 0;

    void flush() override
    {
        while (!wire.empty() && wire.front().first <= nowUs) wire.pop_front();
    }
    void begin(int) override {}
    void end() override {}
    bool available() override { return pending() > 0; }
    size_t pending() override
    {
        size_t count = 0;
        while (count < wire.size() && wire[count].first <= nowUs) ++count;
        return count;
    }
    bool availableForWrite() override { return true; }
    int read() override
    {
        if (!available()) return -1;
        const int value = wire.front().second;
        wire.pop_front();
        return value;
    }
    bool write(char raw) override
    {
        const uint8_t value = static_cast<uint8_t>(raw);
        lineFree = std::max(lineFree, nowUs) + UART_BYTE;
        if (lineFree < resetUntil) return true; // the chip hears nothing while it restarts
        if (operands)
        {
            if (command == U_NCN5120_SET_ADDRESS_REQ && operands > 1) address = address << 8 | value;
            if (!--operands && (command & 0xC0) == U_L_DATA_END_REQ)
            {
                ++telegrams;
                if (confirms)
                {
                    arrive(afterTelegram(lineFree + 20000), 0x8B);
                }
            }
            return true;
        }
        command = value;
        if (value & 0x80 && value < 0xC0) operands = 1;
        else if ((value & 0xC0) == U_L_DATA_END_REQ) operands = 1;
        else if (value == U_NCN5120_SET_ADDRESS_REQ) operands = 3;
        else if (value == U_RESET_REQ) { ++resetRequests; resetUntil = lineFree + 25000; powerOn(resetUntil); }
        else if (value == U_STATE_REQ) { ++stateRequests; answer(0x07); }
        else if (value == U_SYSTEM_STATE_REQ) { answer(0x4B); answer(0xFB); }
        else if (value == (U_NCN5120_CONFIGURE_REQ | U_NCN5120_CONFIGURE_CRC_CCITT_REQ)) { crc = true; answer(0x09); }
        else if ((value & 0xF8) == U_ACK_REQ) acknowledges.push_back(lineFree);
        return true;
    }

    void arrive(uint64_t time, uint8_t value)
    {
        const auto later = [](uint64_t t, const std::pair<uint64_t, uint8_t> &entry) { return t < entry.first; };
        wire.insert(std::upper_bound(wire.begin(), wire.end(), time, later), {time, value});
    }
    // Loses mode and address like the chip.
    void powerOn(uint64_t time) { crc = false; address = 0; arrive(time, U_RESET_IND); }

    // Returns when the last octet of the telegram itself has arrived.
    uint64_t bus(std::vector<uint8_t> bytes, uint64_t start, bool withCrc = true)
    {
        const size_t size = bytes.size();
        if (withCrc && crc)
        {
            uint16_t sum = 0xFFFF;
            for (uint8_t byte : bytes)
            {
                sum ^= byte << 8;
                for (int bit = 0; bit < 8; ++bit) sum = sum & 0x8000 ? sum << 1 ^ 0x1021 : sum << 1;
            }
            bytes.push_back(sum >> 8);
            bytes.push_back(sum & 0xFF);
        }
        for (size_t i = 0; i < bytes.size(); ++i) arrive(start + i * TP_BYTE, bytes[i]);
        busy.push_back({start, start + bytes.size() * TP_BYTE});
        return start + (size - 1) * TP_BYTE;
    }

private:
    std::vector<std::pair<uint64_t, uint64_t>> busy;
    uint64_t lineFree = 0, resetUntil = 0;
    uint8_t command = 0;
    unsigned operands = 0;
    // The BCU neither answers nor sends inside a telegram it is forwarding.
    uint64_t afterTelegram(uint64_t time) const
    {
        for (const auto &period : busy)
            if (time >= period.first && time < period.second) time = period.second;
        return time;
    }
    void answer(uint8_t value) { if (answers) arrive(afterTelegram(lineFree + UART_BYTE), value); }
};

// Group telegram 1.1.10 -> 1/0/x with chosen payload.
static std::vector<uint8_t> telegram(std::vector<uint8_t> payload = {0x00, 0x81}, uint8_t destination = 1)
{
    std::vector<uint8_t> bytes{0xBC, 0x11, 0x0A, 0x08, destination, static_cast<uint8_t>(0xE0 | (payload.size() - 1))};
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    uint8_t checksum = 0xFF;
    for (uint8_t byte : bytes) checksum ^= byte;
    bytes.push_back(checksum);
    return bytes;
}

static std::vector<uint8_t> extendedTelegram(size_t apdu)
{
    std::vector<uint8_t> bytes{0x3C, 0xE0, 0x11, 0x0A, 0x08, 0x01, static_cast<uint8_t>(apdu)};
    bytes.resize(8 + apdu, 0x00);
    uint8_t checksum = 0xFF;
    for (uint8_t byte : bytes) checksum ^= byte;
    bytes.push_back(checksum);
    return bytes;
}

static TPUart::Frame *outgoing(size_t payload = 2)
{
    const auto bytes = payload <= 16 ? telegram(std::vector<uint8_t>(payload, 0x00), 9) : extendedTelegram(payload);
    return new TPUart::Frame(reinterpret_cast<const char *>(bytes.data()), static_cast<unsigned short>(bytes.size()));
}

struct Device
{
    Bcu bcu;
    TPUart::DataLinkLayer dll;
    std::vector<std::vector<uint8_t>> received;
    std::vector<bool> results;
    bool disconnected = false;
    std::function<void()> onReceive;

    Device()
    {
        nowUs = 1000000;
        dll.registerReceivedFrame([this](TPUart::Frame &frame) {
            if (frame.isTransmitted()) return;
            received.emplace_back(frame.data(), frame.data() + frame.size());
            if (onReceive) onReceive();
        });
        dll.registerTransmitResult([this](TPUart::Frame &, bool success) { results.push_back(success); });
        dll.registerCheckAcknowledge([](unsigned short, bool) { return TPUart::ACK_Addressed; });
        dll.begin(TPUart::BCU_NCN5120, &bcu);
        dll.setOwnAddress(0x110B);
        run(3000);
        assert(configured() && !dll.getReceiver()._invalid && bcu.resetRequests == 1);
    }
    ~Device() { dll.end(false); }

    bool configured() const { return bcu.crc && bcu.address == 0x110B; }
    const TPUart::Statistics::Lifetime &stats() { return dll.getStatistics().lifetime(); }

    void run(unsigned milliseconds)
    {
        const uint64_t end = nowUs + milliseconds * 1000ULL;
        while (nowUs < end)
        {
            dll.process();
            disconnected |= !dll.isConnected();
            if (bcu.available()) continue;
            const uint64_t poll = std::min(end, nowUs + 20000);
            nowUs = bcu.wire.empty() ? poll : std::min(poll, bcu.wire.front().first);
        }
    }
};

// K1: nobody else talks. The unit must come back alone, without losing its queue.
static void truncatedOnSilentBus(size_t length)
{
    Device device;
    auto bytes = telegram({0x00, 0x80, 0x03, 0x0B});
    bytes.resize(length);
    device.bcu.bus(bytes, nowUs + 1000, false);
    device.run(5);
    assert(device.dll.pushTransmitQueue(outgoing()));
    const unsigned requests = device.bcu.stateRequests;
    device.run(10000);
    assert(!device.dll.getReceiver()._invalid && !device.disconnected);
    assert(device.bcu.stateRequests >= requests + 9);
    assert(device.results == std::vector<bool>{true});
    assert(device.bcu.resetRequests == 1 && device.stats().bcuResets == 0);
    assert(device.stats().invalidEvents == 1 && device.stats().recoveries == 1);
    assert(device.stats().rxDiscardedBytes == length);
    device.bcu.bus(telegram(), nowUs + 1000);
    device.run(100);
    assert(device.received == std::vector<std::vector<uint8_t>>{telegram()});
}

static void badChecksum()
{
    Device device;
    // 0x03, 0x8B and 0x0B are a BCU reset and confirmations when taken for services.
    auto bytes = telegram({0x00, 0x80, 0x03, 0x8B, 0x0B, 0x03});
    bytes.back() ^= 0x10;
    device.bcu.confirms = false;
    assert(device.dll.pushTransmitQueue(outgoing()));
    device.run(100);
    assert(device.dll.getTransmitter().awaitResponse());
    const uint64_t end = device.bcu.bus(bytes, nowUs + 1000);
    // The next telegram follows as soon as the bus allows.
    device.bcu.bus(telegram(), end + 8000);
    device.run(200);
    assert(device.received == std::vector<std::vector<uint8_t>>{telegram()});
    assert(device.results.empty() && device.dll.getTransmitter().awaitResponse());
    assert(device.stats().bcuResets == 0 && device.bcu.resetRequests == 1);
    assert(!device.dll.getReceiver()._invalid);
}

// Attached in the middle of a telegram: its data must not be executed.
static void startsInsideTelegram()
{
    Device device;
    device.bcu.bus({0x42, 0x03, 0x03, 0x8B, 0x03}, nowUs + 1000, false);
    device.run(100);
    assert(device.stats().bcuResets == 0 && !device.dll.getReceiver()._invalid);
    assert(device.stats().rxDiscardedBytes == 5);
}

static void bcuResetOnSilentLine()
{
    Device device;
    device.bcu.powerOn(nowUs + 50000);
    device.run(500);
    assert(device.configured() && device.stats().bcuResets == 1 && device.bcu.resetRequests == 1);
    device.bcu.bus(telegram(), nowUs + 1000);
    device.run(100);
    assert(device.received.size() == 1);

    // While the receiver is out of sync, but after the line fell silent.
    device.bcu.bus({0xBC, 0x11, 0x0A}, nowUs + 1000, false);
    device.bcu.powerOn(nowUs + 60000);
    device.run(500);
    assert(device.configured() && device.stats().bcuResets == 2);
}

// The supply fails in the middle of a telegram and the host reads everything in one go:
// here 0x03 cannot be told from data, but the settings must come back all the same.
static void bcuResetBehindTruncatedTelegram()
{
    Device device;
    assert(device.dll.pushTransmitQueue(outgoing()));
    device.bcu.confirms = false;
    device.run(50);
    device.bcu.confirms = true;
    device.bcu.bus({0xBC, 0x11, 0x0A, 0x08, 0x01, 0xE1}, nowUs + 1000, false);
    device.bcu.powerOn(nowUs + 40000);
    assert(!device.bcu.crc);
    assert(device.dll.pushTransmitQueue(outgoing()));
    nowUs += 150000;
    device.run(500);
    assert(device.configured() && !device.dll.getReceiver()._invalid);
    device.bcu.bus(telegram(), nowUs + 1000);
    device.run(100);
    assert(device.received.size() == 1);
    // The confirmation of the first telegram is gone for good. It fails alone and soon;
    // the next one goes out.
    device.run(6000);
    assert((device.results == std::vector<bool>{false, true}));
    assert(device.bcu.resetRequests == 1 && device.stats().txFailed == 1 && device.stats().txFrames == 2);
}

static void endlessGarbage()
{
    Device device;
    for (unsigned i = 0; i < 5200; ++i) device.bcu.arrive(nowUs + i * TP_BYTE, 0x42);
    device.run(4500);
    assert(device.bcu.resetRequests == 1 && device.dll.getReceiver()._invalid);
    device.run(1000);
    assert(device.bcu.resetRequests == 2);
    device.run(3000);
    assert(!device.dll.getReceiver()._invalid && device.configured() && device.stats().bcuResets == 0);
    // Counters outlive the reset, unlike the statistics of the stack.
    assert(device.stats().rxDiscardedBytes > 3000 && device.stats().recoveries >= 1);
}

static void deafBcu()
{
    // Bursts arrive but nothing is ever answered: light recoveries give up.
    Device device;
    device.bcu.answers = false;
    for (unsigned i = 0; i < 3; ++i)
    {
        device.bcu.bus({0x42}, nowUs + 1000, false);
        device.run(300);
    }
    assert(device.bcu.resetRequests == 1);
    device.bcu.bus({0x42}, nowUs + 1000, false);
    device.run(300);
    assert(device.bcu.resetRequests == 2);
}

// K4: the slot opens 15 bit times after the telegram.
static void acknowledgeWhileTransmitting(size_t apdu)
{
    for (unsigned phase = 0; phase < 12; ++phase)
    {
        Device device;
        assert(device.dll.pushTransmitQueue(outgoing(apdu)));
        const uint64_t end = device.bcu.bus(telegram(), nowUs + 1000 + phase * 1700);
        device.run(1000);
        assert(device.received.size() == 1 && device.results == std::vector<bool>{true});
        assert(device.bcu.acknowledges.size() == 1 && device.bcu.acknowledges[0] <= end - UART_BYTE + 1560);
    }
}

static void expiredAcknowledge()
{
    for (const auto &bytes : {telegram(), extendedTelegram(30)})
    {
        // The host was busy, e.g. saving to NVS, until the telegram had ended.
        Device device;
        const uint64_t end = device.bcu.bus(bytes, nowUs + 1000);
        nowUs = end + 1;
        device.run(100);
        assert(device.received == std::vector<std::vector<uint8_t>>{bytes} && device.bcu.acknowledges.empty());

        // Late, but with two octets still to come: worth it.
        device.received.clear();
        nowUs = device.bcu.bus(bytes, nowUs + 1000) - 2 * TP_BYTE + 1;
        device.run(100);
        assert(device.received.size() == 1 && device.bcu.acknowledges.size() == 1);

        // In time.
        device.bcu.bus(bytes, nowUs + 1000);
        device.run(100);
        assert(device.received.size() == 2 && device.bcu.acknowledges.size() == 2);
    }
}

// K3: 500 ms without process() after SAVE, the BCU restarted meanwhile.
static void restartAfterPause()
{
    Device device;
    device.bcu.powerOn(nowUs + 1000);
    device.bcu.bus(telegram({0x00, 0x00}), nowUs + 200000);
    device.bcu.bus(telegram({0x00, 0x81}), nowUs + 300000);
    // A read request is answered from the callback: that telegram must survive the reset.
    device.onReceive = [&]() { if (device.received.size() == 1) assert(device.dll.pushTransmitQueue(outgoing())); };
    nowUs += 6000000;
    const auto before = device.stats().rxFrames;
    device.dll.restart();
    device.run(1000);
    assert(device.received.size() == 2 && device.bcu.resetRequests == 2 && device.configured());
    assert(device.results == std::vector<bool>{true} && device.bcu.telegrams == 1);
    assert(!device.disconnected && device.stats().rxFrames >= before + 2);
}

int main()
{
    for (size_t length = 1; length <= 10; ++length) truncatedOnSilentBus(length);
    badChecksum();
    startsInsideTelegram();
    bcuResetOnSilentLine();
    bcuResetBehindTruncatedTelegram();
    endlessGarbage();
    deafBcu();
    for (size_t apdu : {2, 15, 120}) acknowledgeWhileTransmitting(apdu);
    expiredAcknowledge();
    restartAfterPause();
}

#include "TPUart/DataLinkLayer.h"
#include <algorithm>
#include <cassert>
#include <deque>
#include <vector>

static unsigned long now = 0;
unsigned long millis() { return now++; }
unsigned long micros() { return now * 1000; }

class Uart : public TPUart::Interface::Abstract
{
public:
    std::deque<int> rx;
    std::vector<uint8_t> written;
    bool fail = false;
    bool dataNext = false;
    void flush() override { rx.clear(); }
    void begin(int) override {}
    void end() override {}
    bool available() override { return !rx.empty(); }
    bool availableForWrite() override { return true; }
    bool write(char value) override
    {
        if (fail) return false;
        written.push_back(static_cast<uint8_t>(value));
        if (dataNext) dataNext = false;
        else if ((static_cast<unsigned char>(value) & 0x80) != 0) dataNext = true;
        else if (value == U_RESET_REQ) rx.push_back(U_RESET_IND);
        return true;
    }
    int read() override
    {
        if (rx.empty()) return -1;
        int value = rx.front(); rx.pop_front(); return value;
    }
};

static TPUart::Frame *frame()
{
    char bytes[8] = { (char)0x90, 0x11, 0x01, 0x22, 0x02, 0, 0, 0 };
    char checksum = 0;
    for (unsigned i = 0; i < 7; ++i) checksum ^= bytes[i];
    bytes[7] = ~checksum;
    return new TPUart::Frame(bytes, (unsigned short)sizeof(bytes));
}

static void checkBlockedBeforeTransmit()
{
    Uart uart;
    TPUart::DataLinkLayer dll;
    std::vector<bool> results;
    dll.registerTransmitResult([&](TPUart::Frame &, bool success) { results.push_back(success); });
    dll.begin(TPUart::BCU_TPUART2, &uart);
    dll.process();
    auto &tx = dll.getTransmitter();

    // Bytes that never make a telegram and never stop: the queued GO must still get
    // its result, from the reset that ends the state.
    uart.rx.push_back(0x42);
    dll.process();
    assert(dll.getReceiver()._invalid);
    assert(dll.pushTransmitQueue(frame()));
    const unsigned long start = now;
    while (results.empty())
    {
        assert(now - start < 7000 && tx.queueSize() == 1);
        uart.rx.push_back(0x42);
        dll.process();
    }
    assert(now - start >= 5000);
    assert(results.size() == 1 && !results[0]);
    assert(tx.queueSize() == 0 && !dll.getReceiver()._invalid);

    // Once the line falls silent the frame is sent, with its normal result.
    now += 200; // the reset has been answered
    dll.process();
    uart.rx.push_back(0x42);
    dll.process();
    assert(dll.getReceiver()._invalid);
    assert(dll.pushTransmitQueue(frame()));
    now += 1000;
    dll.process();
    dll.process();
    assert(tx.awaitResponse() && results.size() == 1);
    uart.rx.push_back(0x8b);
    dll.process();
    assert(results.size() == 2 && results[1]);
    dll.end(false);
}

static void checkStalledTransmit()
{
    Uart uart;
    TPUart::DataLinkLayer dll;
    std::vector<bool> results;
    dll.registerTransmitResult([&](TPUart::Frame &, bool success) { results.push_back(success); });
    dll.begin(TPUart::BCU_TPUART2, &uart);
    dll.process();
    auto &tx = dll.getTransmitter();
    assert(dll.pushTransmitQueue(frame()));
    tx.processQueue();
    assert(tx.isTransmitting());
    // The old watchdog covered only TX_AWAIT, not a frame stuck mid-transfer.
    now += 60001;
    tx.processWatchdog();
    tx.processResults();
    assert(results.size() == 1 && !results[0]);
    dll.end(false);
}

static void checkAddressProgramming()
{
    for (const auto type : {TPUart::BCU_NCN5120, TPUart::BCU_TPUART2})
    {
        Uart uart;
        TPUart::DataLinkLayer dll;
        dll.begin(type, &uart);
        dll.process();
        const uint8_t command = type == TPUart::BCU_NCN5120
            ? U_NCN5120_SET_ADDRESS_REQ : U_TPUART2_SET_ADDRESS_REQ;
        for (const uint16_t address : {0x110AU, 0x7FFFU, 0x8000U, 0xFFFAU})
        {
            uart.written.clear();
            dll.setOwnAddress(address);
            std::vector<uint8_t> expected{command,
                static_cast<uint8_t>(address >> 8), static_cast<uint8_t>(address)};
            if (type == TPUart::BCU_NCN5120) expected.push_back(0xFF);
            assert(std::search(uart.written.begin(), uart.written.end(),
                               expected.begin(), expected.end()) != uart.written.end());
        }
        uart.written.clear();
        dll.setOwnAddress(0);
        assert(std::find(uart.written.begin(), uart.written.end(), command) == uart.written.end());
        dll.end(false);
    }
}

int main()
{
    checkAddressProgramming();
    checkBlockedBeforeTransmit();
    checkStalledTransmit();
    Uart uart;
    TPUart::DataLinkLayer dll;
    std::vector<bool> results;
    dll.registerTransmitResult([&](TPUart::Frame &f, bool success) {
        assert(f.isValid()); // Driver retains ownership until callback returns.
        results.push_back(success);
    });
    dll.begin(TPUart::BCU_TPUART2, &uart);
    dll.process();
    auto &tx = dll.getTransmitter();

    assert(dll.pushTransmitQueue(frame()));
    dll.process();
    assert(tx.awaitResponse());
    uart.rx.push_back(0x8b); // Positive L_DATA_CON, without RX echo.
    dll.process();
    assert(results == std::vector<bool>{true});
    uart.rx.push_back(0x8b); // Duplicate cannot complete a frame twice.
    dll.process();
    assert(results.size() == 1);

    assert(dll.pushTransmitQueue(frame()));
    dll.process();
    uart.rx.push_back(0x0b);
    dll.process();
    assert(results.size() == 2 && !results.back());

    assert(dll.pushTransmitQueue(frame()));
    dll.process();
    assert(dll.pushTransmitQueue(frame()));
    dll.reset();
    assert(results.size() == 2); // Reset does not invoke application under locks.
    dll.process();
    assert(results.size() == 4 && !results[2] && !results[3]);

    assert(dll.pushTransmitQueue(frame()));
    dll.process();
    now += 60001;
    dll.process();
    assert(results.size() == 5 && !results.back());

    tx.setQueueSize(1);
    assert(dll.pushTransmitQueue(frame()));
    auto *rejected = frame();
    assert(!dll.pushTransmitQueue(rejected));
    delete rejected; // Rejection leaves ownership with caller.
    tx.reset();
    rejected = frame();
    assert(!dll.pushTransmitQueue(rejected)); // Pending results count towards bound.
    delete rejected;
    dll.process();
    assert(results.size() == 6);

    assert(dll.pushTransmitQueue(frame()));
    uart.fail = true;
    dll.process();
    assert(results.size() == 7 && !results.back());
    uart.fail = false;
    dll.end(false);
    assert(results.size() == 7);
}

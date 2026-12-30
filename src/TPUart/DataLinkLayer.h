#pragma once
#if defined(ESP_PLATFORM) && !defined(ARDUINO)
#include "openknx_espidf_compat.h"
#else
#include <Arduino.h>
#endif
#include <deque>
#include <cstdint>
#include <functional>
#include <vector>

#include "TPUart/Frame.h"
#include "TPUart/Interface/Abstract.h"
#include "TPUart/Receiver.h"
#include "TPUart/RingBuffer.h"
#include "TPUart/SearchBuffer.h"
#include "TPUart/Statistics.h"
#include "TPUart/SystemState.h"
#include "TPUart/Transmitter.h"
#include "TPUart/Types.h"

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#endif

#ifndef TPUART_MAX_PROCESS_TIME_PER_LOOP
#define TPUART_MAX_PROCESS_TIME_PER_LOOP 30
#endif

#ifndef TPUART_MAX_RXQUEUE_TIME_PER_LOOP
#define TPUART_MAX_RXQUEUE_TIME_PER_LOOP 20
#endif

namespace TPUart
{
    class DataLinkLayer
    {
        friend class Receiver;
        friend class Transmitter;

      private:
        bool _initialized = false;
        char _repetitions = 0b00110011; // 0-3 Nack (Default 3) // 5-7 Busy (Default 3)
        uint16_t _ownAddress = 0;
        volatile bool _uReset = false;
        bool _resetRequested = false;  // the next U_RESET_IND answers the host
        unsigned long _resetRequestedAt = 0;
        bool _reconfigure = false;     // the receiver recovered: U_RESET_IND may have been lost
        uint8_t _unansweredRecoveries = 0;
        bool _invalidSeen = false;
        unsigned long _invalidSince = 0;
        unsigned int _baudrate = 19200;
        volatile char _uState = 0;
        volatile bool _modeAutoAcknowlage = false;
        volatile bool _modeExtendedCRC = false;

        unsigned long _busyMode = 0;
        unsigned long _requestStateTimer = 0;
        unsigned long _lastTryInitialize = 0;
        unsigned long _lastDiscardedMessage = 0;
        unsigned long _lastDiscardedBytes = 0;
        volatile size_t _rxFrameBufferEntries = 0;
        volatile BcuType _bcuType;
        volatile BcuState _bcuState = BCU_UNINITIALIZED;

        // Overflow
        volatile bool _rxSearchBufferOverflow = false;
        volatile bool _rxFrameBufferOverflow = false;
        volatile bool _rxInterfaceOverflow = false;
        volatile unsigned long _rxShowOverflowTime = 0;
        
        Interface::Abstract *_interface = nullptr;
        

#if defined(ARDUINO_ARCH_RP2040)
        mutex_t _rxLock;
        mutex_t _txLock;
        mutex_t _test;
#elif defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
        SemaphoreHandle_t _rxLock;
        SemaphoreHandle_t _txLock;
#endif

        Transmitter _transmitter;
        Receiver _receiver;
        RingBuffer _rxFrameBuffer;
        RepetitionFilter _repetitionFilter;
        Statistics _statistics;
        SystemState _systemState;

        std::vector<std::function<void(Frame &)>> _callbacksReceivedFrame;
        std::function<void(Frame &, bool)> _callbackTransmitResult;
        std::function<AcknowledgeType(unsigned short, bool)> _callbackCheckAcknowledge;
        std::function<void(const char *, bool error)> _callbackMessage;

        void connected(bool connected);
        void pushRxFrameBuffer(Frame &frame);
        // void processIncompleteFrame();
        // void processWaitForAcknTimer();
        void processRxFrameBuffer();
        AcknowledgeType checkAcknowledge(unsigned short destination, bool isGroupAddress);
        bool rxLock(bool blocking = false);
        bool txLock(bool blocking = false);
        void rxUnlock();
        void txUnlock();
        void showOverflowError();
        void showStateError();
        void showDiscardedError();
        void showSystemState();
        void processRequestState();

        void tryInitialize();
        bool tryInitialize(unsigned int baudrate);

        void exitBusyModeTimer();
        void setBCUState(BcuState state, int baudrate = 0);

        void receivedConfiguration(char config);
        void receivedState(char state);
        void receivedReset();
        void processWatchdog();
        void receiverRecovered();
        void processReconfigure();
        void resetBcu(bool keepReceived);
        bool awaitsReset() const;

      public:
        DataLinkLayer();

        void begin(BcuType bcuType, Interface::Abstract *Interface);
        void end(bool deleteUart = true);
        void reset();
        // After a pause without process(), e.g. a bus power loss: like reset(), but the
        // telegrams received meanwhile are still delivered by the next process().
        void restart();
        void process();

        void registerMessage(std::function<void(const char *, bool)> callback);
        void registerReceivedFrame(std::function<void(Frame &)> callback);
        // Exactly one result per accepted frame. The frame is borrowed until return.
        void registerTransmitResult(std::function<void(Frame &, bool)> callback);
        void registerCheckAcknowledge(std::function<AcknowledgeType(unsigned short, bool)> callback);

        bool processReceviedByte();
        void processTransmitByte();

        void setRepetitions(uint8_t nack, uint8_t busy);
        void requestState();
        void applyConfiguration();
        void handleReset();
        void printMessage(const char *message, ...);
        void printError(const char *message, ...);
        bool pushTransmitQueue(Frame *frame);

        Statistics &getStatistics();
        SystemState &getSystemState();
        Receiver &getReceiver();
        Transmitter &getTransmitter();

        bool powerControl(bool state);
        bool stopMode(bool state);
        bool busyMode(bool state);
        void setOwnAddress(uint16_t address);
        bool startMonitoring();
        BcuState getBcuState();
        const char *getBcuStateInfo();
        bool isMonitoring() const;
        bool isConnected() const;

        volatile unsigned int _statsDurationMax = 0;
        volatile unsigned int _statsDurationMin = 0;
        volatile unsigned int _statsDuration = 0;
        volatile unsigned int _statsDurationCount = 0;
    };

} // namespace TPUart

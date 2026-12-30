#pragma once
#include "TPUart/Frame.h"
#include "TPUart/RepetitionFilter.h"
#include "TPUart/RingBuffer.h"
#include "TPUart/SearchBuffer.h"
#include "TPUart/Types.h"
#if defined(ESP_PLATFORM) && !defined(ARDUINO)
#include "openknx_espidf_compat.h"
#else
#include <Arduino.h>
#endif

namespace TPUart
{
    class DataLinkLayer;

    class Receiver
    {
        // bool _frame = false;

        friend class DataLinkLayer;
        friend class Transmitter;

        DataLinkLayer &_dll;
        SearchBuffer _searchBuffer;
        RingBuffer _discardedBytes;
        volatile unsigned long _lastDiscarded = 0;

        volatile RxState _state = RX_IDLE;
        // volatile bool _uReset = false;
        // volatile char _uState = 0;

        volatile size_t _awaitBytes = 1;
        volatile unsigned long _lastReceivedTime = 0;

        void processSearchBufferFrame();
        void processSearchBufferInvalid(int x);
        void processSearchBufferAcknowledge();
        void processTimeout();
        void processCompleteFrame(bool acknowledge = false);
        void processSearchBufferTimeout();
        void processSilence();
        void markInvalid();
        void markValid();
        bool acknowledgeUseful(Frame &frame);

        bool sufficientlyBytes();
        bool pushSearchBuffer(const char value);
        void processControlBytes();

      public:
        // Byte synchronization is lost: control bytes cannot be told from telegram data.
        volatile bool _invalid = false;
        bool test = false;
        Receiver(DataLinkLayer &dll);

        void process();
        bool processReceviedByte();
        void processSearchBuffer();
        void reset();

        unsigned short getAwaitBytes();
        unsigned short getSearchBufferPosition();
    };
} // namespace TPUart

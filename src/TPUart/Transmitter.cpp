#pragma GCC optimize("O3")
#include "TPUart/Transmitter.h"
#include "TPUart/DataLinkLayer.h"

namespace TPUart
{
    const size_t MAX_QUEUE_SIZE = 50;
    const unsigned long MAX_WAIT_TIME = 60000;

    /**
     * @brief Constructs a new Transmitter object.
     *
     * @param dll Reference to a DataLinkLayer object.
     *
     * This constructor initializes the Transmitter object with the provided
     * DataLinkLayer reference. It also sets the initial values for
     * _cachedAcknowledge, _awaitResponse, and _time to 0.
     */
    Transmitter::Transmitter(DataLinkLayer &dll) : _dll(dll)
    {
        _cachedAcknowledge = 0;
        _state = TX_IDLE;
        _transmitPos = 0;
        _transmitOffset = 0;
        _time = 0;
        _maxQueueSize = MAX_QUEUE_SIZE;
    }

    /**
     * @brief Destructor for the Transmitter class.
     *
     * This destructor is responsible for cleaning up the resources
     * allocated by the Transmitter instance. Specifically, it checks
     * if the _frame pointer is not null and deletes the allocated memory
     * to prevent memory leaks.
     */
    Transmitter::~Transmitter()
    {
        reset();
        // Owning DLL callbacks may already have been destroyed.
        while (_resultHead)
        {
            Frame *frame = _resultHead;
            _resultHead = frame->_txResultNext;
            delete frame;
        }
    }

    /**
     * @brief Finalizes the transmitter by setting the _awaitResponse flag to false.
     *
     * This function is used to indicate that the transmitter should no longer
     * await a response. It is typically called when the transmission process
     * is complete.
     */
    void Transmitter::completeLocked(Frame *frame, bool success)
    {
        if (!frame) return;
        frame->_txResultNext = nullptr;
        frame->_txResultSuccess = success;
        if (_resultTail) _resultTail->_txResultNext = frame;
        else _resultHead = frame;
        _resultTail = frame;
    }

    void Transmitter::finalize(bool success)
    {
        _dll.txLock(true);
        if (_state == TX_AWAIT)
        {
            completeLocked(_frame, success);
            _frame = nullptr;
            _state = TX_IDLE;
        }
        _dll.txUnlock();
    }

    void Transmitter::processResults()
    {
        // Detach before callbacks: a callback may enqueue or reset the transmitter.
        _dll.txLock(true);
        Frame *head = _resultHead;
        _resultHead = _resultTail = nullptr;
        _dll.txUnlock();
        while (head)
        {
            Frame *frame = head;
            head = frame->_txResultNext;
            _dll.txLock(true);
            --_outstanding;
            _dll.txUnlock();
            if (_dll._callbackTransmitResult)
                _dll._callbackTransmitResult(*frame, frame->_txResultSuccess);
            delete frame;
        }
    }

    /**
     * @brief Processes the transmission queue.
     *
     * This function checks several conditions before processing the transmission queue:
     * - If a response is awaited, the function returns immediately.
     * - If the queue is empty, the function returns immediately.
     * - If the receiver is in an invalid state, the function returns immediately.
     *
     * If a frame is currently being processed, it is deleted. The next frame in the queue is then
     * retrieved and the transmission statistics are updated.
     *
     * If the chip type is TPUart2 and the frame size exceeds 64 bytes, the function returns immediately.
     *
     * Finally, the frame is transmitted.
     */
    void Transmitter::processQueue()
    {
        if (_state != TX_IDLE) return;
        if (_dll._receiver._invalid) return;
        _dll.txLock(true);
        if (_state != TX_IDLE || _queue.empty()) { _dll.txUnlock(); return; }
        _transmitPos = 0;
        _transmitOffset = 0;
        _frame = _queue.front();
        _queue.pop();
        _dll._statistics.incrementTxFrames();

        // Fallback if the frame is too big - Filtered on DLL, too
        if (_dll._bcuType == BCU_TPUART2 && _frame->size() > 64)
        {
            completeLocked(_frame, false);
            _frame = nullptr;
            _dll.txUnlock();
            return;
        }

        asm volatile("" ::: "memory");
        resetWatchdogTimer();
        _state = TX_TRANSMIT;
        _dll.txUnlock();
    }

    /**
     * @brief Bounds queued, in-progress and unconfirmed transmissions.
     *
     * A missing local confirmation or a stalled transfer resets the BCU after
     * 60 seconds. A frame held before TX by an invalid receiver gets the same
     * failure callback rather than remaining queued indefinitely.
     */
    void Transmitter::processWatchdog()
    {
        if (_state == TX_IDLE)
        {
            // An invalid RX stream blocks processQueue() before TX starts. The
            // normal TX_AWAIT watchdog cannot fire in that state, so fail the
            // queued frame and reset the BCU after the same bounded interval.
            _dll.txLock(true);
            const bool blocked = _dll._receiver._invalid && !_queue.empty();
            _dll.txUnlock();
            if (!blocked)
            {
                _preTransmitBlocked = false;
                return;
            }
            if (!_preTransmitBlocked)
            {
                _preTransmitBlockedSince = millis();
                _preTransmitBlocked = true;
                return;
            }
            if (millis() - _preTransmitBlockedSince < MAX_WAIT_TIME) return;
            _dll.printError("Watchdog: queued frame blocked before transmit.");
            _dll.reset();
            return;
        }
        _preTransmitBlocked = false;
        if (_state != TX_AWAIT && _state != TX_TRANSMIT) return;
        // _time could be updated in parallel, so it must be temporarily stored
        const unsigned long time = _time;
        if (millis() - time < MAX_WAIT_TIME) return;

        _dll.printError(_state == TX_AWAIT
            ? "Watchdog: Transmitter did not get confirm."
            : "Watchdog: Transmitter did not finish frame.");
        _dll.reset();
    }

    /*
     * Each frame must be initiated with a U_L_DATA_START_REQ and each subsequent byte with another position byte (6 bits).
     * Since the position byte consists of the U_L_DATA_START_REQ + position and we start with 0 anyway, no further
     * distinction is necessary.
     *
     * However, the last byte (checksum) uses the U_L_DATA_END_REQ + position!
     * Additionally, there is another peculiarity with extended frames that can be up to 263 bytes long, where 6 bits are no longer sufficient.
     * Here, a U_L_DATA_OFFSET_REQ + position (3 bits) must be prefixed. Thus, 9 bits are available for the position.
     */

    void Transmitter::processTransmitByte()
    {
        if (_state != TX_TRANSMIT) return;
        // if (!_awaitResponse) return;
        if (!_dll.txLock()) return;
        // Double check
        if (_state != TX_TRANSMIT) { _dll.txUnlock(); return; }

        const unsigned short size = _frame->size();
        // if (_transmitPos >= size)
        // {
        //     _dll.txUnlock();
        //     return;
        // }

        // _dll.printMessage("Transmitting %u of %u", _transmitPos, size);
        const bool last = _transmitPos == (size - 1);
        const unsigned char offset = (_transmitPos >> 6);
        const unsigned char position = (_transmitPos & 0x3F);

        // The BCU keeps the offset until it is changed, so resend it only when it changes.
        bool written = true;
        if (offset != _transmitOffset)
        {
            written = _dll._interface->write(U_L_DATA_OFFSET_REQ | offset);
            _transmitOffset = offset;
        }

        if (last) // Last byte (Checksum) - the transmit
        {
            written = written && _dll._interface->write(U_L_DATA_END_REQ | position);
        }
        else
        {
            written = written && _dll._interface->write(U_L_DATA_START_REQ | position);
        }

        written = written && _dll._interface->write(_frame->data(_transmitPos));
        if (!written)
        {
            _dll.txUnlock();
            // A partially written command cannot safely be continued.
            _dll.reset();
            return;
        }
        if (last)
        {
            resetWatchdogTimer();
            _state = TX_AWAIT;
        }

        _transmitPos++;
        _dll.txUnlock();

        sendCachedAcknowledge();
    }

    /**
     * @brief Adds a frame to the transmission queue.
     *
     * This function attempts to add a frame to the transmission queue. If the queue
     * has reached its maximum size, the frame will not be added and the function
     * will return false.
     *
     * @param frame Pointer to the Frame object to be added to the queue.
     * @return true if the frame was successfully added to the queue, false if the queue is full.
     */
    bool Transmitter::pushQueue(Frame *frame)
    {
        _dll.txLock(true);
        if (!frame || _outstanding >= _maxQueueSize) { _dll.txUnlock(); return false; }
        _queue.push(frame);
        ++_outstanding;
        _dll.txUnlock();
        return true;
    }

    /**
     * @brief Checks if the transmitter is awaiting a response.
     *
     * This function returns the status of the transmitter's response waiting state.
     *
     * @return true if the transmitter is awaiting a response, false otherwise.
     */
    bool Transmitter::awaitResponse()
    {
        return _state == TX_AWAIT;
    }

    /**
     * @brief Returns the current size of the queue.
     *
     * This function retrieves the number of elements currently stored in the queue.
     *
     * @return size_t The number of elements in the queue.
     */
    size_t Transmitter::queueSize()
    {
        return _queue.size();
    }

    /**
     * @brief Resets the Transmitter by clearing the message queue and resetting the state.
     *
     * This function performs the following actions:
     * - Empties the message queue and deletes each message.
     * - Resets the _awaitResponse flag to false.
     * - Ensures memory barriers are respected using inline assembly.
     * - Deletes the current frame if it exists.
     */
    void Transmitter::reset()
    {
        _dll.txLock(true);
        while (!_queue.empty())
        {
            completeLocked(_queue.front(), false);
            _queue.pop();
        }

        if (_frame != nullptr)
        {
            completeLocked(_frame, false);
            _frame = nullptr;
            _transmitPos = 0;
            _transmitOffset = 0;
        }

        _state = TX_IDLE;
        _preTransmitBlocked = false;
        resetWatchdogTimer();
        _dll.txUnlock();
    }

    /**
     * @brief Sends an acknowledge message.
     *
     * This function sends an acknowledge message of the specified type. If the
     * transmitter lock is acquired successfully, the acknowledge message is sent
     * immediately. Otherwise, the acknowledge message is cached for later
     * transmission.
     *
     * @param acknowledge The type of acknowledge message to send.
     */
    void Transmitter::sendAcknowledge(AcknowledgeType acknowledge)
    {
        if (_dll.txLock())
        {
            _dll._interface->write(U_ACK_REQ | acknowledge);
            _dll.txUnlock();
        }
        else
        {
            _cachedAcknowledge = U_ACK_REQ | acknowledge;
        }
    }

    void Transmitter::sendCachedAcknowledge()
    {
        if (!_cachedAcknowledge) return;

        if (_dll.txLock())
        {
            _dll._interface->write(_cachedAcknowledge);
            _cachedAcknowledge = 0;
            _dll.txUnlock();
        }
    }

    /**
     * @brief Sets the maximum size of the queue.
     *
     * This function sets the maximum number of elements that the queue can hold.
     *
     * @param size The maximum number of elements for the queue.
     */
    void Transmitter::setQueueSize(unsigned long size)
    {
        _maxQueueSize = size;
    }

    Frame *Transmitter::currentFrame()
    {
        return _frame;
    }

    bool Transmitter::isTransmitting()
    {
        return _state == TX_TRANSMIT;
    }

    void Transmitter::resetWatchdogTimer()
    {
        _time = millis();
    }

} // namespace TPUart

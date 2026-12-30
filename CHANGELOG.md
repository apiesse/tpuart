# Changes

## Unreleased

* Fix: A truncated telegram, a wrong checksum or stray bytes on an otherwise silent bus left the receiver out of sync for good: the state requests were answered but never read, and with an empty transmit queue nothing ever reset the link. After 10 ms of proven silence (the host itself has polled an empty interface; telegram bytes are 1.4 ms apart) the leftovers are discarded and reception resumes. While bytes keep coming, nothing is read as a control byte, as before.
* Fix: A `U_RESET_IND` glued to a truncated telegram cannot be told from data (0x03) and is not guessed. Every resynchronization instead writes the volatile configuration again (CRC mode, address, repetitions...) and requests the state; the transmit queue is kept.
* Change: Second instance is the full reset, which fails the transmit queue: after 5 s out of sync, also with an empty queue (it was 60 s, and only with a queued telegram), or after 3 resynchronizations without an answer.
* Fix: A telegram whose confirmation was lost with the discarded bytes fails alone after 5 s. The others stay queued.
* Fix (ESP-IDF): Any event other than `UART_DATA` counted as an overflow. Only `UART_FIFO_OVF` and `UART_BUFFER_FULL` do. A full event queue is no longer taken for an overflow when the UART ISR runs from IRAM and the ring buffer never filled up; without that proof it still is.
* Fix: Reception is served while a telegram is being written, so a long one no longer costs the acknowledge of telegrams that arrive meanwhile. At most about one octet is written ahead of the line, which lets the acknowledge out in time.
* Fix: An acknowledge that can no longer reach the bus is not sent: the slot opens 15 bit times (1.56 ms) after the telegram and two UART characters need 1.15 ms, so it must leave before the checksum octet has been received. A late one may hit the next telegram.
* Add: `restart()` resets and reprograms the BCU after a pause in which `process()` was not called; telegrams already received are delivered first.
* Add: `Statistics::lifetime()`, counters that no reset clears.

## 1.1: 2026-07-30

* Change: Send `U_L_DataOffset` only when the offset actually changes instead of before every byte. The BCU keeps the offset internally until it is changed, so of ~199 offset bytes in a 263-octet frame only ~4 actually change it. Frames of 64 octets or less are unaffected (offset is always 0 there). (@erkanc)
* Fix: Extended frames with a LEN octet > 127 were unreceivable. `apduSize()`/`metadataSize()` returned signed `char`, so on signed-char targets (ESP32) the value sign-extended negative and wrapped the arithmetic in `size()`. (@erkanc)
* Fix: `processRxFrameBuffer()` sized a stack array from an untrusted length header; a `bufferSize < 3` underflow wrapped it to ~65533. The length is now checked against the search buffer size, and a mismatch is logged and resets the BCU instead of being papered over. (@erkanc)
* Fix: `Transmitter::_state` is now `volatile` — written by `finalize()` on the RX path, read by the main-loop TX path, matching `Receiver::_state`. (@erkanc)
* Fix: `reset()` did not re-arm `_lastReceivedTime`, so a reset on a bus that had been idle for more than 5 s made the very next `process()` report a spurious disconnect.
* Fix: On `U_RESET_IND` the transmitter kept its position and would have continued mid-frame, putting the tail of a telegram on the wire as if it were a whole one. The transmitter is now reset fully (queue, in-flight frame, offset).

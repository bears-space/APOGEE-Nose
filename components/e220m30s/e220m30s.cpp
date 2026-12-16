#include "e220m30s.h"

#include <RadioLib.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <span>

#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"

namespace {

static const char* TAG = "Narrowband";

#if !defined(CONFIG_NB_RADIO_MODE_ROCKET) && \
    !defined(CONFIG_NB_RADIO_MODE_GROUND)
#error "NB_RADIO_MODE is not set. Select rocket or ground mode in menuconfig."
#endif

constexpr int SCLK_PIN = CONFIG_NB_RADIO_SCLK_GPIO;
constexpr int MISO_PIN = CONFIG_NB_RADIO_MISO_GPIO;
constexpr int MOSI_PIN = CONFIG_NB_RADIO_MOSI_GPIO;
constexpr int NSS_PIN = CONFIG_NB_RADIO_NSS_GPIO;
constexpr int DIO1_PIN = CONFIG_NB_RADIO_DIO1_GPIO;
constexpr int NRST_PIN = CONFIG_NB_RADIO_NRST_GPIO;
constexpr int BUSY_PIN = CONFIG_NB_RADIO_BUSY_GPIO;
constexpr int RXEN_PIN = CONFIG_NB_RADIO_RXEN_GPIO;

constexpr bool valid_radio_pins() {
    uint64_t used = 0;
    for (int pin : {SCLK_PIN, MOSI_PIN, NSS_PIN, NRST_PIN, RXEN_PIN}) {
        if (pin == -1) continue;  // Optional RXEN.
        if (!GPIO_IS_VALID_OUTPUT_GPIO(pin) || (used & (1ULL << pin))) {
            return false;
        }
        used |= 1ULL << pin;
    }
    for (int pin : {MISO_PIN, DIO1_PIN, BUSY_PIN}) {
        if (!GPIO_IS_VALID_GPIO(pin) || (used & (1ULL << pin))) {
            return false;
        }
        used |= 1ULL << pin;
    }
    return true;
}

static_assert(valid_radio_pins(),
              "Select distinct, valid input and output pins in Radio GPIOs");

template <typename RadioType>
class NarrowbandRadio {
   private:
    EspHal hal;
    Module module;
    LLCC68 radio;
    bool last_packet_valid = false;

    TaskHandle_t rxtxTaskHandle;
    // index of the task notification used by the radio ISR callback
    static constexpr UBaseType_t rxtxTaskNotifyIndex = 0;

    void handle_receive(QueueHandle_t rxQueue);
    static void IRAM_ATTR radio_isr(void);
    static void rxtx_task_trampoline(void* param);

   protected:
    // radio settings; must match what beginFSK is configured with in init()
    static constexpr float frequency_mhz = 434.0f;
    static constexpr uint32_t bitrate_bps = 2400;  // 2.4 kbps
    static constexpr float frequency_deviation_khz = 2.4f;
    static constexpr float rx_bandwidth_khz = 11.7f;
    static constexpr int8_t tx_power_dbm = 22;
    static constexpr uint16_t preamble_length_bits = 32;

    // max payload of a single FSK packet is 255 bytes; one byte is used as the
    // per-message length prefix, so a single message is limited to 254 bytes
    static constexpr size_t max_payload_size =
        RADIOLIB_SX126X_MAX_PACKET_LENGTH;
    static constexpr size_t max_message_length = max_payload_size - 1;

    static constexpr uint32_t tx_timeout_ms = 500;  // margin over airtime

    // At 2.4 kbps, preamble + sync take ~20 ms and a full packet ~880 ms.
    // Both extensions are measured from the original command deadline.
    static constexpr uint16_t listen_window_ms = 1200;
    static constexpr uint16_t sync_grace_ms = 40;
    static constexpr uint16_t packet_grace_ms = 1000;

    QueueHandle_t commandQueue;
    QueueHandle_t sensorDataQueue;

    void transmit_queued(QueueHandle_t queue);
    enum class ListenMode { CommandWindow, UntilValidPacket };
    bool listen(QueueHandle_t rxQueue, ListenMode mode);

   private:
    // A failed start must not let the next batch overwrite the packed bytes.
    std::array<uint8_t, max_payload_size> tx_buffer;
    size_t pending_bytes = 0;

    size_t pack_messages(std::span<uint8_t> buffer, QueueHandle_t queue);
    bool unpack_messages(std::span<const uint8_t> buffer, QueueHandle_t queue);
    uint32_t wait_for_tx(TickType_t timeout);
    bool wait_for_rx_done(TickType_t start, ListenMode mode);

   public:
    NarrowbandRadio();
    void init(QueueHandle_t commandQueue, QueueHandle_t sensorDataQueue);
};

#ifdef CONFIG_NB_RADIO_MODE_ROCKET

class RocketRadio : public NarrowbandRadio<RocketRadio> {
   public:
    void rxtx_task() {
        ESP_LOGI(TAG, "Rocket rxtx task started");
        while (true) {
            transmit_queued(sensorDataQueue);
            listen(commandQueue, ListenMode::CommandWindow);
        }
    }
};

RocketRadio nb_radio;

#endif  // CONFIG_NB_RADIO_MODE_ROCKET

#ifdef CONFIG_NB_RADIO_MODE_GROUND

class GroundRadio : public NarrowbandRadio<GroundRadio> {
   public:
    void rxtx_task() {
        ESP_LOGI(TAG, "Ground rxtx task started");
        while (true) {
            // wait for a rocket transmission; received messages land in
            // sensorDataQueue
            if (!listen(sensorDataQueue, ListenMode::UntilValidPacket)) {
                vTaskDelay(pdMS_TO_TICKS(100));  // back off on radio errors
                continue;
            }

            transmit_queued(commandQueue);
        }
    }
};

GroundRadio nb_radio;

#endif  // CONFIG_NB_RADIO_MODE_GROUND

// CLASS IMPLEMENTATION

template <typename RadioType>
NarrowbandRadio<RadioType>::NarrowbandRadio()
    : hal(SCLK_PIN, MISO_PIN, MOSI_PIN),
      module(&hal, NSS_PIN, DIO1_PIN, NRST_PIN, BUSY_PIN),
      radio(&module),
      rxtxTaskHandle(nullptr),
      commandQueue(nullptr),
      sensorDataQueue(nullptr) {}

template <typename RadioType>
void NarrowbandRadio<RadioType>::init(QueueHandle_t commandQueue,
                                      QueueHandle_t sensorDataQueue) {
    ESP_LOGI(TAG, "[LLCC68] Initializing narrowband radio...");

    this->commandQueue = commandQueue;
    this->sensorDataQueue = sensorDataQueue;

    // 434 MHz, 2.4 kbps FSK, 2.4 kHz deviation, 11.7 kHz receive bandwidth,
    // 22 dBm, 32-bit preamble; beginFSK also configures DIO2 to control the
    // TX/RX RF switch
    int state = radio.beginFSK(frequency_mhz, bitrate_bps / 1000.0f,
                               frequency_deviation_khz, rx_bandwidth_khz,
                               tx_power_dbm, preamble_length_bits, 0, false);
    if (state != RADIOLIB_ERR_NONE) {
        ESP_LOGE(TAG, "beginFSK failed, code %d (fatal)", state);
        abort();
    }

    // highest-power PA configuration for the LLCC68, see datasheet
    state = radio.setPaConfig(0x04, 0x00, 0x07, 0x01);
    if (state != RADIOLIB_ERR_NONE) {
        ESP_LOGE(TAG, "PA config failed, code %d (fatal)", state);
        abort();
    }

    radio.setDio2AsRfSwitch(true);
    if constexpr (RXEN_PIN >= 0) {
        radio.setRfSwitchPins(RXEN_PIN, RADIOLIB_NC);
    }

    // register the DIO1 callback; it must be IRAM-safe and must not touch the
    // radio. RX and TX events share DIO1, so the same handler is used for both
    // (RadioLib attaches the same pin for both callbacks, the second one wins)
    radio.setPacketReceivedAction(radio_isr);
    radio.setPacketSentAction(radio_isr);

    BaseType_t task_created = xTaskCreate(rxtx_task_trampoline, "rxtx", 4096,
                                          this, 1, &rxtxTaskHandle);
    if (task_created != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rxtx task (fatal)");
        abort();
    }

    ESP_LOGI(TAG, "[LLCC68] Initialized successfully");
}

// RadioLib calls this from the GPIO ISR; it only wakes the rxtx task. A
// notification alone is not proof of a radio event: RX and TX share one
// notification index, and notifications may be stale (e.g. a TX_DONE arriving
// after its timeout). Callers must confirm the event by reading the latched
// radio IRQ flags.
template <typename RadioType>
void IRAM_ATTR NarrowbandRadio<RadioType>::radio_isr(void) {
    // a DIO1 edge between callback registration and task creation is possible
    // (the radio is in standby then, so it is not a real RX/TX event); ignore
    // it instead of asserting from ISR context
    if (nb_radio.rxtxTaskHandle == nullptr) {
        return;
    }

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveIndexedFromISR(nb_radio.rxtxTaskHandle,
                                  nb_radio.rxtxTaskNotifyIndex,
                                  &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// Packs whole messages from the queue into the buffer as [length][payload]
// frames. Messages are never split across packets: a message that does not
// fit into the remaining space is left in the queue for the next packet.
// Returns the number of bytes packed. Only the rxtx task consumes the queue
// (the producer only sends), so xQueuePeek + xQueueReceive is safe.
template <typename RadioType>
size_t NarrowbandRadio<RadioType>::pack_messages(std::span<uint8_t> buffer,
                                                 QueueHandle_t queue) {
    size_t offset = 0;

    while (offset < buffer.size()) {
        message_t msg{};
        // peek without removing, so messages that do not fit are not lost
        if (xQueuePeek(queue, &msg, (TickType_t)0) != pdTRUE) {
            break;  // queue empty
        }

        if (msg.length == 0) {
            // drop zero-length messages
            xQueueReceive(queue, &msg, (TickType_t)0);
            free(msg.data);
            continue;
        }

        size_t length = std::min(msg.length, max_message_length);
        if (length != msg.length) {
            ESP_LOGW(TAG, "Message too long (%u bytes), truncating to %u bytes",
                     (unsigned)msg.length, (unsigned)length);
        }

        // 1 byte length prefix + payload must fit into the remaining space
        if (offset + 1 + length > buffer.size()) {
            break;  // leave the message in the queue for the next packet
        }

        xQueueReceive(queue, &msg, (TickType_t)0);
        buffer[offset++] = (uint8_t)length;
        memcpy(buffer.data() + offset, msg.data, length);
        offset += length;
        free(msg.data);
    }

    return offset;
}

// Validate the entire packet before publishing any message. Zero-length
// frames are reserved and cannot make an otherwise empty packet valid.
template <typename RadioType>
bool NarrowbandRadio<RadioType>::unpack_messages(
    std::span<const uint8_t> buffer, QueueHandle_t queue) {
    size_t count = 0;
    for (size_t offset = 0; offset < buffer.size();) {
        const size_t length = buffer[offset++];
        if (length > buffer.size() - offset) {
            ESP_LOGW(TAG, "Truncated frame, dropping packet");
            return false;
        }
        if (length != 0) ++count;
        offset += length;
    }
    if (count == 0) return false;

    // The radio task is the sole writer to the inbound queue, so available
    // space can only increase while we prepare the messages.
    if (count > uxQueueSpacesAvailable(queue)) {
        ESP_LOGW(TAG, "Insufficient receive queue space, dropping packet");
        return false;
    }

    // Allocate all payloads before the first send. On failure, release every
    // allocation whose ownership has not yet passed to the consumer.
    struct StagedMessage {
        message_t msg{};
        ~StagedMessage() { free(msg.data); }
    };
    std::unique_ptr<StagedMessage[]> staged(new (std::nothrow)
                                                StagedMessage[count]);
    if (!staged) {
        ESP_LOGE(TAG, "Out of memory staging received packet");
        return false;
    }
    size_t index = 0;
    for (size_t offset = 0; offset < buffer.size();) {
        const size_t length = buffer[offset++];
        if (length == 0) continue;

        message_t& msg = staged[index++].msg;
        msg.length = length;
        msg.data = static_cast<uint8_t*>(malloc(length));
        if (!msg.data) {
            ESP_LOGE(TAG, "Out of memory for received message");
            return false;
        }
        memcpy(msg.data, buffer.data() + offset, length);
        offset += length;
    }

    for (size_t i = 0; i < count; ++i) {
        message_t& msg = staged[i].msg;
        if (xQueueSend(queue, &msg, 0) != pdTRUE) {
            ESP_LOGE(TAG, "Unexpected receive queue write failure");
            return false;
        }
        msg.data = nullptr;  // The consumer owns this payload now.
    }
    return true;
}

// TX and RX share a notification. Wait through unrelated wakes without
// moving the deadline, and check the latched flags even on the last tick.
template <typename RadioType>
uint32_t NarrowbandRadio<RadioType>::wait_for_tx(TickType_t timeout) {
    const TickType_t start = xTaskGetTickCount();
    TickType_t elapsed = 0;
    do {
        ulTaskNotifyTakeIndexed(rxtxTaskNotifyIndex, pdTRUE, timeout - elapsed);
        const uint32_t irq = radio.getIrqFlags();
        if (irq & (RADIOLIB_SX126X_IRQ_TX_DONE | RADIOLIB_SX126X_IRQ_TIMEOUT)) {
            return irq;
        }
        elapsed = xTaskGetTickCount() - start;
    } while (elapsed < timeout);
    return 0;
}

template <typename RadioType>
void NarrowbandRadio<RadioType>::transmit_queued(QueueHandle_t queue) {
    if (pending_bytes == 0) {
        pending_bytes = pack_messages(tx_buffer, queue);
        if (pending_bytes == 0) return;
    }

    // Clear old notifications before starting. A later stale wake is harmless.
    ulTaskNotifyTakeIndexed(rxtxTaskNotifyIndex, pdTRUE, 0);
    int state = radio.startTransmit(tx_buffer.data(), pending_bytes);
    if (state != RADIOLIB_ERR_NONE) {
        ESP_LOGW(TAG, "TX start failed (%d), retaining batch for next slot",
                 state);
        return;
    }

    const uint32_t airtime_ms = ((pending_bytes + 10) * 8 * 1000) / bitrate_bps;
    const uint32_t irq = wait_for_tx(pdMS_TO_TICKS(tx_timeout_ms + airtime_ms));
    if (irq & RADIOLIB_SX126X_IRQ_TX_DONE) {
        ESP_LOGI(TAG, "Transmitted %u bytes", (unsigned)pending_bytes);
        pending_bytes = 0;
    } else if (irq & RADIOLIB_SX126X_IRQ_TIMEOUT) {
        ESP_LOGW(TAG,
                 "Radio reported TX timeout, retaining batch for next slot");
    } else {
        // The radio may have sent the packet. Without a sequence number or
        // acknowledgement, retrying could deliver a command twice.
        ESP_LOGE(TAG, "TX completion unknown for %u bytes, no automatic replay",
                 (unsigned)pending_bytes);
        pending_bytes = 0;
    }

    state = radio.finishTransmit();
    if (state != RADIOLIB_ERR_NONE) {
        ESP_LOGW(TAG, "finishTransmit failed, code %d", state);
    }
}

// Keep the same single-shot RX armed across stale notifications and idle
// polls. Calling startReceive() again puts the chip in standby first.
template <typename RadioType>
bool NarrowbandRadio<RadioType>::wait_for_rx_done(TickType_t start,
                                                  ListenMode mode) {
    constexpr TickType_t window = pdMS_TO_TICKS(listen_window_ms);
    const bool bounded = mode == ListenMode::CommandWindow;
    TickType_t deadline = window;

    while (true) {
        const TickType_t elapsed = xTaskGetTickCount() - start;
        if (!bounded || elapsed < deadline) {
            // Ground polls for missed interrupts without interrupting RX.
            ulTaskNotifyTakeIndexed(rxtxTaskNotifyIndex, pdTRUE,
                                    bounded ? deadline - elapsed : window);
        }

        // Check the latched IRQ even if the notification timed out.
        const uint32_t irq = radio.getIrqFlags();
        if (irq & RADIOLIB_SX126X_IRQ_RX_DONE) {
            return true;
        }
        if (irq & (RADIOLIB_SX126X_IRQ_TIMEOUT | RADIOLIB_SX126X_IRQ_CRC_ERR |
                   RADIOLIB_SX126X_IRQ_HEADER_ERR)) {
            return false;
        }
        if (!bounded || xTaskGetTickCount() - start < deadline) {
            continue;
        }

        // A preamble alone may be noise. Only a valid sync word earns
        // enough time for a full packet. Neither flag renews its own grace.
        if (irq & RADIOLIB_SX126X_IRQ_SYNC_WORD_VALID) {
            deadline = window + pdMS_TO_TICKS(packet_grace_ms);
        } else if (irq & RADIOLIB_SX126X_IRQ_PREAMBLE_DETECTED) {
            deadline = window + pdMS_TO_TICKS(sync_grace_ms);
        } else {
            return false;
        }
        if (xTaskGetTickCount() - start >= deadline) {
            return false;
        }
    }
}

template <typename RadioType>
bool NarrowbandRadio<RadioType>::listen(QueueHandle_t rxQueue,
                                        ListenMode mode) {
    // Latch progress flags for the deadline check, but keep them off DIO1
    // so the rising edge for RX_DONE still wakes the task.
    constexpr uint32_t rx_flags = RADIOLIB_IRQ_RX_DEFAULT_FLAGS |
                                  (1UL << RADIOLIB_IRQ_PREAMBLE_DETECTED) |
                                  (1UL << RADIOLIB_IRQ_SYNC_WORD_VALID);
    const TickType_t start = xTaskGetTickCount();
    bool packet_received = false;

    do {
        // RX_TIMEOUT_NONE is single-shot without a hardware deadline.
        // FreeRTOS owns the window so a late packet can finish in place.
        int state = radio.startReceive(RADIOLIB_SX126X_RX_TIMEOUT_NONE,
                                       rx_flags, RADIOLIB_IRQ_RX_DEFAULT_MASK);
        if (state != RADIOLIB_ERR_NONE) {
            ESP_LOGW(TAG, "Failed to start receiver, code %d", state);
            break;
        }
        if (!wait_for_rx_done(start, mode)) {
            break;
        }

        handle_receive(rxQueue);
        if (last_packet_valid) {
            packet_received = true;
            if (mode == ListenMode::UntilValidPacket) {
                break;
            }
        }
        // Never start a second packet during the grace period.
    } while (mode == ListenMode::UntilValidPacket ||
             xTaskGetTickCount() - start < pdMS_TO_TICKS(listen_window_ms));

    // return to standby so the next operation starts from a known state
    int state = radio.finishReceive();
    if (state != RADIOLIB_ERR_NONE) {
        ESP_LOGW(TAG, "Failed to finish receive, code %d", state);
    }
    return packet_received;
}

template <typename RadioType>
void NarrowbandRadio<RadioType>::handle_receive(QueueHandle_t rxQueue) {
    last_packet_valid = false;

    size_t len = radio.getPacketLength();
    if (len == 0) {
        ESP_LOGD(TAG, "RX_DONE without payload, ignoring");
        return;
    }

    uint8_t* buf = (uint8_t*)malloc(len);
    if (buf == nullptr) {
        ESP_LOGE(TAG, "Out of memory for %u-byte receive buffer",
                 (unsigned)len);
        return;
    }

    int state = radio.readData(buf, len);
    if (state == RADIOLIB_ERR_CRC_MISMATCH) {
        ESP_LOGW(TAG, "Dropping %u-byte packet with CRC mismatch",
                 (unsigned)len);
    } else if (state != RADIOLIB_ERR_NONE) {
        ESP_LOGW(TAG, "Failed to read received packet, code %d", state);
    } else {
        ESP_LOGI(TAG, "Received %u-byte packet", (unsigned)len);
        last_packet_valid =
            unpack_messages(std::span<const uint8_t>(buf, len), rxQueue);
    }

    free(buf);
}

template <typename RadioType>
void NarrowbandRadio<RadioType>::rxtx_task_trampoline(void* param) {
    static_cast<RadioType*>(param)->rxtx_task();
}
}  // namespace

// C COMPATIBILITY WRAPPERS

extern "C" {
void init_narrowband(QueueHandle_t commandQueue,
                     QueueHandle_t sensorDataQueue) {
    nb_radio.init(commandQueue, sensorDataQueue);
}
}

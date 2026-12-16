#pragma once
#ifdef __cplusplus
extern "C" {
#endif

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <stddef.h>
#include <stdint.h>

typedef struct message_t {
    uint8_t* data;  // owned by the receiver once sent/queued; free with free()
    size_t length;  // max 254 bytes (LLCC68 packet payload is 255 bytes, one
                    // byte is the length prefix); longer messages are truncated
} message_t;

/*
 * Initializes the narrowband communication module and starts the rxtx task,
 * which continuously transmits messages and listens for incoming packets.
 * The node role (rocket or ground) is selected in menuconfig (NB_RADIO_MODE):
 * - Rocket: sensorDataQueue holds data to transmit; received commands are
 *   delivered to commandQueue.
 * - Ground: commandQueue holds commands to transmit; received sensor data is
 *   delivered to sensorDataQueue.
 * Use separate queues of message_t. The radio must be the only producer on
 * the inbound queue and the only consumer on the outbound queue. The app
 * must free received payloads and keep ownership if an outbound send fails.
 * A failed TX start is retried in the next transmit slot. If completion is
 * unknown after starting, the batch is logged and not replayed automatically.
 * @param commandQueue FreeRTOS queue for commands
 * @param sensorDataQueue FreeRTOS queue for telemetry
 */
void init_narrowband(QueueHandle_t commandQueue, QueueHandle_t sensorDataQueue);

#ifdef __cplusplus
}
#endif

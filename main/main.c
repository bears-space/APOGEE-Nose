#include <stdlib.h>
#include <string.h>

#include "e220m30s.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "vigilant.h"

// The example only logs received messages. It never executes commands.
static void radio_consumer_task(void* arg) {
    QueueHandle_t incoming = arg;
#ifdef CONFIG_NB_RADIO_MODE_GROUND
    const char* tag = "telemetry";
#else
    const char* tag = "command";
#endif
    message_t msg;

    while (true) {
        if (xQueueReceive(incoming, &msg, portMAX_DELAY) == pdTRUE) {
            ESP_LOG_BUFFER_HEXDUMP(tag, msg.data, msg.length, ESP_LOG_INFO);
            free(msg.data);
        }
    }
}

void app_main(void) {
    VigilantConfig VgConfig = {.unique_component_name = "Vigilant ESP Test",
                               .network_mode = NW_MODE_APSTA};
    ESP_ERROR_CHECK(vigilant_init(VgConfig));

    QueueHandle_t commandQueue = xQueueCreate(10, sizeof(message_t));
    QueueHandle_t sensorDataQueue = xQueueCreate(10, sizeof(message_t));
    if (!commandQueue || !sensorDataQueue) {
        ESP_LOGE("app_main", "Failed to create narrowband queues");
        abort();
    }

#ifdef CONFIG_NB_RADIO_MODE_GROUND
    QueueHandle_t incoming = sensorDataQueue;
#else
    QueueHandle_t incoming = commandQueue;
#endif
    if (xTaskCreate(radio_consumer_task, "radio_rx", 4096, incoming, 1, NULL) !=
        pdPASS) {
        ESP_LOGE("app_main", "Failed to create radio consumer");
        abort();
    }

    init_narrowband(commandQueue, sensorDataQueue);

#ifdef CONFIG_NB_RADIO_MODE_ROCKET
    const char* txt = "Hello from the rocket! ";
    size_t txt_len = strlen(txt);  // excludes terminating NUL
    while (true) {
        uint8_t* buf = (uint8_t*)malloc(txt_len);
        if (buf != NULL) {
            memcpy(buf, txt, txt_len);
            message_t msg = {.data = buf, .length = txt_len};
            if (xQueueSend(sensorDataQueue, &msg, portMAX_DELAY) != pdTRUE) {
                free(buf);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
#endif
}

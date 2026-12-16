#include <stdlib.h>
#include <string.h>

#include "e220m30s.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "vigilant.h"

#ifdef CONFIG_NB_RADIO_MODE_GROUND
static void ground_telemetry_task(void* arg) {
    QueueHandle_t sensorDataQueue = arg;
    message_t msg;

    while (true) {
        if (xQueueReceive(sensorDataQueue, &msg, portMAX_DELAY) == pdTRUE) {
            ESP_LOG_BUFFER_HEXDUMP("telemetry", msg.data, msg.length,
                                   ESP_LOG_INFO);
            free(msg.data);
        }
    }
}
#endif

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
    if (xTaskCreate(ground_telemetry_task, "telemetry", 4096, sensorDataQueue,
                    1, NULL) != pdPASS) {
        ESP_LOGE("app_main", "Failed to create telemetry consumer");
        abort();
    }
#endif

    init_narrowband(commandQueue, sensorDataQueue);

#ifdef CONFIG_NB_RADIO_MODE_ROCKET
    const char* txt = "Hello from the rocket! ";
    size_t txt_len = strlen(txt);  // excludes terminating NUL
    while (true) {
        uint8_t* buf = (uint8_t*)malloc(txt_len);
        if (buf == NULL) {
            // allocation failed; skip enqueue
            continue;
        }
        memcpy(buf, txt, txt_len);
        message_t msg = {.data = buf, .length = txt_len};
        xQueueSend(sensorDataQueue, &msg, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
#endif
}

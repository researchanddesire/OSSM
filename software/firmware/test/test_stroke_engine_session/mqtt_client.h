#pragma once

// Stands in for the SDK's MQTT client: this OSSM has no connection.
using esp_mqtt_client_handle_t = void *;
inline int esp_mqtt_client_publish(esp_mqtt_client_handle_t, const char *, const char *, int, int,
                                   int) {
    return -1;
}

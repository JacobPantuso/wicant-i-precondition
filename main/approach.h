#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Experimental branch only. No standing unlock permission is stored.
void approach_set_tx_queue(QueueHandle_t *queue);
// Restore mode and departure from NVS. Call once at boot. True when a
// departure was restored: the car was parked and off when it was saved.
bool approach_init(void);
// The link carried a write: it was encrypted, so the phone is really back.
void approach_link_used(void);
void approach_departed(void);
// A "not started" relock: like a departure, but no event until the phone has
// really been away or the link dropped.
void approach_relocked(void);
void approach_reset_session(void);
void approach_disconnected(void);
// Returns true only when a prior departure permits a short reconnect probe.
bool approach_connected(void);
// Raw, timestamped RSSI; this module owns its responsive approach filter.
void approach_sample(int signal, bool parked_off, int64_t now);
// How often autolock reads the phone's RSSI now; gaps and freshness scale with it.
void approach_set_sample_period(int64_t us);
bool approach_command(const char *args, char *response, size_t length);

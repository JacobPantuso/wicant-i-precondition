#ifndef __PRECONDITION_H__
#define __PRECONDITION_H__

#include <stdbool.h>
#include <stdint.h>
#include "hsm.h"

void precondition_init(void);
void precondition_can_rx_hook(twai_message_t *to_push, can_bus_t rx_bus);

// While true, the start/stop countdown is not drawn on the cluster (0x4E8,
// 0x4CC): the myIONIQ app is connected and shows it on CarPlay instead, and
// the cluster keeps showing the app's directions. Set every tick from main.c.
void precondition_set_display_suppressed(bool suppressed);

fwd_result_t precondition_fwd_hook(twai_message_t *to_send, can_bus_t fwd_bus);
void precondition_tick(void);

typedef struct {
    int8_t min_c;
    int8_t max_c;
    int64_t updated_at_us;
} precondition_temperature_t;

bool precondition_get_battery_temperature(precondition_temperature_t *out);

typedef struct {
    bool requested;
    bool active;
    bool starting;
} precondition_state_t;

void precondition_toggle_request(void);
bool precondition_get_state(precondition_state_t *out);

// SoC is transmitted in half-percent steps on the 0x2FC frame (Ioniq 5/EV6) and
// the 29-bit 0x0BC2FA02 frame (Ioniq 6).
#define BATTERY_SOC_SCALE 0.5f

typedef struct {
    // raw byte from the frame; percent is raw * BATTERY_SOC_SCALE
    uint8_t raw;
    int64_t updated_at_us;
} precondition_soc_t;

bool precondition_get_battery_soc(precondition_soc_t *out);

// Charging power in kW. 0x30E byte 6 on Ioniq 5/EV6, or the 29-bit
// 0x0C030A04 CCU-hub remap on Ioniq 6.
typedef struct {
    uint8_t kw;
    int64_t updated_at_us;
} precondition_charging_power_t;

bool precondition_get_charging_power(precondition_charging_power_t *out);

// E-GMP model identified from the precondition status frame. The web UI's
// button filter uses it when the vehicle setting is "auto"; an Ioniq 6 also gets
// a longer start timeout and its own popup fallback media type.
typedef enum {
    EGMP_CAR_IONIQ5,
    EGMP_CAR_IONIQ6,
    EGMP_CAR_EV6,
} egmp_car_model_t;

bool precondition_get_car_model(egmp_car_model_t *out);

// Is the car currently in READY? Tracks the power-status edge (0x038, or the
// 29-bit 0x00C03503 on Ioniq 6) the same way the state machine does; false until
// such a frame is seen. The negation is the persistent state behind the
// EV_CAR_NOT_READY event.
bool car_in_ready(void);

// ********************* remote activation *********************
// Another way in, alongside the harness button and precondition_toggle_request():
// a request from another task (today the ELM327 `ATXPC` command arriving over
// BLE). It shares the web UI's queue (latest request wins) and is applied on the
// precondition task, so the state machine stays single-writer.

typedef enum {
    PRECON_REMOTE_TOGGLE = 0,  // exactly what an activation button press does
    PRECON_REMOTE_START,       // start; no-op if a request is already in flight
    PRECON_REMOTE_STOP,        // stop; no-op if nothing is running
} precon_remote_action_t;

// Safe to call from any task.
void precondition_request_remote(precon_remote_action_t action);

// Coarse public view of the state machine's leaf, for remote status queries.
// Deliberately narrower than the internal states: a caller wants to know what
// to show a driver, not which burst phase is in flight.
typedef enum {
    PRECON_STATE_IDLE = 0,
    PRECON_STATE_REQUESTED,  // request owned, no burst in flight yet
    PRECON_STATE_STARTING,   // start burst sent, waiting on the car
    PRECON_STATE_ACTIVE,     // once-mode session running
    PRECON_STATE_MANAGED,    // repeating-mode session handed to the BMU
    PRECON_STATE_STOPPING,
} precon_state_t;

// What the car itself last reported, independent of what we asked for. Stays
// UNKNOWN on platforms where no status frame is ever seen.
typedef enum {
    PRECON_CAR_UNKNOWN = 0,
    PRECON_CAR_IDLE,
    PRECON_CAR_STARTING,
    PRECON_CAR_STARTED,
} precon_car_status_t;

#define PRECON_FLAG_CAR_READY     0x01U
#define PRECON_FLAG_STATUS_FRAME  0x02U
#define PRECON_FLAG_BUTTON_HELD   0x04U
#define PRECON_FLAG_TEMP_VALID    0x08U

typedef struct {
    uint8_t  state;              // precon_state_t
    uint8_t  car_status;         // precon_car_status_t
    uint16_t seconds_remaining;  // until the next start/stop retry; 0 when none
    int8_t   batt_min_c;
    int8_t   batt_max_c;
    uint8_t  flags;              // PRECON_FLAG_*
} precondition_status_t;

// False until the first tick has published a snapshot.
bool precondition_get_status(precondition_status_t *out);

// car_in_ready(), except a power-status frame (0x038, or the 29-bit 0x00C03503
// on Ioniq 6) that used to repeat and has gone quiet for 3 s counts as off: the
// bus can sleep before the "off" frame arrives.
bool car_in_ready_fresh(void);

// Latest power-status decode, published on every frame rather than only on
// READY edges, so a reader can tell a live value from one left behind when the
// bus went quiet.
typedef struct {
    // byte 0's low nibble is 0x06 and byte 1 is 0x8D: the charge cable is
    // connected, charging or not
    bool plugged_in;
    int64_t updated_at_us;
} precondition_power_t;

bool precondition_get_car_power(precondition_power_t *out);

#endif

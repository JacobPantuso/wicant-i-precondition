# wicant-i-precondition (Numen fork)

Firmware for a WiCAN-OBD-C3 on the [Ioniq5_CAN harness](https://github.com/tylerharvey/Ioniq5_CAN)
([build](https://github.com/tylerharvey/Ioniq5_CAN/wiring_harness/) or [buy](https://electroniqbuttons.com))
in a first-generation E-GMP car: 2021-2024 IONIQ 5 and EV6, 2023-2025 IONIQ 6.
It's a fork of [L1Z3/wicant-i-precondition](https://github.com/L1Z3/wicant-i-precondition),
which adds a manual battery preconditioning button to the
[WiCAN firmware](https://github.com/meatpiHQ/wican-fw).

You're on **`firmware/Numen`**.

| Branch | Adds |
|--------|------|
| `main` | upstream wicant-i-precondition, unchanged |
| `feature/ble-remote-trigger` | `ATXPC`: start and stop battery preconditioning over BLE |
| `feature/can-sniffer` | `ATXSN`: stream CAN frames over BLE (builds on the branch above) |
| `feature/cluster-nav` | `ATXNV`/`ATXNT`: turn-by-turn on the cluster and HUD (builds on the branch above) |
| **`firmware/Numen`** | all of the above plus seat, lock and sleep features. **Flash this one for the Numen app.** |

## Install

Download the latest build from
[Releases](https://github.com/JacobPantuso/wicant-i-precondition/releases).
Each release has two files for the WiCAN-OBD-C3 (V300):

| File | Use it for |
|------|------------|
| `numen-wican-<version>.bin` | A Wi-Fi update from the WiCAN's web page. Use this one. |
| `numen-wican-<version>-full.bin` | A USB flash, for a WiCAN that won't boot. |

### Over Wi-Fi (any phone or computer)

1. Power the WiCAN (plugged into the harness with the car on, or USB-C).
2. Join its Wi-Fi network, `WiCAN_xxxxxxxxxxxx`. The default password is `@meatpi#`.
3. Open http://192.168.80.1, go to the firmware update section, and upload
   `numen-wican-<version>.bin`.
4. Wait for it to restart, about a minute.

Once Numen is paired, later updates install from the app:
**Settings › OBD Adapter › Update Adapter**.

### Over USB (Windows, Linux or macOS)

1. Connect the WiCAN by USB-C to a computer with Chrome or Edge.
2. Open the [ESP web flasher](https://espressif.github.io/esptool-js/) and connect at 115200 baud.
3. Flash `numen-wican-<version>-full.bin` at address `0x0`.

A USB flash erases the WiCAN's settings, so set it up again on its web page.

### Building it yourself

You need macOS or Linux, git, and a GitHub SSH key (the ESP-IDF submodule clones over SSH).

```sh
git clone --recursive -b firmware/Numen https://github.com/JacobPantuso/wicant-i-precondition.git
cd wicant-i-precondition
./esp-idf/install.sh esp32c3   # first time only
. ./esp-idf/export.sh          # every new shell
./build.sh v300
```

Upload `build.v300/wican-fw_*.bin` as above, or flash over USB with
`idf.py -B build.v300 -p <port> -b 115200 flash`, where `<port>` is
`/dev/cu.usbmodem*` on macOS or `/dev/ttyACM0` on Linux. The slow baud rate
keeps a flaky cable from stopping the transfer part way.

After a USB flash, run `idf.py -B build.v300 -p <port> monitor` and check the
boot log's heap line: both CAN tasks must say `created: 1` (see *BLE notes*).

Host tests run without ESP-IDF: `make -C test/host`.

## Using it with Numen

1. With the car on, open **Settings › OBD Adapter** in Numen and tap
   **Scan for Harness Adapter**.
2. Pick the WiCAN and accept the iOS pairing prompt.

**Precondition Battery** then shows on the Charge screen. **CarPlay Directions
in Cluster** shows in Settings once the app sees `ATXNV`. The app and this
branch move together, so update both.

If the app says **Pairing Lost**, remove the adapter in the app and in iOS
**Settings › Bluetooth**, then pair again.

## Preconditioning over BLE (`ATXPC`)

Starts and stops preconditioning over the same BLE connection an OBD app
already uses for the WiCAN's ELM327 emulation. An adapter without this firmware
answers `?`.

| Command  | Effect | Reply |
|----------|--------|-------|
| `ATXPC`  | status | `XPC:<state>,<car>,<secs>,<tmin>,<tmax>,<flags>` |
| `ATXPC0` | stop (no-op if idle) | `OK` |
| `ATXPC1` | start (no-op if running) | `OK` |
| `ATXPC2` | toggle, same as the button | `OK` |

- `state`: `0` idle, `1` requested, `2` starting, `3` active, `4` managed by the BMU, `5` stopping
- `car`: the car's own status, `0` unknown, `1` idle, `2` starting, `3` started
- `secs`: countdown to the next start/stop retry, `0` when nothing is pending
- `tmin` / `tmax`: pack temperature extremes in °C, valid when flag bit 3 is set
- `flags`: bit 0 car in READY, bit 1 status frame seen, bit 2 button held, bit 3 pack temperature valid

Commands apply on the next 40 ms CAN tick, and the car takes tens of seconds to
start, so poll the status rather than treating `OK` as done.

BLE is on by default on this branch, because the WiCAN's access point is
unreliable. The AP is still there for a while after power-up.

The status is also pushed unsolicited as a `$XPC:...` line
whenever it changes, and once when a client connects.

## CAN sniffer over BLE (`ATXSN`)

Streams received CAN frames to the BLE client. Receive-only.

| Command | Effect | Reply |
|---------|--------|-------|
| `ATXSN` | status | `XSN:<on>,<npins>,<rx>,<sent>,<dropped>,<suppressed>,<ids>` |
| `ATXSN0` | stop | `OK` |
| `ATXSN1` | start, change-only for every id | `OK` |
| `ATXSN1 63E,4CC,...` | start, and every frame of the listed ids | `OK` |
| `ATXSN1P 63E,4CC,...` | the listed ids only | `OK` |

Frames arrive as `$` lines between ordinary replies, each ending in `\r`:

    $0000 0001A2F3 63E 8 0322FF0000000000   line no., µs timestamp (low 32 bits), id, DLC, data
    $0001 ! 1532 211 0 1321 94              each second: rx, sent, dropped, suppressed, ids

A gap in line numbers means lines were lost. Unlisted ids are sent only when
their payload changes, at most 5 times a second; listed ("pinned") ids always
pass, so multi-frame messages arrive whole. A busy bus still saturates BLE, so
use `ATXSN1P` for multi-frame capture. Up to 16 pinned ids. Sniffing stops when
BLE disconnects.

## Cluster and HUD turn-by-turn (`ATXNV`, `ATXNT`)

Puts a phone app's directions on the instrument cluster and HUD. The firmware
knows no frame layouts: the app sends each frame's bytes and a mask of which to
overwrite, so new layouts are an app update, not a reflash. The layouts live in
Numen's `ClusterNavFeed.swift`.

| Command | Effect | Reply |
|---------|--------|-------|
| `ATXNV` | status | `XNV:<active>,<updates>,<injected>` |
| `ATXNV0` | stop and forget every message | `OK` |
| `ATXNV1<frames>` | rewrite 1–5 frames, each `<id:4><mask:2><d0..d7:16>` hex | `OK` |
| `ATXNT` | status | `XNT:<messages>,<frames>` |
| `ATXNT<id:4><hex>` | set the ISO-TP message for that id and SID, up to 96 bytes | `OK` |

- `ATXNV1` may only rewrite `4CC`, `63E`, `640`, `641`, `4E8`, `4E9` and `4EA`, up to six at a time.
- `ATXNT` may only send `F0`, `F2` and `F4` on `6E7` and `6DF`, and `F1` on `680` and `681`.
- Injection stops 4 s after the last `ATXNV1`, and at once on disconnect, and
  the drawn messages are blanked.
- A preconditioning countdown owns `4E8`/`4CC` while it runs.
- On the single-bus V300 the rewritten frame follows the head unit's, so the
  cluster may flicker between them.

## Also on this branch

| Command | Effect |
|---------|--------|
| `ATXST<abcd>` | set driver, passenger and rear seats: `2` off, `3`–`5` vent, `6`–`8` heat, `F` unchanged |
| `ATXLK1` | lock the doors (there is no unlock) |
| `ATXPS` | read the harness button's car shortcut; `ATXPS<mode>,<button>,<press>` sets it and restarts |
| `ATXVER` | the running build, `XVER:<version>` |
| `ATXOTA` | reboot into update mode for the app: answers `XOTA:<ssid>,<password>`, then one boot with BLE off and the access point up on that one-time password for 5 minutes |

- **Car-off sleep:** pick it on the web page to sleep at low voltage only when the car is off.
- **Pairing:** a dropped connection no longer deletes the bond.
- **No cluster countdown while the app is connected:** the app shows it instead.

## BLE notes

- Keep each BLE write to 65 bytes or fewer. Longer writes are truncated and
  logged. The parser joins writes until `\r`, so send long commands in pieces.
- Commands can be up to 254 characters.
- The ESP32-C3 heap is close to its limit, and a CAN task that can't be created
  fails silently. Every boot logs:

      W app_main: heap before CAN tasks: free 15696, largest 7680, min ever 15604
      W app_main: can_rx_task created: 1, can_tx_task created: 1, heap after: free 8880, largest 7680

  Check it after any change that adds a static buffer or a queue.

---

[WiCAN docs](https://meatpihq.github.io/wican-fw/) ·
[Upstream releases](https://github.com/L1Z3/wicant-i-precondition/releases/) ·
[Project background](https://github.com/tylerharvey/Ioniq5_CAN) ·
[Fluxer server](https://fluxer.gg/w0OpDJjG)

# Hardware notes

## The harness OBD-II socket's pin numbers are mirrored compared to the WiCAN's pin numbers

The harness's OBD-II socket, the one the WiCAN plugs into, is numbered as a mirror image of the WiCAN's own plug, which uses the standard (J1962) numbering. Each row counts from the opposite end: harness pin 1 mates with WiCAN pin 8, and harness pin 9 with WiCAN pin 16.

| Signal | WiCAN plug | Harness socket |
|---|---|---|
| Bus 0 CAN-H (rest of M-CAN) | 6 | 3 |
| Bus 0 CAN-L | 14 | 11 |
| Bus 1 CAN-H (head unit) | 12 | 13 |
| Bus 1 CAN-L | 13 | 12 |

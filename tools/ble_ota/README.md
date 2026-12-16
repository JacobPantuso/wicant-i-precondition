# Firmware update over BLE

`ATXOB` installs firmware over the WiCAN's BLE link, for when its Wi-Fi isn't reachable: with the car on, a head unit running wireless CarPlay or Android Auto keeps the phone on its own Wi-Fi, so the web page's update can't hold a connection.

## Protocol

On the command characteristic (service `FEE0`, characteristic `FEE1`), the one the ELM327 commands use:

| Send | Reply |
|---|---|
| `ATXOB` | `XOB:1`: this firmware supports it |
| `ATXOB<size>` | `XOB:READY`, or `XOB:ERR,SIZE` / `XOB:ERR,BEGIN` |
| `<size>` bytes of the `.bin`, as writes with response | none; `$XOB:ERR,<reason>` if a write fails |
| `ATXOBEND` | `XOB:DONE` (reboots 500 ms later), or `XOB:ERR,IMAGE` / `XOB:ERR,VARIANT` / `XOB:ERR,INCOMPLETE` |

### Fast transfer

`ATXOBF<size>` in place of `ATXOB<size>` answers `XOB:READY,<window>` (16384 on the ESP32-S3 boards, 4096 on the others) and the image may then be written without response, which is several times faster. Firmware without it answers `?`: use `ATXOB<size>`.

- The WiCAN sends `$XOB:<bytes received>` each time its count reaches a multiple of `<window>`, and at the last byte.
- Send up to the next multiple of `<window>` (or the end), then wait for that line. Don't send past it.
- If the count isn't the number of bytes sent, or no line comes, a write was lost: drop the link, reconnect and start again with `ATXOB<size>`.
- The WiCAN asks for a 15 ms connection interval for the transfer and goes back to its usual one afterwards.
- `ATXOBEND` and the errors are the same.

- Writes can be up to 244 bytes (one ATT payload at a 247-byte MTU). Smaller writes work, just more slowly.
- While image bytes are expected, every write on the characteristic goes to flash, so send nothing else until the last byte is written.
- Dropping the link abandons the transfer. The running firmware is untouched until `ATXOBEND` passes.
- The image goes through `esp_ota_*` like the web upload: it is checked before it can boot, and an image for another board variant is refused.

## Desktop client

`ble_ota.py` does the above from a computer:

    pip install bleak
    python3 tools/ble_ota/ble_ota.py wican-fw_v300_<version>.bin

It uses the fast transfer when the firmware has it; `--plain` confirms every write instead.

Pair the computer with the WiCAN first (it asks for the BLE passkey from the web page).

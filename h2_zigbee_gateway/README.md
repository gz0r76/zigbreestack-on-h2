# ESP32-H2 Super Mini Zigbee coordinator starter

This is **source firmware**, not a precompiled `.bin`. It uses the ESP32-H2 radio and runs the Zigbee stack locally; the LILYGO receives newline-delimited JSON over UART.

## Status and limitations

**Prototype, not compiled or hardware-tested.** It targets the ESP-Zigbee-SDK **1.x** API, which differs from the current 2.x SDK. The component constraints are starting points; if the IDF registry cannot resolve them, use a compatible 1.x pair from the Espressif release branch. The code registers an on/off endpoint as a minimal coordinator endpoint, which is not a full-featured gateway endpoint.

- Forms a network on channel 15 and opens joining on formation.
- Receives standard ZCL attribute reports, decodes temperature, humidity and battery percentage.
- Sends JSON lines over UART1 at 115200 baud.
- **Not yet implemented:** sensor source IEEE/short address in JSON, ZDO device discovery, endpoint/cluster interview, binding, configure reporting, join/rejoin policy, pairing command from LILYGO, robust queueing, persistent sensor registry, and vendor-specific quirks.
- Most battery sensors **will not send periodic reports automatically** until binding/configure-reporting is implemented. Some may send initial or unsolicited reports.
- Do not expect a TS0201 to pair and immediately produce reliable data in this prototype.
- Battery percentage attribute 0x0021 is half-percent units. Humidity cluster 0x0405 uses hundredths of percent in the standard; your particular Tuya sensor may violate that and require a quirk.

## Hardware

Check the exact Super Mini pinout before connecting. GPIO5 TX and GPIO4 RX are **provisional**. Avoid boot/strapping pins and pins used by the board's USB, LED or RF circuitry. Wire H2 TX -> LILYGO RX, H2 RX <- LILYGO TX, and GND -> GND. Use **3.3V logic**. Power each board from a suitable regulated source; never feed LTE modem supply from the H2 3.3V rail.

## Build

1. Install a compatible ESP-IDF 5.x environment and Espressif Zigbee 1.x component libraries.
2. Open this folder in an ESP-IDF terminal.
3. Adjust UART pins in `main/main.c` to your board.
4. Run:

```sh
idf.py set-target esp32h2
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Replace the serial port with your actual port. If dependency resolution or compilation fails, capture the **first error**, ESP-IDF version and resolved component versions; do not silently substitute Zigbee 2.x.

## Example UART output

```json
{"event":"boot"}
{"event":"network_formed"}
{"event":"joining_opened"}
{"event":"attribute","cluster":"0402","attribute":"0000","temperature_c":22.50}
```

**Important:** current output lacks the originating sensor ID, so the LILYGO cannot yet route readings from multiple sensors correctly. Treat this as a radio/stack bring-up milestone, not a completed gateway.

## Next engineering milestone

Add ZDO announce handling, IEEE address mapping, active endpoint/simple descriptor discovery, ZCL bind + configure reporting, and a serial command protocol (`permit_join`, `list_devices`, `reset_network`). Then integrate the LILYGO A7670G LTE MQTT client.

## GitHub Actions cloud build

1. Create a GitHub repository and upload **the contents of this directory** to the repository root, including `.github/workflows/build.yml` (the `.github` folder is hidden on some systems).
2. Open **Actions > Build ESP32-H2 Zigbee firmware > Run workflow**.
3. If the build succeeds, download the **esp32h2-zigbee-firmware** artifact from the workflow run.
4. The artifact contains `h2_zigbee_gateway.bin`, `bootloader.bin`, `partition-table.bin`, `flash_args`, and `flasher_args.json`. Use the offsets in the flash arguments when flashing.
5. If the build fails, inspect the first compiler or dependency error in the workflow logs. The starter source has not been validated against the resolved SDK versions, so a successful build is **not guaranteed**.

The build uses the `espressif/esp-idf-ci-action@v1` GitHub Action with ESP-IDF v5.5. Do not flash if the artifact is missing or the workflow failed.

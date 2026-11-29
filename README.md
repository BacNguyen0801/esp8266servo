# ESP Servo Firmware

## Build firmware

PlatformIO builds firmware for all supported boards by default:

```powershell
pio run
```

The output binaries are separate:

- ESP8266 NodeMCU: `.pio/build/nodemcuv2/firmware.bin`
- ESP32 Dev Module: `.pio/build/esp32dev/firmware.bin`
- ESP32-S3 DevKitC-1: `.pio/build/esp32s3/firmware.bin`

To build only one target, use `pio run -e nodemcuv2`,
`pio run -e esp32dev`, or `pio run -e esp32s3`.

To download and flash a firmware automatically:

```bat
flash.bat -COM 4 -chip esp8266
flash.bat -COM 4 -chip esp32
flash.bat -COM 4 -chip esp32s3
```

For a locally built ESP32 image, place `bootloader.bin` and `partitions.bin`
beside `firmware.bin` in `.pio/build/esp32dev`, then use:

```bat
flash.bat -COM 4 -chip esp32 -f .pio\build\esp32dev\firmware.bin
```

For ESP32-S3, use the matching bootloader and partition files from
`.pio\build\esp32s3`:

```bat
flash.bat -COM 4 -chip esp32s3 -f .pio\build\esp32s3\firmware.bin
```

The ESP32 partition table in `partition.csv` reserves two application slots
for OTA updates. The firmware must also implement an OTA update method to
receive and install updates over the network.

## Software version DID

Send the UDS-style ReadDataByIdentifier request `22 F1 81` (or the
length-prefixed frame `03 22 F1 81`) over the serial protocol. The positive response is `62 F1 81` followed by six bytes: three binary
version bytes in major/minor/patch order, then the first three bytes of the
Git commit hash (the first six hexadecimal characters). For example, the
version `1.0.0` with commit hash prefix `A1B2C3` returns
`01 00 00 A1 B2 C3`. The firmware startup log prints the full Git commit ID
as a `+<commit-id>` suffix; builds with uncommitted changes append `-dirty`.
Version metadata is provided by `src/swVersion`.

## Wi-Fi connection

The `SwWifiConn` module manages Wi-Fi connections, while `SwStorage` persists
credentials in LittleFS. On first startup, default credentials are saved to
LittleFS.

## UDS firmware update

The ESP32 updater writes a `.bin` application image to the inactive OTA
partition using the ESP-IDF OTA APIs included with the Arduino ESP32 framework.
The configured OTA slots are `app0` and `app1`; the image must fit in one slot.
`esp_ota_end()` validates the completed image (including its Secure Boot
signature when Secure Boot is enabled), and the verified slot is selected for
the next boot. The Python UI then sends `11 01` and waits for `51 01` before
the ECU reboots.

The Python UI's **Firmware Update** tab performs this sequence:

1. `10 02` programming session.
2. `31 01 FF01` programming dependency check.
3. `31 01 FF00` erase the inactive OTA slot.
4. `34 00 44 00 00 00 00 <image-size-32-bit-big-endian>` request download.
5. `36 <block-counter> <up-to-4096-image-bytes>` transfer blocks.
6. `37` transfer exit.
7. `31 01 FF02` verify the image and select the OTA slot.
8. `11 01` reset the ECU after receiving the `51 01` response.

The download address is currently required to be zero because the OTA API
chooses the inactive application partition. The `74` response advertises a
maximum TransferData request length of 4098 bytes: the UDS SID and block
counter plus up to 4096 firmware bytes. Block counters start at 1 and wrap
after `FF`.

This project carries UDS service messages directly over its existing UART
protocol; it does not implement ISO-TP/CAN. The TransferData message length is
derived from the image size in RequestDownload and the 4096-byte block limit.
SecurityAccess (`27`) is intentionally omitted in this initial development
implementation; do not expose the programming UART to untrusted users or use
this configuration as a production security boundary.

The `SwMotor` module owns servo setup, direction and voltage-target control,
and ADC voltage monitoring.

## Build the Windows EXE

### Build only

```powershell
build_eMotor.bat
```

Install the build dependencies into the Python selected by the script:

```powershell
py -3 -m pip install pyinstaller PyQt5 pyserial
```

The build bundles PyQt5 (including Qt Serial Port) and pyserial into
`dist\eMotor.exe`. It does not sign the EXE; Smart App Control may block a new
unsigned build because it has no established reputation. Signing with a
trusted code-signing certificate can improve reputation, but does not bypass
organization-managed application-control policies.


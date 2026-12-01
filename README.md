# SCD41 Zephyr sensor

Battery-powered nRF52840 environmental sensor using an SCD41, BME280 and
BTHome-compatible Bluetooth advertisements.

## Supported board

This project targets the Pro Micro-compatible nRF52840 board with its UF2
bootloader:

- `promicro_nrf52840/nrf52840/uf2`

Zephyr's UF2 board definition supplies the SoftDevice, application, storage and
bootloader flash layout. The calibration boot detector reuses its existing
32 KiB `storage_partition` at `0xEC000`; no project-specific board overlay is
needed.

## Build and flash

The tested local installation is:

- west workspace: `/home/zzzorgo/zephyrproject`
- virtual environment: `/home/zzzorgo/zephyrproject/.venv`
- Zephyr: 4.5.0
- Zephyr SDK: `/home/zzzorgo/zephyr-sdk-1.0.1`

For each new terminal, activate the workspace's Python environment:

```sh
cd /home/zzzorgo/zephyrproject
source .venv/bin/activate
```

Build the application from the Zephyr workspace, while keeping build artifacts
inside this repository:

```sh
west build -p always \
  -b promicro_nrf52840/nrf52840/uf2 \
  -d /home/zzzorgo/projects/scd41-zephyr-sensor/build \
  /home/zzzorgo/projects/scd41-zephyr-sensor
```

The SDK is discovered automatically; no `ZEPHYR_BASE`,
`ZEPHYR_TOOLCHAIN_VARIANT`, or `ZEPHYR_SDK_INSTALL_DIR` export is required.

To flash with the UF2 bootloader:

1. Bridge RST to GND twice quickly. The board should expose its UF2 drive.
2. Run:

```sh
west flash -d /home/zzzorgo/projects/scd41-zephyr-sensor/build
```

If automatic flashing cannot find the mounted drive, copy the generated file
manually:

```sh
cp /home/zzzorgo/projects/scd41-zephyr-sensor/build/zephyr/zephyr.uf2 \
  /path/to/the/mounted/UF2-drive/
```

Run `west` from `/home/zzzorgo/zephyrproject`, as shown above. The application
repository is not itself a west workspace.

## USB debug mode

The normal build disables logging and the console to minimize power usage. For
bench diagnosis, build a separate image with `debug.conf` and keep its artifacts
in `build-debug`:

```sh
cd /home/zzzorgo/zephyrproject
source .venv/bin/activate

west build -p always \
  -b promicro_nrf52840/nrf52840/uf2 \
  -d /home/zzzorgo/projects/scd41-zephyr-sensor/build-debug \
  /home/zzzorgo/projects/scd41-zephyr-sensor \
  -- -DEXTRA_CONF_FILE=debug.conf
```

Enter the UF2 bootloader by bridging RST to GND twice, then flash the debug
image:

```sh
west flash -d /home/zzzorgo/projects/scd41-zephyr-sensor/build-debug
```

After the application reconnects as `/dev/ttyACM1`, monitor its 115200-baud USB
CDC console with PlatformIO:

```sh
pio device monitor --port /dev/ttyACM1 --baud 115200
```

To capture the boot diagnostics, open the monitor and tap RST once. Early log
messages are buffered for about four seconds while the USB CDC console
enumerates. If the monitor is opened later, leave it running through at least
one 60-second measurement cycle.

If the assigned port is uncertain, list candidates first:

```sh
pio device list
```

The debug output covers boot-counter/NVS state, selected boot mode, sensor
initialization and measurements, battery voltage, Bluetooth advertising errors,
sleep transitions and forced-calibration results. Rebuild and reflash the normal
image when diagnosis is complete; debug logging and an attached USB cable alter
the device's power behavior. The profile intentionally uses information-level
Zephyr logs: enabling global debug logs floods the USB console with MPU and USB
internals and can hide the application diagnostics behind dropped messages.

## Forced calibration

Place the assembled sensor in stable outdoor air before starting. The firmware
uses a 420 ppm reference concentration.

Starting with power off:

1. Switch power on, then off again within three seconds.
2. Repeat once more.
3. Switch power on a third time and leave it on.
4. Scan with nRF Connect. `SCD41 CALIBRATING` should remain continuously
   visible.
5. Leave the sensor undisturbed for seven minutes.

For a real power-cycle test, disconnect USB first unless the physical switch
also interrupts USB power. On most boards USB continues powering the nRF52840,
so toggling a battery-side switch does not reboot the firmware and cannot
advance the calibration boot counter. In the USB debug build, the serial log
prints the reset cause, stored counter, every counter increment, window expiry,
and final mode decision. Capture the third boot after reconnecting USB, or use
deliberate single resets spaced far enough apart not to invoke the UF2
double-reset bootloader.

Calibration mode performs one SCD41 single-shot measurement per minute, as
allowed by the forced-calibration procedure, producing seven conditioning
samples. Unlike normal low-power operation, calibration wakes the SCD41 once
and leaves it awake in idle state between those samples; Sensirion's sequence
specifies repeating single-shot measurement and read commands before the
optional final power-down. Before applying FRC, the firmware explicitly issues Sensirion's
required `stop_periodic_measurement` command and waits its full 500 ms; Zephyr
4.5's FRC helper omits this transition for a sensor configured in single-shot
mode. BLE advertising remains enabled
continuously for all seven minutes; packets are sent every 100-150 ms, so there
is no short discovery window to catch. Its extended-advertising controller
buffer is configured for the 39-byte payload containing the visible calibration
name and BTHome service data. At the end it advertises either
`SCD41 CAL OK` or `SCD41 CAL FAILED` for 15 seconds, then reboots into normal
measurement mode.

If NVS initialization or the persistent boot counter fails, the device remains
operational but advertises as `SCD41 BOOT ERROR`. This provides an observable
diagnostic without requiring a serial console.

## Normal power behavior

- Environmental measurement and a two-second advertisement on every timed wake
  cycle. The interval adapts to the cached battery percentage:
    - above 60%: every 1 minute;
    - 31-60%: every 2 minutes;
    - 11-30%: every 5 minutes;
    - 10% or below: every 30 minutes.
- Battery voltage is sampled approximately once per hour using elapsed time,
  independent of the environmental wake cadence. The cached percentage is
  included in every advertisement.
- Battery percentage mapping is 3.70 V = 0% and 4.20 V = 100%.
- At or below 3.40 V, both sensors are placed in their lowest controlled power
  state, Bluetooth is disabled and the nRF52840 enters System OFF.

System OFF requires reset, power cycling or a configured GPIO wake source; it
cannot be exited by the internal wake timer.

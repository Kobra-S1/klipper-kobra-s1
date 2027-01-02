Welcome to the (Kobra-S1 adapted) Klipper project!

[![Klipper](docs/img/klipper-logo-small.png)](https://www.klipper3d.org/)

https://www.klipper3d.org/

The Klipper firmware controls 3d-Printers. It combines the power of a
general purpose computer with one or more micro-controllers. See the
[features document](https://www.klipper3d.org/Features.html) for more
information on why you should use the Klipper software.

Start by [installing Klipper software](https://www.klipper3d.org/Installation.html).

Klipper software is Free Software. See the [license](COPYING) or read
the [documentation](https://www.klipper3d.org/Overview.html). We
depend on the generous support from our
[sponsors](https://www.klipper3d.org/Sponsors.html).


This is a fork of klipper, adapted for Kobra K3 / KS1 and similar printers of the "K3" based family from Anycubic.
It also builds the mainboard MCU firmware of the Kobra 2 Pro (**BETA**), see [Kobra 2 Pro mainboard MCU](#kobra-2-pro-mainboard-mcu-hc32f460-beta).

Klippy changes:
It has additional klippy extras modules added (ported from Anycubic's go-klipper) to support the CS1237 strain gauge for probing and LIS2DW12 for resonance measurements.
From MCU firmware v2.0.14 on, Klipper's own `lis2dw` module can be used instead of Anycubic's `lis2dw12`, see [Accelerometer](#optional-accelerometer-alternative-klippers-lis2dw-instead-of-lis2dw12).
The klippy part is compatible with the (pretty ancient) V1.4.0 MCU firmware, so it's possible to run klippy with this old MCU firmware, but you will get WARNINGS regarding missing commands in the MCU from klippy at startup. This has not been tested since the last merge of upstream Klipper.

MCU changes:
The Anycubic released MCU parts were also backported by me, so MCU can also rebuild to new/current klipper base (to get rid of the warnings) and still have support for the Anycubic sensors.
However: Anycubic has NOT released all MCU changes they did, so two commands in the CS1237 are missing needed for Automatic flow / PA calibration with go-klipper, so automatic flow calibration won't work anymore.

This port tries to keep this MCU changes compatible with GO-Klipper as much as possible, so even though it is a newer MCU base, it's still 95% compatible with GO-Klipper (Flow calibration won't work).
I ported also the OTA part, so it's possible to flash via the Anycubic MCU OTA mechanism the MCU.

So the MCU can be used with vanilla-klipper as well with the ancient GO-Klipper, however some sacrifices had to be made to make that possible, see KOBRA_COMPATIBILITY_PATCHES.md.

The folder mcu_build/ contains a kobra compatible MCU build for reference.

## Optional: Accelerometer alternative: Klipper's `lis2dw` instead of `lis2dw12`

You can now use Klipper's native `lis2dw` module instead of Anycubic's
`lis2dw12` module. `lis2dw12` keeps working, so the change is optional.

**You must flash the custom MCU firmware from this repository (v2.0.14 or newer)
first.** The stock MCU firmware of the Anycubic KS1, K3, K3M and K2P supports
only `lis2dw12`, not `lis2dw`. Flash the MCU the sensor is wired to:

| Printer | Toolhead sensor | Bed sensor | Flash |
|---|---|---|---|
| KS1, KS1M | `nozzle_mcu` | none | `nozzle_mcu` |
| K3 | `nozzle_mcu` | `mcu` | `nozzle_mcu`, and `mcu` for the bed sensor |
| K2P | `mcu` | `mcu` | `mcu` ([BETA](#kobra-2-pro-mainboard-mcu-hc32f460-beta)) |

The K3M build is not verified, so keep `lis2dw12` there.

In `printer.cfg`:

1. Rename `[lis2dw12]` to `[lis2dw]`, and `[lis2dw12 bed]` to `[lis2dw bed]`.
2. Remove `rate`, and `backup_axes_map` if present. Klipper stops with a config
   error on both.
3. Change the chip names in `[resonance_tester]`.
4. Change any macro that names `lis2dw12`.

Keep your pin lines (`spi_bus` or `spi_software_*`), `axes_map` and all other
options. The examples show only the lines that matter. Lines starting with `#`
are the old ones.

<details>
<summary>KS1 / KS1M, one sensor on the toolhead</summary>

```ini
#[lis2dw12]
[lis2dw]
cs_pin: nozzle_mcu:PB12
spi_software_sclk_pin: nozzle_mcu:PB13
spi_software_mosi_pin: nozzle_mcu:PB15
spi_software_miso_pin: nozzle_mcu:PB14
#rate: 400
axes_map: x,z,y

[resonance_tester]
#accel_chip: lis2dw12
accel_chip: lis2dw
```

</details>

<details>
<summary>K3, toolhead and bed sensor</summary>

```ini
#[lis2dw12]
[lis2dw]
cs_pin: nozzle_mcu:PB12
spi_software_sclk_pin: nozzle_mcu:PB13
spi_software_mosi_pin: nozzle_mcu:PB15
spi_software_miso_pin: nozzle_mcu:PB14
#rate: 400
axes_map: x,y,z

#[lis2dw12 bed]
[lis2dw bed]
cs_pin: PA15
spi_software_sclk_pin: PC10
spi_software_mosi_pin: PC12
spi_software_miso_pin: PC11
#rate: 400
axes_map: y,x,z

[resonance_tester]
#accel_chip_x: lis2dw12
#accel_chip_y: lis2dw12 bed
accel_chip_x: lis2dw
accel_chip_y: lis2dw bed
```

</details>

<details>
<summary>K2P, toolhead and bed sensor (untested)</summary>

```ini
#[lis2dw12]
[lis2dw]
cs_pin: PB12
spi_software_sclk_pin: PB13
spi_software_mosi_pin: PB15
spi_software_miso_pin: PB14
#rate: 400
axes_map: z,x,y

#[lis2dw12 bed]
[lis2dw bed]
cs_pin: PD2
spi_software_sclk_pin: PC12
spi_software_mosi_pin: PC10
spi_software_miso_pin: PC11
#rate: 400
axes_map: x,y,z

[resonance_tester]
#accel_chip_x: lis2dw12
#accel_chip_y: lis2dw12 bed
accel_chip_x: lis2dw
accel_chip_y: lis2dw bed
```

</details>

## Build firmware

### STM32 MCU

The toolchain installer is intended for debian based systems (like e.g. Raspbian, Ubuntu). On 
other distributions, install the equivalent `arm-none-eabi-gcc` and build
dependencies with your distribution package manager instead.

```bash
./install-mcu-build-toolchain.sh
./build.sh --board ks1      # Kobra S1 / Kobra 3, both MCUs
```

The K3M is not covered: it shares the K3 mainboard, but its stock MCU firmware
differs and this build is not verified on it.

The result is `out/firmware_v<version>_<date>.bin`.

`--board ks1` writes `.config.board-ks1` and builds it. To build a config of
your own, run `KCONFIG_CONFIG=<file> ./build.sh --clean`; it needs
`CONFIG_WANT_FLASH_OTA=y`. The Anycubic changes apply only with that option,
so every other board builds as with upstream Klipper.

#### Load cell driver: Anycubic or upstream Klipper

The toolhead's CS1237 load cell has two drivers. Their MCU commands clash, so
an image carries one of them.

| Build | Klipper config | Image file |
|---|---|---|
| `./build.sh --board ks1` (default) | `[cs1237]` and `[probe_ks1]` | `firmware_v<version>_<date>.bin` |
| `./build.sh --board ks1 --cs1237 upstream` | `[load_cell_probe]`, see [kobra-s1-load-cell.cfg](config/kobra-s1-load-cell.cfg) | `firmware_v<version>_<date>_cs1237-upstream.bin` |

Keep the default for an existing setup. The upstream driver is **not yet tested
on a printer**: keep a hand on the power switch for the first `G28`. It needs a
weight calibration and NumPy on the Klipper host, and it has no `CS_ADC_*`
commands. A config that does not match the image stops with `Unknown command`;
flash the other image to fix it.

### Kobra 2 Pro mainboard MCU (HC32F460), BETA

```bash
./install-mcu-build-toolchain.sh
./build.sh --board k2p
```

The result is `out/firmware_v<version>_<date>.bin`. A prebuilt image is in
`mcu_build/K2P/`.

> **BETA: the current build is untested on a real Kobra 2 Pro.**
> - Only an early build of this port has run on a printer, flashed over SWD.
> - MCU OTA flashing is unproven until a K2P owner confirms it. The early build
>   did not update over OTA.
> - Have an SWD debugger ready before you try it, in case it does not work as
>   hoped. It is the only way back from an image that does not boot.

The build has no hardware SPI. Use the `spi_software_*` pins for the
accelerometers.

`CONFIG_ANYCUBIC_K2P` selects this board. Without it, an HC32F460 build is
upstream Klipper's.

### BTT Manta M8P V2 as mainboard

For a printer whose mainboard is replaced by a Manta M8P V2 (STM32H723, on
USB). Run this on the host the board is connected to:

```bash
./btt-m8p-v2.sh all      # install the toolchain, build, flash
./btt-m8p-v2.sh flash    # build and flash
```

`flash` refuses while a print runs, and stops Klipper while it flashes. The
firmware is linked for BTT's 128KiB SD card bootloader. Power the printer off
and on afterwards, then check the `mcu` version: if it is still the old one,
the board has no bootloader, so add `--no-bootloader`. `./btt-m8p-v2.sh --help`
lists the options.

### Linux MCU

Run this on the Klipper host itself:

```bash
./linux-mcu.sh flash
```

It builds `klipper_mcu` from this tree, installs it and restarts the
`klipper-mcu` service, which it sets up on the first run. It refuses while a
print runs, and stops Klipper while it installs.

## MCU OTA Flashing

The `mcu_ota_flasher.py` script allows you to flash the MCU firmware on the printer via Anycubic's proprietary over-the-air (OTA) protocol.

It implements the Anycubic MCU OTA mechanism to transfer the built MCU binary to the MCU / Toolhead MCU.

Anycubic is not using Katapult bootloader by default, but a proprietary one.

Anycubic's MCU OTA code writes the new MCU data first into a passive flash section and validates the MCU CRC (to detect transfer issues, it does NOT validate if the MCU you send is guaranteed compatible/valid, only that the binary was transferred okay via serial line and it contains the AC proprietary CRC at the end is checked).

If that looks good it will then at next reset/power cycle copy the MCU code from the passive to the active flash bank and execute it.

### ⚠️ Warning
- **Ensure nothing is using the MCU when trying to flash, stop klipper service first** before flashing via OTA

- **Ensure you are trying to flash the right binary which is compatible to your MCU** - If you flash a MCU which crashes, the OTA thread can't run either -> Softbricked MCU, requires recovery flashing via hardware SWD interface/programmer hardware.
- **Do not interrupt the flashing process** - a failed transfer/flash try should be handled by the CRC check and MCU will just start with the old MCU code. But you never know, still better to not interrupt
- **Use this method only if you understand the risks** - consider using traditional JTAG/SWD flashing as a safer alternative if available

- **Sometimes script can't connect/initialize properly to the MCU** - If that happens, you need to reset the MCU first. On KS1 this can be done via ssh into the KS1 remote shell and execute:

```bash
echo 116 > /sys/class/gpio/export
echo out > /sys/class/gpio/gpio116/direction
sleep 1
echo 1 > /sys/class/gpio/gpio116/value
```

This will reset both MCUs. Then try again to execute the flash script.

If you have a K3, no such GPIO is known, but at least for the toolhead MCU you can just shortly unplug and re-plug the USB-C style connector at the toolhead to reset the MCU.

If you want to immediately get the MCUs to transfer the new flashed image from passive to active bank, you can use again the above mentioned reset sequence.
Give after the reset (or a power-cycle) the MCUs a few seconds time, so they can finish the flash copy. If that happens with the main MCU, then you have bad luck, maybe just retry then by power cycling the printer or use the flashing option via go-klipper itself:

Alternative Go-Klipper MCU flashing method (requires rinkhals or equivalent installed on the printer):

Copy the binary to the userdata partition on the printer.

Open mainsail/fluidd and then execute the following command to flash the mcu:

OTA_START MCU=mcu UPDATE_PATH=/userdata/<name of firmware binary>.bin

(For nozzle_mcu update use MCU=nozzle_mcu, gklib/mainsail console output may or may not show progress percentage during flashing which takes only a few seconds)






### Usage Example

Flash both MCUs with the same image: the mainboard on `/dev/ttyGS0`, the
toolhead on `/dev/ttyGS1`. Use your own build from `out/`, or a prebuilt one
from `mcu_build/`.

```bash
sudo systemctl stop klipper
python3 mcu_ota_flasher.py --port /dev/ttyGS0 --firmware out/firmware_v<version>_<date>.bin
python3 mcu_ota_flasher.py --port /dev/ttyGS1 --firmware out/firmware_v<version>_<date>.bin
```

The script asks you to type `Yes` each time. Reset the MCUs afterwards to apply
the image (see above).

The script also prints `OTA update complete` when the MCU never confirmed the
transfer, for example after a timeout. Only `Final state: finished` or
`Final state: restarted` means success.

**Parameters:**
- `--port`: Serial port connected to the MCU (e.g., `/dev/ttyGS0`)
- `--baud`: Serial communication speed (default: 576000)
- `--firmware`: Path to the compiled firmware binary file

### Kobra 2 Pro (BETA)

> **OTA flashing of the Kobra 2 Pro is unproven on real hardware.** Do not try
> it without an SWD debugger at hand to recover the board.

Only the mainboard MCU takes the K2P image:

```bash
sudo systemctl stop klipper
python3 mcu_ota_flasher.py --port <mainboard serial port> --firmware out/firmware_v<version>_<date>.bin
```

Powercycle the printer to apply the image. The script refuses an image
built for a different MCU type.

Note for users of older K2P alpha builds: A K2P image of this port from before v2.0.14 ignores an update, without an error, if the patch number of the new version is 0 or 255.

### Example flash command to flash KS1 nozzle_mcu 
```bash
biqu@bigtreetech-cb2:~/klipper$ python3 mcu_ota_flasher.py --firmware ./out/firmware_v2.0.10_20260706.bin --port /dev/ttyGS1
```
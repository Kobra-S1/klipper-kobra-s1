#!/bin/bash
# Copyright (C) 2026 Antiriad <mail.antiriad@gmail.com>
#
# Builds the Kobra MCU firmware
# Anycubic Kobra S1 / Kobra 3 with GD32F303 (STM32F103 compatible); one image
# serves both MCUs (--board ks1). Kobra 2 Pro main MCU with HC32F460
# (--board k2p). --board writes the config and builds it.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

set -euo pipefail

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# OTA payload limit for [mcu_ota mcu]. Derived from the board being built once
# out/autoconf.h exists (derive_fw_max_size); FW_MAX_SIZE=... overrides it.
FW_MAX_SIZE="${FW_MAX_SIZE:-}"

# The image has to fit twice: the application region it runs from, and the
# staging region the bootloader copies it out of.
derive_fw_max_size() { # [AUTOCONF_H]
    local conf="${1:-out/autoconf.h}"
    local app app2 ota_data app_region staging
    app=$(sed -n 's/^#define CONFIG_FLASH_APPLICATION_ADDRESS //p' "$conf")
    app2=$(sed -n 's/^#define CONFIG_FLASH_APP2_ADDRESS //p' "$conf")
    ota_data=$(sed -n 's/^#define CONFIG_FLASH_OTA_DATA_ADDRESS //p' "$conf")
    [ -n "$app" ] && [ -n "$app2" ] && [ -n "$ota_data" ] || return 1
    app_region=$(( app2 - app ))
    staging=$(( ota_data - app2 ))
    [ "$app_region" -gt 0 ] && [ "$staging" -gt 0 ] || return 1
    # Kobra 2 Pro: the whole file, trailer included, must fit the application
    # region
    if grep -q "^#define CONFIG_ANYCUBIC_K2P 1" "$conf"; then
        app_region=$(( app_region - 9 ))
    fi
    if [ "$app_region" -lt "$staging" ]; then echo "$app_region"; else echo "$staging"; fi
}

# Parse arguments
CLEAN_BUILD=0
OPEN_SOURCE_BUILD=0
BOARD=""
CS1237=""
usage() {
    cat <<-USAGE
	Usage: ./build.sh [--board BOARD] [--cs1237 DRIVER] [--clean] [--open-source]

	  --board BOARD   ks1 (Kobra S1 / Kobra 3; also ks1m, k3, k3v2) or k2p
	                  (Kobra 2 Pro). Writes .config.board-ks1 or
	                  .config.board-k2p and builds it.
	  --cs1237 DRIVER load cell driver of the ks1 image, with --board:
	                  anycubic (default; [cs1237] + [probe_ks1]) or upstream
	                  ([load_cell_probe])
	  --clean         clean first and regenerate the config from defaults
	  --open-source   mark the output as an open_source build

	Without --board, set KCONFIG_CONFIG=<file> to build an existing config.
	USAGE
}
while [ $# -gt 0 ]; do
    case "$1" in
        --clean|-c) CLEAN_BUILD=1 ;;
        --open-source|--open_source|open_source) OPEN_SOURCE_BUILD=1 ;;
        --board) shift; BOARD="${1:-}" ;;
        --board=*) BOARD="${1#--board=}" ;;
        --cs1237) shift; CS1237="${1:-}" ;;
        --cs1237=*) CS1237="${1#--cs1237=}" ;;
        -h|--help) usage; exit 0 ;;
        *)
            echo -e "${RED}Error: unknown argument '$1'${NC}"
            usage >&2
            exit 1
            ;;
    esac
    shift
done

case "$CS1237" in
    ""|anycubic|upstream) ;;
    *)
        echo -e "${RED}Error: unknown CS1237 driver '$CS1237' (anycubic or upstream)${NC}"
        exit 1
        ;;
esac
if [ -n "$CS1237" ] && [[ ! "$BOARD" =~ ^(ks1|ks1m|k3|k3v2)$ ]]; then
    echo -e "${RED}Error: --cs1237 needs --board ks1 (or ks1m, k3, k3v2)${NC}"
    exit 1
fi

# --board generates the config. CONFIG_WANT_FLASH_OTA (ks1) and
# CONFIG_ANYCUBIC_K2P (k2p) select the flash layout, serial port and pins
# (src/stm32/Kconfig, src/hc32f460/Kconfig, src/Kconfig). The file name leaves a
# hand-kept .config.ks1 alone.
if [ -n "$BOARD" ]; then
    case "$BOARD" in
        ks1|ks1m|k3|k3v2)
            export KCONFIG_CONFIG=".config.board-ks1"
            cat > "$KCONFIG_CONFIG" <<-CFG
	CONFIG_MACH_STM32=y
	CONFIG_MACH_STM32F103=y
	CONFIG_MCU="stm32f103xe"
	CONFIG_WANT_FLASH_OTA=y
	CFG
            if [ "$CS1237" = "upstream" ]; then
                echo "CONFIG_ANYCUBIC_CS1237_UPSTREAM=y" >> "$KCONFIG_CONFIG"
            fi
            ;;
        k2p)
            export KCONFIG_CONFIG=".config.board-k2p"
            cat > "$KCONFIG_CONFIG" <<-CFG
	CONFIG_MACH_HC32F460=y
	CONFIG_ANYCUBIC_K2P=y
	CFG
            ;;
        *)
            echo -e "${RED}Error: unknown board '$BOARD'${NC}"
            usage >&2
            exit 1
            ;;
    esac
    CLEAN_BUILD=1
fi

echo -e "${GREEN}Kobra MCU firmware build${NC}"
echo "================================"
if [ $OPEN_SOURCE_BUILD -eq 1 ]; then
    echo -e "${YELLOW}Build mode: open_source${NC}"
else
    echo -e "${YELLOW}Build mode: stock-compatible${NC}"
fi

# Select toolchain (Ubuntu package)
TOOLCHAIN_BIN="/usr/bin"

if [ ! -x "$TOOLCHAIN_BIN/arm-none-eabi-gcc" ]; then
    echo -e "${RED}Error: arm-none-eabi-gcc not found at $TOOLCHAIN_BIN${NC}"
    echo "Please run ./install-mcu-build-toolchain.sh to install the Ubuntu ARM toolchain package."
    exit 1
fi

# Add selected toolchain to PATH
export PATH="$TOOLCHAIN_BIN:$PATH"

# Use simple version format (just the tag, no timestamp/hostname)
export KLIPPER_VERSION_SIMPLE=1

# Use alternative Kconfig file if provided (for example .config.stm32)
CONFIG_FILE="${KCONFIG_CONFIG:-.config}"

# Verify compiler
echo -e "${YELLOW}Checking compiler version...${NC}"
arm-none-eabi-gcc --version | head -n 1

# Check if selected config exists
if [ ! -f "$CONFIG_FILE" ]; then
    echo -e "${RED}Error: config file not found: $CONFIG_FILE${NC}"
    echo "Pick a board: ./build.sh --board ks1|k2p"
    exit 1
fi

# Extra compiler flags for variant selection
MAKE_ARGS=()
MAKE_ARGS+=("KCONFIG_CONFIG=$CONFIG_FILE")

# Clean build if requested
if [ $CLEAN_BUILD -eq 1 ]; then
    echo -e "${YELLOW}Cleaning previous build...${NC}"
    make "${MAKE_ARGS[@]}" clean
    echo -e "${YELLOW}Regenerating config from Kconfig defaults...${NC}"
    make "${MAKE_ARGS[@]}" olddefconfig
fi

# Sanity-check config for the OTA firmware of the selected board.
# Set SKIP_CONFIG_SANITY=1 to bypass (not recommended).
if [ "${SKIP_CONFIG_SANITY:-0}" != "1" ]; then
    echo -e "${YELLOW}Running config sanity checks...${NC}"

    require_config_line() {
        local line="$1"
        local what="$2"
        if ! grep -q "^${line}$" "$CONFIG_FILE"; then
            echo -e "${RED}Error: invalid config (${what}) in $CONFIG_FILE${NC}"
            echo "Expected: ${line}"
            echo -e "${YELLOW}Hint: stale config may contain wrong MCU/OTA settings.${NC}"
            echo "Run: ./build.sh --board ks1|k2p"
            exit 1
        fi
    }

    if grep -q "^CONFIG_MACH_HC32F460=y$" "$CONFIG_FILE"; then
        require_config_line "CONFIG_ANYCUBIC_K2P=y" "Kobra 2 Pro board"
        require_config_line "CONFIG_WANT_SENSOR_LIS2DW12=y" "LIS2DW12 accelerometer support must be enabled"
        require_config_line "CONFIG_HC32F460_SERIAL_PB7_PB6=y" "host serial port"
        require_config_line "CONFIG_SERIAL_BAUD=576000" "serial baud rate"
        require_config_line "CONFIG_CLOCK_FREQ=168000000" "clock set by the bootloader"
        require_config_line "CONFIG_FLASH_APPLICATION_ADDRESS=0x008000" "application address"
        require_config_line "CONFIG_FLASH_APP2_ADDRESS=0x12000" "staging flash address"
        require_config_line "CONFIG_FLASH_OTA_DATA_ADDRESS=0x3E000" "OTA metadata flash address"
        require_config_line "CONFIG_FLASH_SECTOR_SIZE=0x2000" "flash sector size"
    else
        require_config_line "CONFIG_MACH_STM32=y" "MCU architecture"
        require_config_line "CONFIG_MACH_STM32F103=y" "MCU model"
        require_config_line "CONFIG_MCU=\"stm32f103xe\"" "MCU part number"
        require_config_line "CONFIG_WANT_FLASH_OTA=y" "OTA support must be enabled"
        if grep -q "^CONFIG_ANYCUBIC_CS1237_UPSTREAM=y$" "$CONFIG_FILE"; then
            require_config_line "CONFIG_WANT_CS1237=y" "upstream CS1237 driver"
            require_config_line "CONFIG_WANT_TRIGGER_ANALOG=y" "load cell probing support"
        else
            require_config_line "CONFIG_WANT_SENSOR_CS1237=y" "CS1237 sensor support must be enabled"
        fi
        require_config_line "CONFIG_WANT_SENSOR_LIS2DW12=y" "LIS2DW12 accelerometer support must be enabled"
        require_config_line "CONFIG_FLASH_APP1_ADDRESS=0x08008000" "APP1 flash address"
        require_config_line "CONFIG_FLASH_APP2_ADDRESS=0x08012000" "APP2 flash address"
        require_config_line "CONFIG_FLASH_FACTORY_ADDRESS=0x0801C000" "factory flash address"
        require_config_line "CONFIG_FLASH_OTA_DATA_ADDRESS=0x0801E000" "OTA metadata flash address"
    fi

    echo -e "${GREEN}✓ Config sanity checks passed${NC}"
fi

# Create board links
echo -e "${YELLOW}Creating board links...${NC}"
# Clean out directory if it has issues
if [ -d out/board ] && [ ! -L out/board ]; then
    rm -rf out/board
fi
make "${MAKE_ARGS[@]}" create-board-link

# Build firmware
echo -e "${YELLOW}Building firmware...${NC}"
make "${MAKE_ARGS[@]}" -j$(nproc)

# Check if build was successful
if [ $? -eq 0 ]; then
    echo ""
    echo -e "${GREEN}✓ Build completed successfully!${NC}"

    echo -e "${YELLOW}Verifying OTA protocol symbols in firmware dictionary...${NC}"
    if ! python3 - <<'PY'
import json
import sys

required_cmds = {
    "config_ota",
    "ota_start",
    "ota_erase",
    "ota_transfer_response",
    "query_ota_local_info",
}
required_resps = {
    "ota_status",
    "ota_transfer",
    "ota_local_info",
}

with open("out/klipper.dict", "rb") as f:
    d = json.load(f)

cmds = {k.split()[0] for k in d.get("commands", {})}
resps = {k.split()[0] for k in d.get("responses", {})}

missing = [f"command:{n}" for n in sorted(required_cmds - cmds)]
missing += [f"response:{n}" for n in sorted(required_resps - resps)]

if missing:
    print("Missing OTA protocol entries: " + ", ".join(missing))
    sys.exit(1)
PY
    then
        echo -e "${RED}✗ OTA protocol sanity check failed.${NC}"
        echo -e "${YELLOW}Your build does not contain required OTA commands/responses.${NC}"
        echo -e "${YELLOW}Hint: regenerate config with:${NC} ./build.sh --board ks1|k2p"
        exit 1
    fi
    echo -e "${GREEN}✓ OTA protocol symbols verified${NC}"

    echo -e "${YELLOW}Checking message-id encoding compatibility...${NC}"
    if ! python3 - <<'PY'
import pathlib
import re
import sys

compile_time_request = pathlib.Path("out/compile_time_request.c")
if not compile_time_request.exists():
    print("Missing generated file: out/compile_time_request.c")
    sys.exit(1)

text = compile_time_request.read_text()
encoded_ids = [int(m.group(1)) for m in re.finditer(r"\.encoded_msgid=(\d+)", text)]
if not encoded_ids:
    print("Could not find any encoded message ids in out/compile_time_request.c")
    sys.exit(1)

max_encoded_msgid = max(encoded_ids)
if max_encoded_msgid >= 128:
    print(
        "Firmware dictionary exceeded one-byte message ids: "
        f"max_encoded_msgid={max_encoded_msgid}"
    )
    print("This would require two-byte msgid encoding on the wire.")
    sys.exit(1)

print(f"  max_encoded_msgid={max_encoded_msgid} (one-byte msgids only)")
PY
    then
        echo -e "${RED}✗ Message-id compatibility check failed.${NC}"
        echo -e "${YELLOW}This build would require two-byte wire msgids and may break older host implementations.${NC}"
        echo -e "${YELLOW}Reduce enabled commands/responses before flashing this firmware.${NC}"
        exit 1
    fi
    echo -e "${GREEN}✓ Message-id compatibility verified${NC}"
    
    # The bootloader loads SP and the reset vector from the application
    # address; an image whose vector table points elsewhere never starts.
    echo -e "${YELLOW}Checking the vector table against the application address...${NC}"
    APP_ADDRESS=$(sed -n 's/^#define CONFIG_FLASH_APPLICATION_ADDRESS //p' out/autoconf.h)
    if ! python3 - "$APP_ADDRESS" <<'PY'
import struct
import sys

app = int(sys.argv[1], 0)
data = open("out/klipper.bin", "rb").read()
sp, reset = struct.unpack_from("<II", data, 0)
if not 0x20000000 <= sp <= 0x20010000 or not app <= reset < app + len(data):
    print(f"  SP=0x{sp:08x} reset=0x{reset:08x}, image at 0x{app:08x}")
    sys.exit(1)
print(f"  app at 0x{app:08x}, reset vector 0x{reset:08x}")
PY
    then
        echo -e "${RED}✗ The firmware's vector table does not match its application address.${NC}"
        exit 1
    fi

    # Append CRC32 to binary for OTA compatibility
    # Rebuild .bin from .elf to ensure clean state, then append CRC
    echo -e "${YELLOW}Appending CRC32 for OTA...${NC}"
    arm-none-eabi-objcopy -O binary out/klipper.elf out/klipper.bin
    python3 -c "
import zlib
with open('out/klipper.bin', 'rb') as f:
    data = f.read()
crc = zlib.crc32(data) & 0xFFFFFFFF
with open('out/klipper.bin', 'ab') as f:
    f.write(f'{crc:08X}'.encode('ascii'))
    f.write(b'\n')
print(f'  CRC32: 0x{crc:08X}')
"

    # OTA package includes a 9-byte ASCII trailer (8 hex CRC + newline).
    # fw_max_size applies to the payload bytes only.
    BIN_SIZE=$(stat -c%s out/klipper.bin)
    if [ "$BIN_SIZE" -lt 9 ]; then
        echo -e "${RED}✗ Invalid firmware size: ${BIN_SIZE} bytes (expected at least 9-byte CRC trailer).${NC}"
        exit 1
    fi
    PAYLOAD_SIZE=$((BIN_SIZE - 9))
    if [ -z "$FW_MAX_SIZE" ]; then
        FW_MAX_SIZE=$(derive_fw_max_size) || {
            echo -e "${RED}✗ Cannot read the flash layout from out/autoconf.h.${NC}"
            echo -e "${YELLOW}  Pass FW_MAX_SIZE=<bytes> to build anyway.${NC}"
            exit 1
        }
        echo -e "  OTA limit for this board: ${FW_MAX_SIZE} bytes (from its flash layout)"
    fi
    if [ "$PAYLOAD_SIZE" -gt "$FW_MAX_SIZE" ]; then
        echo -e "${RED}✗ Firmware too large for MCU OTA.${NC}"
        echo -e "${RED}  payload_size=${PAYLOAD_SIZE} bytes, fw_max_size=${FW_MAX_SIZE} bytes${NC}"
        echo -e "${YELLOW}  total_bin_size=${BIN_SIZE} bytes (includes 9-byte CRC trailer)${NC}"
        echo -e "${YELLOW}  Reduce firmware size or increase fw_max_size in printer config (if safe).${NC}"
        exit 1
    fi
    echo -e "${GREEN}✓ Firmware payload size OK: ${PAYLOAD_SIZE}/${FW_MAX_SIZE} bytes${NC}"

    echo -e "${YELLOW}Embedded MCU version...${NC}"
    python3 - <<'PY'
import json
with open('out/klipper.dict', 'rb') as f:
    print(f"  Version: {json.load(f)['version']}")
PY
    
    # Get version from Kconfig default or selected config file
    VERSION=$(grep -E "^CONFIG_FIRMWARE_VERSION=" "$CONFIG_FILE" 2>/dev/null | cut -d'"' -f2 || echo "v1.3.11")
    VERSION=${VERSION#v}  # Remove leading 'v' if present
    
    # Get build date (without time)
    BUILD_DATE=$(date +%Y%m%d)
    
    # Create output filename
    # Create output filename; mcu_ota_flasher.py finds the version via its
    # _vX.Y.Z_ pattern.
    if [ $OPEN_SOURCE_BUILD -eq 1 ]; then
        OUTPUT_NAME="firmware_v${VERSION}_OS_${BUILD_DATE}"
    else
        OUTPUT_NAME="firmware_v${VERSION}_${BUILD_DATE}"
    fi
    
    # Both CS1237 variants serve the same board: the name tells them apart
    if grep -q "^CONFIG_ANYCUBIC_CS1237_UPSTREAM=y$" "$CONFIG_FILE"; then
        OUTPUT_NAME="${OUTPUT_NAME}_cs1237-upstream"
    fi

    # Copy output files with version/datetime
    cp out/klipper.elf "out/${OUTPUT_NAME}.elf"
    cp out/klipper.bin "out/${OUTPUT_NAME}.bin"
    
    echo ""
    echo "Output files:"
    ls -lh "out/${OUTPUT_NAME}.elf" "out/${OUTPUT_NAME}.bin"
    echo ""
    echo "Flash the .bin file to the MCU of that board (application at ${APP_ADDRESS})"
else
    echo -e "${RED}✗ Build failed!${NC}"
    exit 1
fi

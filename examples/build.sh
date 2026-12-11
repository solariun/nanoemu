#!/bin/sh
# Optional helper: compile the example sketches (mega/ for the Arduino Mega 2560, zero/ for the Arduino Zero,
# due/ for the Arduino Due, the rest for the Nano) with arduino-cli (Arduino manages its own toolchain) and drop
# .hex/.elf/.bin next to each sketch. arduinoEmu itself does not need any of this.
# Requires: arduino-cli + `arduino-cli core install arduino:avr` (arduino:samd and arduino:sam for zero/ and due/;
# a sketch whose core is not installed is skipped).
set -e
cd "$(dirname "$0")"
command -v arduino-cli >/dev/null || { echo "arduino-cli not found (optional; see README)"; exit 1; }
# Use a natively built AVR toolchain (tools/build-avr-toolchain.sh) when present,
# otherwise whatever compiler Arduino installed. Override with AVR_GCC_BIN=dir.
AVR_GCC_BIN=${AVR_GCC_BIN:-$HOME/.local/avr/bin}
EXTRA=""
if [ -x "$AVR_GCC_BIN/avr-gcc" ]; then
  EXTRA="--build-property compiler.path=$AVR_GCC_BIN/"
  echo "using $AVR_GCC_BIN/avr-gcc ($("$AVR_GCC_BIN/avr-gcc" -dumpversion))"
fi
cores=$(arduino-cli core list)
for s in */; do
  s=${s%/}
  [ -f "$s/$s.ino" ] || continue
  fqbn=arduino:avr:nano
  flags=$EXTRA
  case "$s" in
    mega) fqbn=arduino:avr:mega:cpu=atmega2560 ;;
    zero) fqbn=arduino:samd:arduino_zero_native; flags="" ;;
    due)  fqbn=arduino:sam:arduino_due_x; flags="" ;;
  esac
  core=${fqbn%%:*}:$(echo "$fqbn" | cut -d: -f2)
  if ! echo "$cores" | grep -q "^$core "; then
    echo "skipped examples/$s ($core not installed)"
    continue
  fi
  out=$(mktemp -d)
  # shellcheck disable=SC2086
  arduino-cli compile --fqbn $fqbn $flags --output-dir "$out" "$s" >/dev/null
  cp "$out/$s.ino.elf" "$s/$s.elf"
  [ -f "$out/$s.ino.hex" ] && cp "$out/$s.ino.hex" "$s/$s.hex"
  [ -f "$out/$s.ino.bin" ] && cp "$out/$s.ino.bin" "$s/$s.bin"
  rm -rf "$out"
  echo "built examples/$s"
done

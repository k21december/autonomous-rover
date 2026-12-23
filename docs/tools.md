# Engines added in v2 (Phase 0)

Installed 2026-12-15. `scripts/check_tools.sh` prints the versions and fails if any is missing.
`scripts/env.sh` puts `~/tools` on PATH; every v2 check script sources it.

| Engine | Version | How it was installed | Used by |
|---|---|---|---|
| yosys, nextpnr-ice40, icepack, iverilog, verilator | oss-cad-suite build 20261215 (yosys 0.72+2, nextpnr 0.11.1-179, Icarus 14.0-devel) | YosysHQ `oss-cad-suite-linux-x64-20261215.tgz` unpacked to `~/tools/oss-cad-suite` | `fpga/` (Phase 2) |
| ngspice | 44.2 | `sudo apt install ngspice` | `power/` (Phase 5) |
| qemu-system-xtensa (`-M esp32`) | 9.2.2 (esp_develop_9.2.2_20261109) | Espressif `qemu-xtensa-softmmu-…-x86_64-linux-gnu.tar.xz` unpacked to `~/tools/qemu`; needed `apt install libslirp0` | firmware timing (Phase 4) |
| kicad-cli, pio, cmake, python3, java (Freerouting) | from v1 | | v1 checks |

#!/usr/bin/env bash
# Fails (non-zero) on any ERC violation, errors and warnings alike.
set -euo pipefail
cd "$(dirname "$0")/kicad"
kicad-cli sch erc --severity-all --exit-code-violations -o /tmp/rover_erc.rpt rover.kicad_sch

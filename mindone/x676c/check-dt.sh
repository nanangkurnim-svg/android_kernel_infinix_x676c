#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
set -euo pipefail
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
for board in mindone x676c; do
  for suffix in .dts -overlay.dtso; do
    f=$board$suffix
    cpp -nostdinc -I mindone/dts/include -I include -undef -D__DTS__ -x assembler-with-cpp "mindone/dts/$f" |
      dtc -@ -I dts -O dtb -o "$tmp/$f.bin"
  done
  fdtoverlay -i "$tmp/$board.dts.bin" -o "$tmp/$board.merged" "$tmp/$board-overlay.dtso.bin"
  echo "$board overlay applied"
done
python3 mindone/tests/thermal-dt-check.py "$tmp/mindone.dts.bin" "$tmp/mindone-overlay.dtso.bin"
dt="$tmp/x676c.merged"
test "$(fdtget "$dt" /soc/extcon_usb charger)" = "$(fdtget "$dt" /soc/i2c@11017000/charger@53 phandle)"
test "$(fdtget "$dt" /soc/i2c@11017000/hl7138_master@55 status)" = disabled
test "$(fdtget "$dt" /soc/dsi@14013000 status)" = okay
test "$(fdtget "$dt" /soc/dsi@14013000/panel@0/panel-timing clock-frequency)" = 167670000
test "$(fdtget "$dt" /soc/dsi@14013000/panel@0 status)" = okay
echo "X676C board checks passed"

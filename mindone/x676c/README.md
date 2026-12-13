# X676C bring-up on MT6789

Build-only artifacts. No boot, charging or peripheral validation on hardware.
Use the pinned GKI and workspace setup in build-x676c.yml, then run

```sh
tools/bazel build --config=stamp --define=mt6789_board=x676c \
  //common/mindone:x676c //common/mindone:x676c_modules_install \
  //common/mindone:x676c_dtbo //common/mindone:x676c_modules_load
```

The define selects the kernel for shared DDK batches. Without it the batches
target MindOne. The archive contains the full batches, including spare donor
drivers. Only modules.load is the proposed load order. Run
`bash mindone/x676c/check-dt.sh` from the kernel source for host checks.

* Shared MT6789 memory, thermal, SCMI, UFS, MT6366, Gen4m, Mali, VCU and
  codecs still require board validation. Confirm reserved memory and bootloader
  fixups against the stock boot chain before attempting a boot.
* Stock overlay fragment 17 gives the EDO X676B compatible, reset GPIO 85
  and bias GPIO 64. Neither stock tree supplies the DCS table or panel timing.
  The command-mode driver requires panel-timing, width-mm, height-mm, dsi-lanes
  and validated infinix,on-sequence and infinix,off-sequence records described
  in the driver. Recover them from the matching stock panel module. Verify
  RGB888, link rate, DSC, TE, backlight and MTK panel extension requirements
  before enabling DSI and adding panel-ili7835.ko to modules.load.
* RT9471 uses the upstream power_supply binding on I2C5, GPIO 4. Confirm
  charger limits, battery profile, Type-C controller and USB role handling.
  No donor RT1715, ETA6965 charging policy or HL7138 pump is enabled.
* Disabled nodes preserve stock bus and GPIO evidence. FT3519 needs chip
  identification and firmware. Stock tran_fp and nxp,pn544 differ from donor
  Silead and PN553 bindings. Haptic address 0x5a versus alternate 0x58 needs
  verification and stock tuning. Fragment 22 describes RT5512 despite AW87xxx
  appearing in the module dump. ISP6s still needs sensor tables, power rails,
  AF and calibration. OCP81375 needs a driver and pin states.

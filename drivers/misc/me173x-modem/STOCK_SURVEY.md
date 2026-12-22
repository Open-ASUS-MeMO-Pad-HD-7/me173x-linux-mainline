# Stock ME173X kernel survey (MT6628 combo)

Sources surveyed:

- `dragonpt/android_kernel_asus_me173x_new` (`asus_n`), a LineageOS 12.1/13/14.1
  kernel tree for ME173X (MT6589 / tablet variant MT8125), cloned to
  `/tmp/opencode/me173x_stock_kernel`.
- Stock WW firmware `ME173X_WW_user_4.2._20140714.zip` (Android 4.2).
- Stock boot.img ramdisk (`vendor/stock/ramdisk`).

## Architecture (the important part)

The stock kernel is 3.4 and provides only the transport/driver layer:

| linux driver | device node | purpose |
|---|---|---|
| `mtk_stp_wmt.ko` | `/dev/stpwmt` (190) | WMT control, STP core, PSM |
| `mtk_stp_uart.ko` | - | STP UART HIF (`/dev/ttyMT2` in the vendor config) |
| `mtk_stp_bt.ko` | `/dev/stpbt` (192) | BT data path to/from STP |
| `mtk_stp_gps.ko` | `/dev/stpgps` (191) | GPS data path |
| `mtk_wmt_wifi.ko` | `/dev/wmtWifi` (153) | WiFi power control |
| `mtk_fm_drv.ko` / `mtk_fm_priv.ko` | FM node | FM driver (patch/RDS/audio) |
| `wlan_mt6628.ko` | - | full SDIO WiFi driver |

The Bluetooth protocol stack is **userspace** (`/system/bin/mtkbt`,
BlueAngel), not the kernel; `CONFIG_BT` is not set in the stock config.
FM, GPS and WiFi, in contrast, have real in-kernel drivers.

## MT6628 hardware facts (DCT)

From `mediatek/custom/asus/kernel/dct/dct/cust_gpio_usage.h` and
`cust_gpio_boot.h`:

| signal | GPIO | boot state |
|---|---|---|
| COMBO_PMU_EN | 174 | out 0, pull-down |
| COMBO_RST | 225 | out 0, pull-down |
| COMBO_BGF_EINT | 127 | EINT |
| GPS_SYNC | 141 | mode 4, pull-up |
| GPS_LNA | 175 | out 0 |
| COMBO UART | UART3 = GPIO219 (RX) / 220 (TX) | mode 1 |

`UART3_BASE = 0xF1008000` in the vendor's static mapping, i.e.
`0x11008000` physical - the UART our driver already uses.

GPIO176 is **not** a combo signal on this board.  It is a boot-time
output held low with a pull-down, and our combo reset should not drive it.

## Power / reset sequence (vendor `mtk_wcn_cmb_hw.c`, `wmt_plat_alps.c`)

Default timings: RTC 100, LDO 100, RST 30, OFF 10, ON 30 ms.

`hw_pwr_on`:
1. LDO high, wait.
2. On first power-on only: `rtc_gpio_enable_32k(RTC_GPIO_USER_GPS)` - the
   32.768 kHz clock is exported to the combo chip.
3. UART pins to UART mode.
4. PMU low + RST low, wait OFF.
5. PMU high, wait RST.
6. RST high, wait ON.

`hw_rst` is steps 4-6 only.

Our `me173x_combo_reset()` matches steps 4-6 (20/30/50 ms) but drives
GPIO176 as well, and we never enable the 32k RTC output.

## Bluetooth

- `/dev/stpbt` open -> `mtk_wcn_wmt_func_on(BT)`; close -> func_off
  (`stp_chrdev_bt.c`). `mt_bt_power_on()` in the board file is a no-op
  for combo products ("control BT power through /dev/stpbt").
- BT NVRAM config (`CFG_BT_Default.h`, 78-byte
  `ap_nvram_btradio_mt6610_struct`): BD address, cap id, link key,
  encryption, voice, codec, radio and **sleep** parameters.
- FTM config (`cust_bt.h`): `/dev/stpbt`, 4 Mbaud "but not controlled by
  BT directly".
- BlueAngel is proprietary (`mediatek/protect/external/bluetooth/blueangel`)
  and is neither in this repo nor in any public tree.

## GPS

- `mediatek/kernel/drivers/gps/gps.c`: MT3326-style char driver with
  sysfs `pwrctl/suspend/status/state/pwrsave/rdelay`; board
  `ext_power_on/off` are NULL, so power is managed by the STP GPS node
  (WMT func on) plus the GPS_SYNC/GPS_LNA pins.
- `stp_chrdev_gps.c` is identical to our vendor copy except for
  debug-level fixes by dragonpt.
- NVRAM GPS config (`CFG_GPS_Default.h`): device `/dev/stpgps`, 26 MHz,
  clock drift 2000 ppb for MT6628.
- The GPS DSP firmware and NMEA engine live in userspace
  (`libmnlp_mt6628`, `mnld`), not in this repo.

## FM

- Full in-kernel FM driver (`mediatek/kernel/drivers/fmradio`):
  `fm_main`, `fm_link`, `fm_patch`, `fm_rds_parser`, plus the MT6628
  public/private libraries.
- The kernel loads the FM patch and coefficients itself:
  `/etc/firmware/mt6628/mt6628_fm_rom.bin` and
  `mt6628_fm_v{1..5}_{patch,coeff}.bin` (`mt6628_fm_lib.c`).
- Data path is the STP FM task; power is WMT func on.

## WLAN

- `mediatek/kernel/drivers/combo/drv_wlan/mt6628` is a complete SDIO WiFi
  driver (63 C files, own MLME), built as `wlan.ko`; it calls WMT func on
  and uses the SDIO HIF. Our driver currently only has a cfg80211
  skeleton.

## Firmware inventory vs our package

All MT6628 firmware files are identical to ours **except** the main
patch segments:

| file | ours | repo |
|---|---|---|
| mt6628_patch_e2_0_hdr.bin | 20130201, 5516 B | 20130510, 5516 B |
| mt6628_patch_e2_1_hdr.bin | 20130201, 33140 B | 20130510, 37048 B |
| e1/e2/FM files | identical | identical |

The newer patch was installed on the tablet and tested: the BT core still
halts during HCI init, so the patch version is not the cause.

## What this means for me173x-mainline

1. Combo reset: drive only GPIO174 (PMU) and GPIO225 (RST); stop driving
   GPIO176.
2. UART3 pins are 219/220 and are muxed by the boot loader; our muxing of
   GPIO69/70 is wrong (harmless so far, but should go).
3. The 32k RTC output to the combo chip is enabled by the vendor; we have
   no equivalent yet (candidate for the chip's low-power hangs).
4. BT power is purely `/dev/stpbt` open/close (already mirrored by
   `hdev->open`/`close` in our driver).
5. The BT core halt is not explained by this repo: BlueAngel, the only
   stack that worked with it, is proprietary and unavailable.

## FM bring-up status (mainline port)

The vendored FM stack now builds into `me173x_modem` and is initialised
from the FM PCI probe (`me173x_fm_stack_init`).  A bridge
(`me173x_fm_powerup_tune`, sysfs `fm_tune`) drives power-up and tuning.

Verified on the tablet with BT and GPS skipped by `stage_mask`:

- the chip's FM function turns on;
- the FM ROM version reads as v1 and the v1 DSP patch/coeff are
  downloaded over STP;
- register scripts (FSPI writes) are executed by the DSP.

Remaining failure: the final digital-init script polls chip register
0x64 until bits 4:0 == 2 and never completes, so `mt6628_PowerUp`
returns -FM_EFW.  Candidate causes to investigate next: the 32k RTC
clock output (the vendor enables it at combo power-on and mainline has
no equivalent), the analog block power/antenna configuration, or a
patch/ROM mismatch.

The stock FM char device (`/dev/fm`, major 193) is created by the stack
but udev has no class for it; node has to be made manually if needed.

## WLAN driver survey

`mediatek/kernel/drivers/combo/drv_wlan/mt6628` is a complete legacy
SDIO WiFi driver built as `wlan.ko`: `gl_init`, `gl_cfg80211`,
`gl_wext`, P2P (`gl_p2p*`), HIF-SDIO, and `platform.c`.  It has its own
MLME inside the chip firmware; userspace is the stock
`wpa_supplicant`.  Power comes from `mtk_wcn_wmt_func_on(WIFI)` and the
SDIO HIF; the WiFi EINT is a board GPIO.  Our mainline driver currently
only has a cfg80211 skeleton, so this tree is the reference for a
future port.

## Datasheets and firmware artifacts

Documents read (in the project root): MT6628Q datasheet v1.3 (identical
copy in MT6628Q.PDF), MT6628T datasheet v1.2b (adds power-domain and
ordering sections), application note v1.0, performance report, QVL.

Key facts: one 32-bit RISC CPU manages the subsystems, with separate
FM and GPS DSPs; BT/FM/GPS use the UART (H4/STP) and WiFi SDIO; FM has
both analog audio outputs (AUROUT/AULOUT) and I2S; there is a 32.768 kHz
XOSC32 and RTCCLK/RTCCLK_O pins; PMU_EN controls chip power.

Firmware artifacts:

- `firmwares.zip`: `WIFI_RAM_CODE`/`WIFI_RAM_CODE_E6`, the encrypted
  MT6628 WiFi firmware (entropy 8.0, decrypted by the chip). Needed by
  a future WiFi driver port.
- `something.zip`: `something.dump`, a 4 MB memory image of combo
  firmware (WiFi ROM built for mt6582). It contains the STP UART driver
  (`uart.c`, `uart_dispatch.c`, `uart_vfifo.c`), HIF, GPS reroute, a BT
  link-controller module and WiFi ROM. It is the only look inside the
  chip firmware so far and is the reference for reversing the STP
  flow-control behaviour behind the BT/FM halts.

## Combo firmware dump (something.dump) - first findings

- Image base: 0x62e0 (derived from the string-pointer table; all
  pointers resolve consistently).
- String-pointer table around file offset 0x14b38 references module
  names: driver/uart.c, driver/uart_dispatch.c, driver/uart_vfifo.c,
  driver/hif.c, driver/hif_drv.c, driver/dma.c, driver/gps_reroute.c,
  "GPS NODATA handler".
- Code regions (ARM/Thumb mixed) at 0x010000, 0x060000-0x080000 and the
  strided 0x200000+ areas; the 0x10000-0x20000 region holds the UART/HIF
  string table and data.
- References to the strings are table-indexed (no direct PC-relative
  references), so locating the UART functions requires following the
  message table, not the strings.
- Inband-reset magic (c0 01 c0 de 3e d1 a7 ef) is present at image
  address 0x1a498, next to what looks like a command template table.
- A repeating 0x40-byte table of WMT command templates (sleep
  01 03 01 00 01, and 01 11 01 00 0x entries) starts around image
  address 0x10a8fa: this is the firmware side of the PSM sleep/wake
  protocol.
- Next step: follow the table users (index-based access) to the PSM and
  STP code, and compare its window/ack logic with the vendor host
  driver.

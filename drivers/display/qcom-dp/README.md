# halos-qcom-dp

DisplayPort source of SM8850 ("canoe") with the display half of its version 8
USB combo PHY and the 3 nm PLL. It wakes a receiver, reads capabilities and
EDID, trains one to four lanes up to HBR3 and connects one uncompressed RGB
stream. The caller supplies clocks, supplies, the AUX switch, the Type-C
state and the raster of the display engine.

This is a separate crate because no existing one has this programming
model. `halos-exynos-dp` drives another controller, and
`halos-qmp-usbdp` a version 3 combo PHY without this PLL.

## Scope and Linux files

`android_kernel_oneplus_sm8850-modules`, `display-drivers/msm/dp`:
`dp_ctrl.c`, `dp_aux.c`, `dp_link.c`, `dp_panel.c`, `dp_catalog.c`,
`dp_catalog_v420.c`, `dp_catalog_v500.c`, `dp_catalog_v1200.c`,
`dp_pll_3nm.c`, `dp_reg.h` and `dp_pll.h`. Nodes: `dp_display@9ad2000` and
`dp_pll@88eb000` (`qcom,dp-pll-3nm-v1`), both register driven on this phone.

* AUX: native and I2C reads and writes, defers, EDID segments, engine and
  PHY reset after a failure.
* PHY: both orientations, two or four lanes, all four rates, the board's
  drive tables, one hardware variant.
* Training: patterns 1 to 4, drive adjustment, lane and rate fallback as in
  Linux, FEC, check and retraining of a running link.
* Stream: timing, clock ratio, color attributes, transfer units with FEC
  and the wide bus.

## Integration

Build `Config::canoe` with the pin assignment and orientation reported by
USB Power Delivery. The callback fulfills each `Request` before it returns:
`Power`, `Exclusive` (all lanes for DisplayPort, see `exclusive`), `Rail`,
`Link` and `Pixel`. It returns `false` to refuse. The driver polls, so keep
the controller interrupt masked in the MDSS interrupt controller.

The PHY is shared with USB. `halos-qmp-usbdp` owns its common block, and
[its README](../../usb/qmp-usbdp/README.md#sharing-the-phy-with-halos-qcom-dp) says who does what in which
order. Beside USB, start that driver and call its `share_dp` first. For
all four lanes stop it first, and refuse `Exclusive` until then.

Then `start`, `probe`, `read_edid`, `train`, `start_video` and start
`Monitor` of `halos-qcom-sde13` with the same mode and clock factor. Call
`maintain` on an attention message. To end the picture call `idle_video`,
stop `Monitor`, which needs the pixel clock, then call `stop_video`. After an
unplug stop `Monitor` first, then call `release_removed` or `stop`. A dropped future leaves a state
from which only `stop` continues.

## Differences from Linux

* Drive requests are limited to a legal sum of swing and pre-emphasis at
  every swing. Linux limits pre-emphasis only below the strongest swing.
* The PLL stops before its supply vote is dropped.
* A one-lane link that cannot equalize falls back to a lower rate. Linux
  repeats the same trial if the best link has one lane.
* The transfer unit arithmetic is that of Linux, including the margin that
  overflows to zero and the search that can end at a size of 65.

## Verification

Model-only. No hardware has run this code.

| Tier | Coverage |
| --- | --- |
| [T1](tests/unit.rs) | 1 property and 2 comparisons: 827 transfer unit results equal those of the compiled Linux function |
| [T2](tests/) | 20 tests: a scaled film from `halos-qcom-sde13` on the monitor in one simulated system, every rate and lane count, fallback, AUX faults, EDID, picture, attention, refused requests, stuck hardware, cancellation, removal at each of 1251 accesses |
| [T3](src/proofs.rs) | 5 Kani harnesses: AUX header and outcome, drive codes, working lanes, rounding |

The model checks the PLL divider, lane order, drive codes and pattern on the
wire against what the receiver was told, and decodes the stream's raster. It
does not simulate symbols. The futures of `start`, `probe`, `read_edid`,
`train`, `start_video`, `maintain` and `stop` use 472, 1208, 952, 1600,
1616, 1472 and 456 bytes in a debug x86-64 build with `ZeroMmio` and
`NopHal`.

## Known gaps

* Multi-stream, the second stream, DSC, audio and secondary data
  packets (HDR metadata, VSC colorimetry).
* YCbCr formats, spread spectrum, DP 2.x rates, repeater capabilities,
  eDP, DDC/CI (each I2C transaction ends with STOP).
* HDCP 1.x. HDCP 2.2 is in [`halos-qcom-hdcp`](../qcom-hdcp/).
* Compliance test patterns.
* PHYs below version 6 return `Unsupported`. Only the 3 nm PLL is described.

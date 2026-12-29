# halos-mdss-panel

## Scope and Linux files

Display panels with Qualcomm Mobile Display Subsystem command sets.
Follows [dsi_panel.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/display/msm/dsi/dsi_panel.c)
for the seven-byte packet header, transfer flags, waits, initialization,
CABC, status reads and shutdown. NT36672C and ILI7807S are examples of
controllers that accept this format. Supply the matching command data
from the platform description at runtime.

## Integration

Use `Config::new` with on and off sets. Add reset levels, page selects,
masked ESD reads, optional CABC sets and a first-light delay.
`Controller::new` validates every set. Commands preserve the MDSS batch
boundaries within a set. The last command, requests for acknowledgment
and commands with a settling delay also close the current batch.

1. For managed power, supply `power::Power` with a logical reset line,
   reset intervals, and a `regulator::sequence::Sequence` of level votes.
   Quiesce shared touch users. Call `pre_prepare` to raise bias on cold
   start or assert reset on retained wake. Put the host in LP11, then
   call `prepare` with the panel and a configured `gpio::Output`. Use
   a nonempty reset table ending in deassertion. Signal touch afterwards.
   With external power use `reset`, `reset_output` or `prepared`.
   For live handoff, take exclusive ownership of the existing path.
   Keep its clocks, supplies, votes and scanout mappings live. Use
   `Sequence::adopt` for matching regulator votes. Check WLED with
   `handoff` and the PHY, DSI host and SDE with their respective
   `adopt` methods before calling the panel's `handoff`. This accepts
   the caller's assertion that the panel finished initialization.
   Retain the original scanout buffer until replacement completes or
   the source drains, including after a rejected takeover.
2. `enable_link` preflights the link and any DSC PPS before sending
   initialization, then uploads the PPS in LP mode. Supply a host with
   room for 128 bytes if using DSC. `enable` alone leaves PPS to the
   caller. Start video before `post_enable` and use `prepare_light`
   before enabling external WLED. `brightness` requires DCS support.
3. Schedule `check` between mode changes. It tries to restore the
   status page after an error unless the display is gone. A failed
   check requires recovery. Stop the backlight before `pre_disable`,
   stop video and call `disable` while the link is still usable.
4. After successful sleep use `unprepare_panel` with `Retention::Keep` only if
   the display and touch controller can both retain power. On shutdown,
   ESD recovery or cancelled preparation, quiesce shared consumers,
   use `Retention::Off` and finish touch shutdown. Stop the link and
   PHY before `off` removes votes in reverse order. Recover failed
   providers before retrying an interrupted shutdown. Keep the same clock
   through recovery. `unprepare_panel` and both reset methods finish any
   outstanding command, pre-sleep `off_delay` or GPIO hold before changing
   reset. For external power or low-level `unprepare`, first recover the host and GPIO bus
   and call `settle_power`. A confirmed transfer retains its deadline.
   After an unconfirmed one, wait the full interval starting at recovery.

Use `Set::send_with` or `Command::execute_with` with a persistent
`dsi::Dwell` guard for standalone programs subject to cancellation.

## OnePlus 15 panels

The phone `infiniti` lists `AD296_P_3_A0020_dsc_cmd` and
`AA601_P_7_A0020_dsc_cmd` as first and second source. The bootloader names
the fitted one on the kernel command line. Both are command-mode panels
and use the newer descriptors, `Dialect::Batch`: flag 6 keeps a batch open
and flag 5 sends a packet between two frames. Pages open with
`ff 5a a5 page`. Take the tables from the device tree at run time. Send
refresh rate, high brightness and always-on programs with `apply`.
`dcs_light` with a maximum of 0xffe sets the brightness, most significant
byte first. The status read is register 0x0a with 0x9c as the answer.

The initialization, sleep, refresh rate, high brightness and always-on
programs of both panels at 60, 90, 120, 144 and 165 Hz pass the optional
table test, 23 to 54 programs per panel and rate. They are not part of
this repository. Programs that select a page for a status read leave it
selected, so send the default page program afterwards.

## Backlight mapping

`backlight::Curve` takes the normal and peak brightness/level pairs
from the caller. The request is clipped to both maxima and the thermal
cap before normal or extended interpolation. Levels are then attenuated
by `BL_SCALE` and `SV_BL_SCALE` with separate truncation. `Scale::FULL`
leaves the result unchanged. Supply measured endpoints with a monotonic
response. The nonlinear correction is capped at the configured peak.

For an external WLED, call `prepare_level` after `post_enable` and
forward the result to the WLED controller. The first nonzero output
after each reset waits for `Config::light_delay`. Cancelling that wait
preserves it for retry. If ESD detection has failed, request zero on
the WLED directly before removing bias. An internal DCS client can use
the same conversion followed by `brightness`. The controller-specific
floor and any additional supply limits apply downstream.

The mapping follows
[sde_connector.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/display/msm/sde/sde_connector.c),
[interpolate](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/display/oplus/oplus_display_private_api.c)
and [dsi_display_set_backlight](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/display/msm/dsi/dsi_display.c).

## Verification and gaps

T1 descriptor truncation and big-endian lengths. T2 simulated
panel pages, power, reset, status failures, DCS brightness and CABC.
The stack test combines the QPNP pin, LCDB and WLED over SPMI with
the D-PHY, PLL, DSI, SDE and display models. It covers DSC, batched
writes during video, porch changes at 90, 60 and 45 Hz, clipped and
scaled WLED levels, retained wake and ESD recovery. A live takeover
test verifies that the host, PHY and SDE issue no register writes and
the panel receives no commands during adoption. It checks visible
pixels and backlight after a refresh change, then sleeps the panel.
Removal and audit sweeps exercise 170 host and 258 PMIC accesses.
T3 proofs cover length, masks and scaling. Twenty-seven tests include
the optional external-table regression. Four Kani harnesses. Debug x86-64
Send futures over the FIFO host measure 1072 bytes for enable, 1272 for
enable_link, 1096 for disable, 1032 for CABC, 1160 for check and
144 for prepare_level.
Pre-prepare with a model supply measures 304. Criterion builds table
validation and single descriptor decoding. The demo is `mdss_panel_wasm_demo`.

A directory with a file `paged-5aa5` holds a OnePlus 15 panel. Its other
`*-command` files are sent one after another while the panel runs.

Set `MDSS_PANEL_TABLES` to a platform search path of directories with
raw binary on, off and four CABC command properties, e.g. `on-command`
and `cabc-ui-command`. Add an empty `.hs` sibling for each CABC set
sent at high speed. An ILI set also supplies `ili-read-on-command`
and `ili-read-off-command`. The integration test accepts the 49,
185 and 193 packet init sequences from these
[LineageOS panel descriptions](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/arch/arm64/boot/dts/vendor/dre/display).
Each status descriptor reads at most 64 bytes. No on-device tests,
broadcast split links or command-table extraction in the driver.

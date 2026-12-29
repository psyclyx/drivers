# halos-exynos-dsim

Samsung DSIM link and D-PHY for the CAL 9865 generation. The sequence
and timing data follow
[dsim_reg.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/samsung/cal_9865/dsim_reg.c)
and [exynos_drm_dsim.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/display/samsung/exynos_drm_dsim.c).

## Integration

Supply DSIM, PHY, bias and DISP SYSREG apertures, a DSI link and either
explicit P/M/S/K or the input reference frequency. Use `adopt` for a
matching firmware configuration, or `stop` to take over a live link.
`configure` and `start` perform cold startup. Panel commands go through
`dsi::Client`. Packet-go can hold up to 32 headers and 2048 payload bytes.
A read accepts up to 252 bytes and sends SET_MAXIMUM_RETURN automatically.

Use `irq_handle` for frame and TE notifications. Call `poll` to complete
a submitted transfer or use the bounded async wrapper. Quiesce scanout
before reprogramming display timing. Use `hop` and `finish_hop` for an
M/K change that preserves lane timings and the clock dividers. `reclock`
restarts the PHY for a wider change. Coordinate the panel's matching
frequency update outside the host. The caller manages shared clocks,
power, reset window exclusion and the synchronization of paired links.

The interrupt selection is saved across ULPS. Changes while gated are
deferred until startup. The host checks the writable mask and HS request
before publishing a running link. The frame interrupt owner must stop
touching registers before clock or power removal. Quiesce it and retry
`recover` after a cancelled command-engine reset. For an interrupted
start, stop, suspend or resume keep power available and call `stop`
before reconfiguring. This finishes an interrupted MARK1 wake interval.
Reconfiguration exits any remaining lane sleep before enabling transfers.
Normal stop waits for video idle before shutting down HS. ULPS waits
for idle after entering lane sleep, as in CAL.

## Verification and limits

[T1 properties](tests/prop.rs) cover PLL rates, escape clocks and DSC.
[T2 model tests](tests/) cover PHY transitions and packet completion.
[T3 Kani proofs](src/proofs.rs) cover timing bins and FIFO words.

| Component | Evidence |
| --- | --- |
| PHY | 243 characterized timing entries, PLL rate and escape clock property tests, ready and timeout injection |
| Timing | DSC slice alignment, partial update, video and command modes, TE guard and arbitrary input tests |
| Commands | Batching, short and long replies, error reports, all-ones payload, IRQ ownership and function reset |
| [Register coverage](tests/audit.rs) | The combined model map covers the link, D-PHY, bias and system registers in the trace |
| Lifecycle | Handoff, ULPS, PLL restart and shadow update, cancelled transitions, lost IRQ enables and removal at all 458 MMIO access points |
| Proofs | Kani for PHY index, compressed width and FIFO word |

Twenty-four tests. Debug x86-64 Send futures use 584 bytes for configure,
416 for start, 432 for read, 536 for suspend and stop, 584 for resume,
952 for reclock and 416 for recover. Criterion covers timing, PLL and
payload packing. `Host::with_config` selects the initial revision and
suppressed event.
A WASI example reads back brightness and exercises ULPS. The model
validates register and packet behavior. Analog tuning, PHY skew and
vblank alignment require physical hardware.

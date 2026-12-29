# halos-dsi

MIPI DSI link timings, DCS and generic message construction, packet
headers, checksum and response handling. Based on Linux
`drivers/gpu/drm/drm_mipi_dsi.c`, `include/video/mipi_display.h` and
`sun6i_mipi_dsi.c`. The shared `mipi` integrity codec provides 24-bit
header parity and the payload CRC. Reuses `fb::Mode` and `dsc::Config` to check
timing and compression geometry. The active rate is a lower bound.
Hosts must also account for link overhead and blanking requirements.
`Link::active_clocks` counts RGB interface cycles for active data.
`Link::with_vfp_refresh` changes only the vertical front porch at
fixed pixel clock following `dsi_display_dfps_calc_front_porch`.
Choose rates supported by the receiver and derive each from the base mode.

`Window::new` translates a half-open framebuffer rectangle into DCS
column and page commands. For an active update `Link::window` checks
bounds, command mode and DSC slice coverage. After `Client::window`,
configure the host and scanout for that region before triggering a
frame. Restore both coordinates on a partial failure.

`Dwell` tracks reset pulses, pre-sleep holds and post-command delays for one serialized
panel. It closes the packet batch before a delay. Keep the guard across
cancellation, quiesce the transport and call `settle` on the same clock
before changing power. An unconfirmed transfer requires a full wait from
recovery. A confirmed transfer keeps its deadline. These rules follow
the minimum intervals in Linux `dsi_panel_tx_cmd_set` and `cm4_disable`.

`handoff::Setup` shares register calculations between a stopped display
path and read-only takeover. Supply ordinary, non-destructive registers
and mask comparisons to the stable fields. Use `transient` for intermediate
values that must be skipped entirely on takeover. The caller owns the
live clocks and mappings and checks frame and interrupt state separately.

Eighteen tests. T1 checks ECC against the parity columns, CRC, byte counts,
lane permutations, variable refresh and display bandwidth. Five T3 Kani
harnesses check channel encoding, porch adjustment, lane masks,
window coordinates and
single-bit response rejection. T2 uses
`halos-dsi-model` for DCS state, maximum return sizes, malformed requests
and injected failures. Read and write Send futures over the ideal host
are 56 bytes each on debug x86-64. A timed transfer is 336 bytes.
The WASI example reads brightness
back over DCS.

D-PHY signaling, FIFO limits, link timing and IRQs belong to the host.
No C-PHY, multi-link synchronization, embedded clocks or video codecs.

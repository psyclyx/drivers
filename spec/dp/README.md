# halos-dp (`dp`)

Pure DisplayPort codecs for a single-stream 8b/10b link. See Linux
`include/drm/display/drm_dp.h`, `include/linux/usb/typec_dp.h` and
`drivers/gpu/drm/display/drm_dp_helper.c`.

* `aux` constructs and parses one native or I²C-over-AUX request header.
  It distinguishes native and tunneled replies, retains MOT and supports
  address-only I²C operations. The transport owns splitting and retries.
* `dpcd` names receiver registers. `Sink` parses the base or extended
  capability block. `Link` intersects rate, lane count, spread spectrum,
  framing and FEC support, computes the payload ceiling and enumerates
  lower combinations. Policy owns extra margins and reserved bandwidth.
* `Status` checks only active lanes and clamps illegal adjustment pairs
  to the analog drive budget. `Drive` enforces the legal combinations
  used to index PHY tables. `Pattern` includes the scrambling bit.
* `hdcp` names native protection windows and decodes version-specific
  sink capabilities, readiness, link failure and repeater topology.
  The trusted endpoint makes all authentication decisions.
* `alt` decodes DP Status and HBR3-compatible source, sink and active
  cable pin masks, selects from pin assignments C through F in
  caller preference order and produces an 8b/10b DP sink Configure VDO.
  USB PD communication and mode transitions are external.

AUX headers, drive ranges, fallback order, topology extents and pin masks
are T3 with five Kani harnesses. Nine protocol tests and four properties cover round trips, fields,
revision gating, boundary lengths and bandwidth. The crate passes the scoped T0 checks for
clippy, no_std, bare metal, wasm32 and rustdoc.

The crate excludes UHBR, MST sideband, LTTPR training, eDP-specific
rates and active cable negotiation. It contains no I/O or register map.

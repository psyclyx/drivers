# halos-bolero

## Scope and sources

Digital receive, transmit and voice activation macros in Qualcomm Bolero
2.0 and 2.1 and in LPASS CDC 2.8 of SM8850. Stable fields eligible for readback follow
[bolero-cdc-tables.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/bolero-cdc-tables.c).
The register windows and ID checks follow
[bolero-cdc-registers.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/bolero-cdc-registers.h) and [bolero-cdc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/bolero-cdc.c).
Clock acquisition, frame generation and source migration follow
[bolero-clk-rsc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/bolero-clk-rsc.c) and
[upstream lpass-va-macro.c](https://github.com/torvalds/linux/tree/97d73c8251226cf27cc6656b4c542869bb8c69fa/sound/soc/codecs/lpass-va-macro.c).
The path sequences come from [rx-macro.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/rx-macro.c),
[tx-macro.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/tx-macro.c) and [va-macro.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/bolero/va-macro.c).

LPASS CDC 2.8 is an extension of this crate, not a new one. It keeps the
root, macro and path register windows of Bolero 2.x, so most sequences run
unchanged. `Version` selects what differs, from `asoc/codecs/lpass-cdc` in
the SM8850 `audio-kernel` tree (`lpass-cdc.c`, `lpass-cdc-clk-rsc.c`,
`lpass-cdc-rx-macro.c`, `lpass-cdc-tx-macro.c`, `lpass-cdc-va-macro.c`,
`lpass-cdc-wsa2-macro.c`):

| | 2.0 | 2.1 | 2.8 |
| --- | --- | --- | --- |
| Decimators TX, VA | 8, 4 | 4, 2 | 8, 4 |
| Interpolator stride | 0x80 | 0x80 | 0xc0 |
| Compander stride | 0x40 | 0x40 | 0x60, with zone levels |
| Receive clocks | RX and NPL | RX and NPL | RX and RX-TX, no NPL |
| Adaptive capture block | - | - | one per TX decimator |
| Pulse code headphones | - | - | yes |
| Limiter battery current decode | - | - | yes |
| Haptic link clocks (WSA2) | - | - | yes |

Native clocks still need the receive mux. A request for a 2.8 resource on an
older codec returns `Unsupported::Extension`.

## Layout and ownership

- `regs` describes the logical byte registers. `Windows` maps each
  macro independently, with an optional receive clock mux. AHB accesses
  use the low octet of a dword. A returned dword of all ones indicates
  removal. An octet of all ones is valid.
- `ctrl` owns the hardware votes, version checks and startup register
  values. Supply an unused `lpass_clock` slot and use that same slot
  for all operations. Hardware votes cover register access while
  running. An independent client can hold its own vote for pin control.
- `clock` combines active paths and link requests. Bring up the LPASS
  service, choose pad states and supply clock frequencies before
  starting. Native 44.1 kHz multiples can switch from TX to a dedicated
  receive clock. The voice core yields to TX when the latter is in use.
  `frame_sync` selects ownership of the shared VA frame generator.
- Keep the SoundWire links active while their managers are in use.
  The digital codec handles LPASS gates and the initial host reset.
  The managers own their data ports. For a shared capture manager
  on the VA macro, `capture_link` accepts both TX and VA requests.
  A TX-hosted manager requires the TX source.
- For a link using [LPI pins](../../platform/lpass-lpi), bind its
  `codec::Group` and keep a hardware vote through every pad access.
  Select active pads before requesting the link and select sleep after
  releasing its clocks. Arm the local wake gates for a wake-capable
  capture link. Keep the receive gates disabled. On a retained wake,
  restore the codec hardware vote, activate the capture pads and
  restart that link before dispatching events. The dual-manager
  integration test exercises this order with both LPI and TLMM.
- For runtime retention put all idle managers in clock stop mode
  zero. Release the digital links and call `suspend` to withdraw the
  idle hardware votes. Keep retention power for those devices and
  any analog accessory detector. Before servicing a wake event call
  `resume` to reacquire the votes and check both the codec revision
  and TX0 setup, along with any configured PMIC decoder. Restore the selected links, then collect manager
  interrupts, restore SCP masks and dispatch analog events. These
  checks detect a reset or revision change. They cannot verify each
  retained register. After power loss use `offline` and restart.
- `capture` supports eight TX and four VA decimators on 2.0, four TX
  and two VA on 2.1, and as on 2.0 again on 2.8. Each can select a local digital microphone or a
  SoundWire input. The fastest active consumer determines the local
  divider of each microphone pair. Set `hold` for sources requiring a
  downstream WCD ADC hold release. The returned `Progress` replaces
  two delayed work queues per decimator. Call `advance` at the earliest
  deadline, release the requested ADC holds in the external codec,
  map them back to zero-based input bits and call `acknowledge_hold`.
  Preserve the next deadline even while waiting on an ADC release.
  For a headset microphone select the SoundWire button current source
  channel in `Capture::bcs`. Use `headset_ready(false)` during slow
  insertion detection and on removal. Reenable it after confirming a
  usable headset. The driver verifies the selector and the source gate.
- `playback` handles the six receive inputs, three main and secondary
  mixers, dedicated fractional rates, class H, headphone idle detection,
  companding, second harmonic correction, earpiece routing, soft clip
  and battery limiting. The group 1 interrupt decoder follows the
  vendor MC_PPID1 write to CFG1. Select only the decoder in use.
  `set_gsm_mode` toggles GSM burst handling while preserving the
  limiter and clip settings. `gsm_mode` reads the hardware selection.
  Playback starts muted. Unmute after the analog PA is ready, and
  mute before shutting it down. `protect` applies the low-impedance
  ceiling while preserving lower caller gains. Both mixer gains,
  the half-step and each mute gate have readback checks. Unmuting
  rechecks the active clocks, gains and any auxiliary limiter table.
  If `playback_pending` is true after a write error, the driver has
  attempted to mute both branches. Keep the PA off. `playing` reports
  the last requested settings, and a false mute flag means silence is
  unconfirmed. Retry `mute(ch, true)` to confirm both gates and apply
  the requested protection and gains. The channel rejects unmuting
  and new gain changes until recovery succeeds. Stop it or reset the
  codec on a persistent error. Use `offline` after removal or reset.
- `filter` provides two five-band sidetone filters with independent
  four-input mixers, signed 30-bit coefficient RAM, sample rate
  converter sharing and three echo streams. Program filters before
  selecting them. Active routes hold their upstream digital paths
  until released.
- `dma` reports the active codec DMA channel masks, sample rates and
  widths to the caller. With paths muted, ask `receive_dma` to
  check the proposed format for one group of RX inputs. Both
  mixer branches and direct IIR inputs participate. Supply a mask
  of decimator indices to `capture_dma` for each TX or VA interface.
  Use `echo_dma` for the independent echo references. Configure
  the DSP port with the matching channel mask and population count.
  Recheck the affected groups after every route change.
- On normal shutdown release echo, playback, filter and capture paths,
  stop the managers, release links and call `stop`. On service loss,
  failed transactions or cancelled clock changes call `offline`,
  reset the provider and clock manager, then restart all owners and
  recreate routes. A live clock change cannot be replayed blindly.
  The [duplex integration test](tests/links.rs) retires old link IRQs,
  holds the analog reset line, keeps capture buffers pinned until the DSP
  stops, restores LPI groups and reopens both paths with fresh AFE votes.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Input mapping, clock votes, rates, gain and coefficients | T1/T3 | four property tests and ten Kani harnesses |
| Digital codec | T2 | Strict power and source model, delayed startup, ADC holds, cancellation, SSR, revision, codec DMA formats and conflict tests |
| Analog codec integration | T2 | Two SWRM hosts and WCD937x, per-signal channel maps, ADC hold release, automatic impedance limit, transient overcurrent, dual clock stop, LPI groups, TLMM gate confirmation, switch wake with IRQ dispatch, stale manager and codec snapshot rejection and teardown |
| DSP integration | T2 | Simultaneous codec DMA through AFE, ADM routing and ASM PCM rings, completed playback and capture, LPASS restart with a pending read and recovery of both directions |
| Speaker route | T2 | Live headset-to-AUX route switch with the same AFE DMA, WCD937x watchdog, SIA8109 one-wire enable through TLMM, I²C profile verification, drift and recovery |
| Output recovery | T2 | Lost writes to either mixer, silent gain drift, PMIC decoder loss, limiter table, both BCS transitions, gate and gain recovery |
| Device loss | T2 | Both register maps audited for fences and sync, removal at all 328 MMIO and 40 clock service operations |
| LPASS CDC 2.8 | T2 | Ten tests: revision and clock ownership, refusal on older codecs, strides and zones, adaptive capture, pulse code headphones, limiter decode, haptic link, map and fence audit, removal at every access |

51 tests passed natively. The 41 for Bolero 2.x also passed under Miri
with four property cases before the 2.8 extension.
The WASI example runs simultaneous voice and TX
capture with a shared microphone pair. Criterion compiles route and
channel mapping benchmarks. No benchmark measurements.

x86-64 debug `Send` future sizes in bytes, with `NopHal`, windowed
`ZeroMmio` and the LPASS clock model.

| Operation | Bytes |
| --- | ---: |
| start | 472 |
| receive_link | 520 |
| capture_link | 520 |
| record | 608 |
| stop_recording | 616 |
| suspend, resume | 352 each |
| stop | 352 |

## Known gaps

No silicon or acoustic measurements. The model covers register state,
timing and resource ownership. It does not process audio samples.
The host supplies mappings, routing policy, frequency assignments, the
microphone and PMIC connections, analog event delivery, and DSP streams.
This implementation covers TX, RX and VA. Of the WSA2 macro it runs only the
clocks and frame generator of the haptic SoundWire link. It omits the separate
WSA speaker macros, the 2.8 receive FIR filter, the PCM haptics path of WSA2,
pre-2.0 clocking, proprietary ANC tuning, DSD and DSP
calibration databases.

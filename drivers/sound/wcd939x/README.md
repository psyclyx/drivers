# halos-wcd939x

Qualcomm WCD9395 headset codec on two SoundWire links: headphones, earpiece,
four analog converters, eight digital microphones, four microphone supplies
and the headset plug with its buttons.

Status: model-only. Sources: OnePlus SM8850 modules `68e2422e`
`qcom/opensource/audio-kernel/asoc/codecs/wcd939x/{wcd939x.c,wcd939x-mbhc.c,wcd939x-registers.h,wcd939x-regmap.c}`,
`asoc/codecs/{wcd-clsh.c,wcd-mbhc-v2.c,wcd-mbhc-adc.c}`, and mainline
`sound/soc/codecs/{wcd939x.c,wcd939x-sdw.c}`.

## Why a new crate

The analog block from `0x3001` to `0x30f0`, the headset block and the class H
sequences are those of [wcd937x](../wcd937x). Everything around them differs:

- The codec has its own digital receive half (from `0x3500`) with
  interpolators, companders and crosstalk cancellation, and takes the
  headphone samples as pulse code on port 6.
- There is a fourth converter and a fourth microphone supply. The converter
  modes moved from the analog registers to digital ones.
- The order of every playback and capture step changed, and there is no
  auxiliary output.

As a variant of `wcd937x` this would have changed the array sizes and enums
of its public interface, which the Holi phones use. The two crates share no
code. A headset sequence that is the same in both is marked in the source by
the shared Linux function it follows.

## Layout

- `ctrl` resets and identifies the die, applies the initial settings and
  tracks both links. `irq` acknowledges alerts and stops the amplifiers on
  a fault.
- `route` fixes the port and channel of every signal and checks the caller's
  schedule against it.
- `playback` and `supply` run headphones or earpiece in eight power modes.
  `capture` runs converters and digital microphones. `bias` arbitrates the
  microphone supplies between recording, headset and other users.
- `headset` classifies the plug on the USB-C connector and reads buttons.

## Use on this phone

The codec is the WCD9395 variant. All four supplies are 2700 mV and
`qcom,wcd-disable-legacy-surge` is set, so use
`Config { surge: false, ..Config::new([2700; 4]) }`.

1. Enable the static rails and pulse the reset with `reset`.
2. Start the receive and transmit SoundWire managers of
   [qcom-swr](../qcom-swr) behind [bolero](../bolero). Discover
   `wcd939x-rx-slave` (`0x01170224`) and `wcd939x-tx-slave` (`0x01170223`).
3. `start` with both numbers, then `bind_links`.
4. For playback, configure the macro muted, enable the external buck, build
   a schedule with `Signals::binding` for each signal of
   `Playback::signals`, then `play`. Unmute after it returns.
5. For recording, do the same with `Capture::signals` and `record`.
6. On an alert run `interrupts`, mute, and pass the snapshot to `protect`,
   then to `buttons`.
7. Stop both directions, `disarm_headset` and `stop` before power down. After
   a DSP restart, `offline`, `reset` and start again.

### Analog headset

The board sets `qcom,msm-mbhc-usbc-audio-supported`. The codec sees no switch
contact. The Type-C driver reports the audio accessory instead:

1. `arm_headset` once, with `mic_mv: [112, 2600]`, `reference_mv: 2700` and
   the calibrated button levels.
2. On an audio accessory, connect the pins with the WCD939x USB switch, a
   separate I²C device, then call `connect`.
3. On `Jack::Reversed`, turn microphone and ground around in the switch and
   call `connect` again.
4. On removal, mute, stop playback and call `disconnect`, then release the
   switch.

The switch has a power mode that follows the codec: high-fidelity headphone
modes and recording on converter two need its full mode. Its driver takes
that request from the caller.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Voltages, masks, revision, capture pins and rates, ports, buttons | T1/T3 | Seven Kani harnesses |
| Startup, playback, capture, supplies, alerts | T2 | Register sequences for all power modes and both stream kinds, against a model that counts amplifiers and supplies enabled without their prerequisites |
| Headset | T2 | Class limits, swapped contacts, buttons, shared supply, failed conversions, one property test |
| Physical manager | T2 | Codec behind the simulated qcom-swr MMIO manager with interrupts, sync and fence audits |
| Removal | T2 | All 811 transmit and 52 receive commands of a full session, and 546 manager MMIO accesses |

31 native tests. The WASI demo identifies the die, plays headphones and
stops. No benchmark measurements.

Debug x86-64 `Send` futures over the qcom-swr manager use 1176 bytes for
start, 1704 for play, 1408 for record, 1768 for connect and 1008 for
interrupts.

## Known gaps

- No silicon execution. The model checks digital order, not analog behavior.
- Headphone impedance is not measured. On this part the measurement also
  calibrates crosstalk and the linearity of the USB switch
  (`wcd939x_wcd_mbhc_calc_impedance`), across both drivers. `Crosstalk` takes
  a result from the caller.
- No moisture test or extension cable events. The vendor driver turns the
  moisture test off for USB-C.
- Not driven: the 2 V headphone mode (`qcom,hph-2p15v-mode`, not set on this
  board), DSD, the LDOH supply, headphone and earpiece at the same time.
- An overcurrent stops the amplifiers for good. There is no rearm.
- The left and right surge bits follow the interrupt table of the vendor
  driver. Its mask header has them the other way around. Both stop playback.
- Rails, the external buck and the USB switch belong to the caller.

# halos-qcom-hv-haptics

## Scope

The vibrator driver in PMIH010x (HAP530_HV) as used by the OnePlus 15. It
plays a constant vibration or a waveform over SPMI, and an audio stream over
SoundWire. The sources are `drivers/input/misc/qcom-hv-haptics.c` and
`asoc/codecs/swr-haptics.c` of the SM8850 vendor kernel.

This is a new crate. `input/cs40l26` drives a vibrator amplifier with its own
firmware on I2C, and no other driver has this block. Block revisions other
than 5 are `Unsupported`.

## Integration

The pages are on the second SPMI bus. `Config` has the device tree
properties and the coil resistance, which the caller reads from
`hap_cfg_sdam` on the first bus.

**Constant vibration.** `vibrate`, then `halt` from a timer. `halt` waits for
the brake pattern.

**Waveform.** Enable the `fifo-empty` interrupt and call `play`, then call
`interrupt` with the same samples each time until it returns `Event::Done`.
`play` takes the voltage of the effect. On a low battery the caller passes a
lower one, as the vendor driver does with `qcom,vbat-low-fifo-vmax-mv`.

**Audio stream.** Call `Controller::open_link` before the SoundWire manager
enumerates, and again after a `vibrate` or `play`. Then for each stream use
`Link::prepare`, enable the data port, `Link::start`, and at the end
`Link::stop` and disable the port. Do not use `vibrate` or `play` during a
stream.

After an error or a dropped call `halt` ends the play. If the supply timed
out, use `stop` and `start`, which turn the block off and on.

## Differences from Linux

- A FIFO that reports full counts as 8192 samples. Its count field has 13
  bits, so Linux reads zero.
- Linux gives the memory size as 8912 bytes in one table and maps 8192. Here
  it is 8192.
- `halt` waits for the end of a play only if one was on.
- `start` turns the block on. Linux relies on the boot firmware for that
  until the first suspend.
- `prepare` returns the voltage code that the block reports. Linux logs it.

## Verification

Nine tests and two Kani harnesses, all model-only: nothing ran on the phone.
They cover both ways to play, waveforms of any length at any interrupt pace,
voltage limits, writes that do not latch, bus errors, a supply that never
settles, a drop after each transfer of five calls, a fault and a removal at
each SoundWire command, and removal at each of 861 accesses through the v8
arbiter with the fence and sync audits. Futures over the arbiter measure
1032 bytes for `play` and 1040 for `interrupt`.
`qcom_hv_haptics_wasm_demo` plays both ways.

## Known gaps

- Closed-loop and automatic brake with their calibration, and frequency
  tracking. The phone uses the open-loop brake and disables tracking.
- Measurement of the resonance frequency and coil resistance
  (`qcom,rt-imp-detect`). The caller passes both.
- Effects preloaded in pattern memory (`qcom,wf-fifo-preload`). They can be
  played with `play`.
- The V/I sense path of the block. `Link` only sets its gain.
- Changes of the 5 V clamp while running. It is read at `start`.
- The higher clamp of block revision 5.1.
- Calibration of the sample clock against the sleep clock. The block
  calibrates it by itself.

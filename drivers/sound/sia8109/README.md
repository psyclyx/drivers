# halos-sia8109

## Scope and Linux sources

SI-IN SIA8109 external analogue amplifier. The [Linux codec sources](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/audio/asoc/codecs/sia81xx)
are `sia81xx.c`, `sia81xx_regmap.c` and `sia8109_regs.[ch]`.
Both channels use the same register values. The playback and voice
images are identical. The receiver image has different AGC, boost,
class-D and limiter fields.

## Layout and integration

`wire` holds modes, scene images and boost selectors. `Scene::with_boost`
sets a different initial boost in the same profile write. `ctrl` owns a
client's state. Supply I²C and logical GPIO handles separately, with
enable either shared with OWI or on a second line. `start` generates
one to sixteen pulses, allowing a late train to restart after reset.
It settles, identifies the chip, programs the profile, applies excursion
filtering and verifies all fourteen registers. A combined startup error
triggers a power-down attempt. For external OWI generation use
`configure` after power stabilizes. `profile` returns the last verified
image. `verify` checks the identity and every register again after an
external power event. Restart on drift. Check the selector and audio levels
against the connected transducer before unmuting. Call `stop` on
shutdown or cancellation. The host controls the audio source.

On push-pull outputs with reliable immediate readback, use
`gpio::output::Checked(&mut bank)` for both power and shutdown.
Budget the extra pin access. The maximum inter-edge interval runs
from before the previous drive through completion of the current one.
It includes readback latency on both sides, so a slow or interrupted
read can invalidate the train. The minimum half-period starts only
after the preceding operation completes.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Pulse geometry, scenes and selector codes | T1/T3 | Three proptests, three Kani harnesses |
| Control | T2 | GPIO trace, shortened sleeps, delayed edge, delayed readback, lost write, NAK, wrong ID, power release and recovery |
| Adapter | T2 | GENI I²C and TLMM GPIO walkthrough, both probe audits and a removal sweep across 200 MMIO accesses |

The [Bolero duplex test](../bolero/tests/links.rs) also switches a live
stream from headphones to the WCD937x AUX output. The digital source
remains muted while the speaker amp is programmed. A changed register
profile forces a shutdown and retry before PCM transfer.

14 tests passed natively and under Miri with four property cases.
The WASI example programs a voice scene, changes boost and
turns the amplifier off. Debug x86-64 futures in bytes with GENI and
model GPIOs are 304 for `power_up`, 1352 for `start`, 1240 for
`configure`, 1200 for `set_boost`, 1216 for `verify` and 152 for `stop`. Criterion
benchmarks cover scene encoding and selector decoding. No measurements.

## Known gaps

The vendor's fourth boost label duplicates the first code. The driver
exposes only distinct register values. No other SIA variants, tuning
socket, optional external DSP algorithm or dynamic supply policy. The
GPIO timing requires a suitable platform clock and scheduler. The model
does not predict the analogue response. No hardware tests.

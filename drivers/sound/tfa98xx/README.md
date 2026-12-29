# halos-tfa98xx

Speaker amplifiers TFA986x, TFA9873 and TFA9874 on I²C: bring-up,
tuning profiles, status and the stored speaker resistance. This is a
new crate. The parts have their own state machine, bit field encoding
and tuning file, which no other amplifier crate here shares.

Status: model-only. Sources: OnePlus SM8850 modules `68e2422e`
`oplus/kernel/audio/codecs/tfa98xx-v6/{tfa98xx_v6.c,tfa_dsp_v6.c,tfa_container_v6.c,tfa_init_v6.c}`.

The low byte of the revision register selects the variant: `0x66`,
`0x73` or `0x74`. Other parts return `Unsupported`. They have an internal
DSP that this crate does not load.

## Use on this phone

Two amplifiers share I²C bus `a80000`: address `0x34` is channel 0 with
reset GPIO 2, address `0x35` is channel 1 with reset GPIO 160. Reset is
asserted low. Both play from the primary MI2S port, where the audio DSP
drives the clocks. The device tree does not name the exact part.

1. Enable `tfa9874_vdd`, then call `reset` and `probe` on each amplifier.
2. Parse the container and take the `Device` with the same address.
3. Take the MI2S bit clock (`q6apm::BitClock`) and start the DSP graph.
4. Call `start` with the profile that `Device::find` returns for the
   sample rate. Use `select` for a change of profile or volume step.
5. `stop` both before the clock goes away.

Speaker protection runs on the audio DSP. `Device::messages` and the
`calibration` module encode its messages. The caller sends them in the
module parameter that its audio data base names. The kernel of this
phone does not send them either: `OPLUS_FEATURE_TFA98XX_VI_FEEDBACK` is
not defined in its build files.

## Differences from Linux

| Behaviour | Linux | Here |
| --- | --- | --- |
| No bit clock at start | Ignored | Timeout, amplifier powered down |
| Wait for power-down state | Returns at once | Waits |
| State register while stopping a TFA986x | `0x1433` | `0x1203`, as elsewhere for this part |
| Internal DSP registers | Written | Not written, absent on these parts |
| Warm start with another profile | Extra power cycle | Profile written once |
| DSP message version | Compared with the DSP firmware | Left to the caller |

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Start, stop, profiles, alarms, recovery | T1, T2 | 12 model tests on three variants |
| Container and messages | T1 | 6 tests including a property test over edited files |
| Calibration | T1, T2 | 4 tests |
| Removal, fences, sync | T2 | Sweep over every access of the GENI I²C controller, two variants |
| Fields, identities, calibration, container bounds | T3 | 4 Kani harnesses |

## Known gaps

- Containers and calibration belong to the caller. Tests use a synthetic
  container. No vendor file was available to parse.
- No interrupt service. The phone does not wire the pin.
- The resistance measurement runs on the audio DSP. This crate only
  stores and encodes the result.
- Parts with an internal DSP are refused.

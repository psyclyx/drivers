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
drives the clocks.

The part is most likely a TFA9865 MN1A3, product `0x13a65` in
`tfa986x_specific`. The device tree does not say so. The evidence is the
stock tuning file `odm/firmware/tfa98xx.cnt` of version
CPH2745_17.0.2.301:

- Its type field is `3a65_08` and its patch is `TFA9865MN1A3_dummy.patch`.
- The patch header asks for revision `0x3a66`. The vendor driver takes no
  other for this file. `probe` reports the same value for this silicon.
- Both amplifiers have an entry of type 33 that holds `0x13a65`. The
  vendor driver does not know this type, so its meaning is a guess.

Trim bits in the part decide between N and MN silicon at `start`. Nobody
has read them from a phone yet.

1. Enable `tfa9874_vdd`, then call `reset` and `probe` on each amplifier.
2. Parse the container and take the `Device` with the same address.
3. Take the MI2S bit clock (`q6apm::BitClock`) and start the DSP graph.
4. Call `start` on both with the profile index that `Container::find`
   returns for the sample rate. The second amplifier has other names for
   its half: `speakerR`, and `powerdown.standby` for the earpiece. Use `select` for a change of profile or volume step.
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
| DSP message version | Compared with the DSP firmware | Not compared or reported |
| Revision in the patch header | A mismatch stops the start | Not compared |
| Profile named `.standby` | Meant to power down, but ends amplifying | Powered down |

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Start, stop, profiles, alarms, recovery | T1, T2 | 14 model tests on three variants |
| Container and messages | T1 | 8 tests including a property test over edited files, and the stock file |
| Calibration | T1, T2 | 4 tests |
| Removal, fences, sync | T2 | Sweep over every access of the GENI I²C controller, two variants |
| Fields, identities, calibration, container bounds | T3 | 4 Kani harnesses |

### The stock tuning file

`TFA98XX_CNT=<path> cargo test -p halos-tfa98xx --test container vendor_file -- --nocapture`
prints what a file decodes to. Without the variable the test does nothing,
and no part of the file is in this repository. The output for the stock
file was compared with a second decoder, written from the structures in
`tfa98xx_parameters.h`. They agree on:

- the header, the size and the checksum;
- amplifiers `0x34` and `0x35`, each with 46 fields and 8 profiles;
- every profile entry, and the seven messages of `calibrate.cal`;
- the sample rate. No entry sets one, so every profile runs at 48 kHz and
  `find` returns `None` for the other eight rates.

Every profile also starts and changes on the model of a TFA9865 MN1A3.
Types 29 and 33 are the only entries without a meaning here. The vendor
driver ignores them as well. The file has no volume steps, speaker model,
DRC file, register entries or filters, so those decoders have only seen
synthetic input.

## Known gaps

- Containers and calibration belong to the caller.
- No interrupt service. The phone does not wire the pin.
- The resistance measurement runs on the audio DSP. This crate only
  stores and encodes the result.
- Parts with an internal DSP are refused.

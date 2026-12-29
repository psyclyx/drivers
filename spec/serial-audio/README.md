# halos-serial-audio

Checked geometry for one serial audio pin group. Clock phase and polarity
follow Linux [soc-dai.h](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/include/sound/soc-dai.h).
The slot bitmap follows
[snd_soc_dai_set_tdm_slot](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/sound/soc/soc-dai.c) and
the clock calculation follows
[snd_soc_tdm_params_to_bclk](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/sound/soc/soc-utils.c).

Use `Frame::new` with physical slot count and width to include idle slots
and padding in the bit clock. I²S has two slots. DSP A and DSP B use
one-bit sync with a one-bit or zero-bit data delay respectively. Explicit
slot or long sync and a delay through two bit clocks are also accepted.
The implementation covers 1–64 slots of 1–64 bits with a 32-bit frequency
in Hz. Device drivers further restrict these ranges.

Use `Link::check` before enabling a shared pin group. The controller sends
on one data line and receives on a separate return line. The check needs
every physically connected participant, including inactive outputs that
drive a constant level. Slot sharing on transmit requires high impedance
outside the allocated slots. The caller declares pin behavior during
both transfers and transitions. Each participant must either consume or
generate both clocks. An external clock source can supply both.

`Frame::read` and `write` access signed 1–32 bit samples in a packed
MSB-first data frame. The first bit of storage is the first sample bit.
These methods omit the phase shift between sample data and frame sync.
They do not represent CPU PCM storage, generate clocks, or model signal
integrity. Drivers and firmware retain responsibility for the hardware.

Nine native tests include arbitrary bit alignments and channel layouts.
Six Kani proofs cover size and overflow, slot isolation, clock geometry,
contention, sign extension and padding.

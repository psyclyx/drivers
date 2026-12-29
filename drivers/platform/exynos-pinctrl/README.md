# halos-exynos-pinctrl

## Scope and Linux files

Tensor G4 (Zuma Pro) pin banks and external interrupts. The 13 groups,
58 banks and 206 positions follow the Zuma Pro tables in
[`pinctrl-gs.c`](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/pinctrl/gs/pinctrl-gs.c).
`pinctrl-samsung.c` supplies the mux, GPIO and power down fields.
`pinctrl-exynos.{c,h}` supply the interrupt service path, filter
layout, trigger and wake numbering.

## Integration

Use `Group::at` with a pinctrl resource, then `Group::named` with
a bank name and pin number. Save and restore per pad. One exclusive
writer per controller avoids races across shared registers. Configure
input before enabling an interrupt. Read the group service register
for ordinary GPIO interrupts. Dispatch individual wake lines from
the GIC. Acknowledge only the pending bit on each active pin.

Use `apply` with `Settings` when firmware describes only some fields.
A pull-only change keeps the current function, drive, interrupt mask and
pending bits. `Mode::Latched` selects output with the existing hardware
latch. Use `Mode::Output` to preload a known level. `Mode::Interrupt`
selects EINT and leaves the line masked until `interrupt`. Use `matches`
to read back just the requested fields without acknowledging events.
Configuration changes verify ordinary register fields in place.
`Fault::Readback` reports the rejected register offset. The data register
can still sample the external input during latch preload. Use
`gpio::Line::output_checked` for immediate, readable push-pull outputs.
For sideband signals, pass `gpio::output::Checked` wrapped in
`gpio::output::Local` to `gpio::mux::Mux::sync`, then `refresh` and
resynchronize after the bank loses power.

Type 7 always-on banks have no power down fields. Check
`Group::has_sleep` when importing settings. The driver rejects a request
that includes unsupported fields before changing any active pins.

For bidirectional buses, configure both pads as GPIOs first. Then use
`gpio::Direction::set_direction` to release or drive the line without
changing the bias and drive strength. The output latch is loaded before
switching from input to output. Alternate and interrupt functions are
rejected.

Use `IrqHandle::level` to sample a configured input while the main
controller is driving another line. It reads the physical level and
leaves edge and level IRQ status intact. Keep one acknowledger for
each interrupt and retain the bank's power vote while using the handle.

## System sleep

With the parent IRQs quiesced, reserve one `suspend::Image` per bank and
call `Retention::suspend` before cutting clocks. It selects analog filtering
on the always-on lines and retains the interrupt and pad registers lost
during power collapse. After restoring power, sample the PMU's effective
mask and use `pending` before `resume` and IRQ dispatch. Keep the same image
until restoration succeeds, including after an aborted suspend.
Call `resume_checked` with selected push-pull output pins to confirm
their levels before restoring that bank's interrupt mask. A retry uses
the original image and leaves pending interrupts intact.

Bank gpa7 straddles two mask words. Each pin is resolved against its own
word. The driver preserves unused bytes in short filter banks and restores
the original width and enable settings. Linux writes a default digital
filter on resume. Neither transition acknowledges a pending bit. The five
GSA controllers have no AP suspend callbacks. The custom lines starting
at EINT192 have no bit in the normal PMU mask.

## Verification and gaps

T1 tests check register fields and the bank map. T2 simulation covers
interrupt reassertion, per-pad restore, output and power down, fully
populated EINT banks, power collapse and fault recovery. Both probe
audits run with removal swept over 126 pad accesses and 246 suspend
accesses. `tests/wake.rs` connects PMU, pin and mailbox models and checks
wake reporting before IRQ dispatch. T3 proofs cover SVC decoding, field
isolation, sparse request validation, filter masks and line placement.
Twenty-one tests and six Kani harnesses. All operations are synchronous. Criterion builds level
read and register field benchmarks. The WASI demo exercises a power key.

The model injects already filtered levels. The caller supplies the
pin function assignment, clocks and domain access, including the GSA
groups. Parent PMU wake masks, debounce timing and GIC dispatch remain
with the platform. No testing on a physical Pixel.

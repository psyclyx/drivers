# halos-touch-power

Touchscreen GPIO, IRQ and regulator sequencing. A single
`touch::power::Session` drives one `touch::power::Panel` while this
driver supplies its `Platform`. The same adapter works with a TLMM
bank and with separate Exynos banks for attention and reset.

## Integration

Create a `Controller` with pin identities, logical polarities, trigger,
optional reset pulse and an ordered list of `Rail` controls. Each
`Source::Vote` consumes the next `regulator::Level` provider. Each
`Source::Gate` drives an output. For a shared PMIC supply use a distinct
`regulator::shared::Port` per client. Configure electrical limits, pad
settings and output directions in the host. Pass these providers, their
transport and two callbacks to `Controller::port`. The pin selector
can reconfigure the borrowed bank. The drain callback synchronizes
IRQ handlers and any queued work after masking. It must be safe to
run while this worker has exclusive access.

For readable push-pull gates and resets, pass `gpio::output::Checked`
around the GPIO bank or just its side of `gpio::output::Pair`. It checks
each write before starting a hold or settle delay and forwards IRQ
operations to the bank. Leave open-drain or slowly settling pins unwrapped.

Use `Session::start`, `suspend`, `resume` and `stop` with that port.
A hardware reset pulse runs only when requested by the panel.
For a shared display reset, coordinate both workers before requesting
it. With a hub-owned bus, complete acquisition before driving pins
and finish sleep before giving up ownership. Withdrawals run in reverse
order. After a failed or cancelled transition recover the transport and
upstream vote managers, then stop with the same resources. Repeat
withdrawals until `Controller::held` reaches zero.

Use the same monotonic clock throughout recovery. An interrupted reset
blocks IRQ arming until a complete pulse or power cycle. `quiesce` waits
for the last edge's remaining interval before the host can release the
pins. A lost acknowledgement requires the full interval from recovery.
Repeating an assertion extends the hold. After a possible deassertion,
the controller finishes its recovery delay before asserting again.

On Arm the caller owns GIC acknowledgement, barriers, priority drop
and deactivation. GPIO acknowledgement by itself cannot clear a level
held by a touch controller. Drain the report or mask the source before
retiring the parent interrupt. A true result from start or resume asks
for immediate report service. Coalesce IRQ work and recheck attention
after each read. A detached `IrqHandle` samples the logical level via
the bank's read-only IRQ handle.

## Sources

- [TouchComm SPI platform](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/touch/synaptics/syna_gtd/syna_tcm2_platform_spi.c)
  for optional GPIO gates, regulator order, rail delays and reset.
- [Legacy TCM core](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/input/touchscreen/synaptics_tcm/synaptics_tcm_core.c)
  for the alternative supply order and attention semantics.

## Verification

| [T1 properties](tests/power.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Signal polarity | Power handoff and loss of a GPIO provider | Pin assignment and edge selection |

Seventeen tests cover cancellation inside reset and provider requests, retry at each
vote, active level and GPIO ordering, real PMIC switching with a shared
display vote and faults on mask, drain, pin selection and removal.
In-cell integration tests combine GENI, TLMM and MDSS with Novatek
and Ilitek controllers. They exercise gesture wake, retained display
power, firmware reload, setting replay and bounded retries that require a
dedicated touch reset. Fence and sync audits and removal sweeps cover
85 Exynos accesses and 54 TLMM accesses. Dropped writes exercise reset,
regulator gate and IRQ mask recovery. Two Kani harnesses check pin
aliasing and trigger polarity. The debug x86-64 futures measure 168 bytes
for quiesce, 280 for supplies and 208 for reset with model providers. The WASI
demo exercises two votes and a reset. The benchmark builds a detached
attention sample. No physical panel test.

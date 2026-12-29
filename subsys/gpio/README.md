# halos-gpio

Logical GPIO lines for synchronous pin controllers. Board code handles
muxing, bias and pad ownership. Device code reads or drives a logical
signal and can request a timed pulse, independent of polarity. The key
debouncer returns the next deadline so callers can combine GPIO IRQs
with a timer. The optional `Direction` trait changes an owned GPIO to
input or preloads an initial output level. `Line::set_direction` maps
the initial logical level through the configured polarity.

For a push-pull output with reliable immediate readback, use
`line.output_checked(g, on)` to set direction and initial level. Use
`line.write_checked(g, on)` for later changes. Both verify the sample
before reporting success. `pulse_checked` verifies both edges, starting
its hold and settle delays after readback. Repeat the entire pulse if
interrupted. For example, confirm that an external chip select
is inactive before lending shared data lines to another client. On a
bus failure or mismatched sample, retain ownership through recovery.
Use ordinary `write` for open-drain, input-only or settling pins and
follow the controller-specific sampling protocol.

Pass `output::Checked(&mut bank)` to existing synchronous drivers
to confirm every output write and initial level. Inputs still pass
through. Apply it to one side of a pair if only those pins support
immediate readback. Account for read latency in timing-sensitive
protocols. Explicit checked methods and the wrapper each verify the
level, so use one per access.

The async `Output` trait drives already configured lines through an
adapter supplied by the caller. Use `output::Local` for a synchronous
bank or `output::Pair` for two banks with different pin types.
Use a pair directly over synchronous controllers for `Gpio` and
`Direction`, for example when a bidirectional IRQ and a reset output
reside in different pin banks.

Use `Interrupt` to arm, mask and acknowledge the pin controller. It
also works through `output::Pair` and `output::Checked`. Both forward
interrupt control to the underlying bank. `line.trigger(Trigger::Rising)`
selects the physical edge of a logical assertion and
`line.trigger(Trigger::High)` selects its active level. Pass a trigger
specified in physical terms directly to the controller.
A level-sensitive peripheral can keep the pin asserted across a GPIO
acknowledgement. With the parent masked and synchronized,
`line.mask_level(g)` masks the GPIO, acknowledges the latch and
samples the logical level. After servicing the device, call
`line.arm_level(g, target)`. `Level::Pending` reports an already
present target and leaves the GPIO masked for another service pass.
`Level::Armed` leaves the source enabled. Keep the parent masked on
error and retry `mask_level`. Use this pattern for persistent levels
including the opposite level of a wake handshake. Drain or mask the
source before retiring its parent interrupt. On Arm, acknowledge the
GIC interrupt, service the relevant pins, ensure the writes have reached
the controller and complete priority drop and deactivation per the
configured EOI mode. If work is deferred, mask the source before EOI.
Drain queued work before yielding pins, then resample on unmask so
already asserted lines cannot be lost. Each bank retains its own wake,
filter and split IRQ handle APIs.

For software signal fan-out and pin reassignment, `mux::Mux` keeps
logical signal levels across selector changes. Call `sync` after
updates and `refresh` after the bank loses state. It covers the GPIO
side of [sbb-mux.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/misc/sbb-mux/sbb-mux.c).
User-visible signal names and tracing stay with the caller.

Nineteen tests cover output readback, mixed banks, debounce, direction,
reset timing, trigger polarity, transitions during acknowledgement and failed sampling. Seven Kani
harnesses include the held-level rearm contract. The checked pulse
future is Send and occupies 160 bytes on x86-64 in debug with NopHal
and the test latch.

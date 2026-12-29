# halos-qcom-eud

Qualcomm embedded USB device mux, cable interrupts and charger gate.
The implementation follows `drivers/soc/qcom/eud.c` and
`drivers/firmware/qcom_scm-smc.c` in the downstream Qualcomm kernel.
It consumes `hw` and `scm` and requires no allocator or DMA.

## Integration

Configure the local interrupt mask offset, optional AHB2PHY vote,
protected mode manager and TCSR check addresses. Call `start` with
the firmware transport. Use `start_local` on hardware with no protected
words. Firmware access uses SCM fast IO_READ and IO_WRITE requests.
A denied request propagates to the caller. Treat a missing or unknown
route as reserved. Starting never selects the embedded device.

On `Route::Firmware`, hold QUSB2 regulator votes with `keep_eud`.
Report the initial cable as an attached standard downstream port.
Install the listener on the host level IRQ. Deliver `IrqHandle::take_irq`
snapshots in order through `Controller::on_irq`. The local clear
registers require high and low writes with a read between them.
A single snapshot can carry both a cable event and an input-current
request. `Input::Suspend` installs a zero-current gate.
`Input::Release` removes that gate, preserving all other limits.
Withdraw the listener's gate when its route is released.

`Config::SM8850` carries the OnePlus 15 device tree: a protected mode
manager, a UTMI switch delay of 0xff and the enable delay counter, set
before the route is read. An active route gets the switch delay before
its events are enabled. Pair it with `halos-m31-eusb2`, whose `start` takes
the same route as its debugger flag. The tree routes the interrupt
through the PDC, so register the listener there. The other defaults
write neither delay.

Defer `service` to worker context with the host interrupt masked.
For a safe-mode event the driver establishes a new software attachment
edge and allows a full 100 microseconds low if initially high.
A cancelled delay leaves a pending recovery. Retry it before unmasking.
`hw::lifecycle::Votes` records interrupted changes to the optional clock.
An interrupted suspend leaves the registers unavailable until resume.
Reconcile the clock state idempotently in the requested direction.
Drain handlers before changing the clock vote, stopping or releasing
the transceiver. On suspend leave the wake IRQ enabled at the host
and call `resume` before accessing the block.

To transfer the route to regular USB, call `release` and check for
`Route::Usb`. Local routing is cleared before the protected mode
manager and both releases have readback checks. Keep the rails held
and retry a failed transfer until confirmed. The host can then start
the PHY without cycling the rails. To relinquish just the listener
use `stop` and retain the firmware route's power. On an interrupted
start or failed mask write use `stop` before starting over. After
external isolation use `after_isolation` to drop the remaining clock
vote without touching inaccessible registers.

## Verification

T0 covers no_std, forbidden unsafe code, clippy, bare metal, wasm32
and documentation. T1 includes arbitrary level, mask and status words.
Four T3 Kani harnesses cover simultaneous causes, interrupt register
locations, the switch delay's floor and protected address alignment.
Twenty-one tests include T2
coverage of clock failure, active and bypass routes, protected denial,
all eight optional clock callback boundaries, posted write loss, wake, stale events and handoff to the
QUSB2 driver and model. The audit checks fences and DMA sync, removal
at all 35 local accesses and all five protected calls.

The `qcom_eud_wasm_demo` example runs under Wasmtime and exercises
protected adoption, cable detach, charger suspend, recovery and route
release. Debug future sizes on x86-64 with `ZeroMmio`, `NopHal` and
`scm_model::Model` are 256 bytes for start and release, 112 for
service, 152 for suspend and resume and 208 for stop. Criterion
benchmarks for event decode and quiet sampling compile. No timings
recorded.

## Scope limits

The caller provides system authorization, the protected addresses,
USB PHY and role coordination, charger votes and wake routing. Serial
data, enabling debug sessions and firmware policy are outside this
listener. The model exercises digital ordering. No physical hardware
or cable compliance tests were performed.

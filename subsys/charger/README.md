# halos-charger

## Scope

USB Power Delivery 2.0 and 3.x SPR negotiation, programmable source
control and charger component contracts. Based on
[Linux TCPM](https://github.com/torvalds/linux/blob/master/drivers/usb/typec/tcpm/tcpm.c),
[Qualcomm policy_engine.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/usb/pd/policy_engine.c),
DP Alt Mode, `google_cpm.c`, `google_dc_pps.c` and `ln8411_gbms_pps.c`.

| Layer | Interface |
| --- | --- |
| `path` | `Pack`, `Limits`, `Envelope`, `Source`, `Buck`, `Pump` and `Gate` in micro-units |
| `secondary` | `Grant`, `Device`, `Bus` and `Sense` for parallel charging and external converters |
| `Projection` | Temporary provider borrow with a host-supplied transport selector |
| `pd::Lines` | CC arbitration, supply changes and disconnect monitoring |
| `pd::Phy` | Automatic GoodCRC fields, Rp collision avoidance, packet exchange, reset and loss indication |
| `pd::Port` | Retained roles, sequence IDs, PDOs, reservations, contract and deadlines |
| `pd::Worker` | Exclusive affinity to a running PHY during an exchange |
| `pd::Pps` | Wired implementation of `Source` with explicit fixed fallback |
| `alt` | Structured cable and identity discovery, DP mode selection, entry, status, configure, Attention and exit |
| `alt::Display` | Retained mux ownership, ordering with an optional active cable, HPD and teardown |

## Integration

Use `Battery` for discharge pulse budgeting. Supply open-circuit
voltage in µV, series resistance in µΩ and the signed load in µA.
Positive `Battery::load_ua` means discharge. Positive `Pack::current_ua`
means charging. Discard the reading on a pack change or expired data.

For a shared adapter pass the same bus to all providers. With multiple
adapters bind a `Projection` to each provider. The host supplies a
function selecting its bus by mutable borrow from a common context.
Any number of providers can select the same controller. Isolate the
load with `Route::Isolate` while keeping the receiver awake. To power
the system with the charge path inhibited, use `Route::System` with
the approved input current and float voltage limits. Stop the
external converter before returning to buck mode. Use `Route::Off` to
withdraw all inputs after loss of a contract or cancelled work.

For a parallel charger, construct `secondary::Grant` from the verified
supply, total budget and programmed primary reservation. Check the
device plan against the remainder. Prepare the secondary with external
permission withdrawn, switch gauge sensing and then enable.
Stop and restore primary sensing before returning the current budget
to the primary. A system rail converter can consume input current but
claims no additional battery current.

Bind one `Port` per connector. The caller sets local PDOs, the lesser
of the cable and hardware ratings, and the thermal budget. Source PDOs
must fit those limits at registration. The PHY handles electrical
GoodCRC and hardware retries. The policy owner must set CC orientation,
establish default power, route VCONN and verify attachment before
`attach`. Pass all CC, voltage and non-PD vendor changes to the physical
port worker alongside the PD interrupts.

A sink waits for `discover(false)`. Use `best_fixed` or a checked
custom RDO, put the load into standby for a voltage change and call
`request`. Only PS_RDY establishes a usable agreement. The PHY relaxes the sink
disconnect threshold before Request, then restores the corresponding
threshold on rejection or confirmed output. For a limited
APDO, `query(GET_SOURCE_CAP_EXT)` obtains Source PDP. `envelope`
intersects source and sink ranges with cable, thermal and PDP caps.
`programmable` requires exact 20 mV and 50 mA steps. Schedule
`maintain` by `refresh_at`. The Linux refresh interval is nine seconds
and the ten-second expiry invalidates the agreement. On a new source
advertisement reconsider the RDO and fallback position.

A source calls `advertise` and immediately `answer`s a valid request.
Physical callbacks must enforce their own deadlines and verify the
result before confirming the power transition. `poll` also receives
unsolicited requests, swaps, alerts, vendor packets and extended
queries. It answers soft reset and ordinary capability queries.
Handle every `Event` and inspect protection alerts before further
charging. `swap` and `answer_swap` sequence hardware callbacks between
the correct control messages. Fast swap requires an autonomous hardware
handoff. The kernel owns eligibility, the high-priority IRQ path and
immediate response scheduling.

A collision can return an incoming packet together with the TX result.
Drain `pending` with `poll` before initiating more traffic. Wait and
Reject preserve the previous supply until expiry. For a protocol loss,
an uncertain transition or a cancelled operation, isolate the load,
quiesce and recover the PHY, then reset or detach. A cancelled worker
leaves `State::Busy` and hides any previous agreement. Recover the
physical default voltage before reattaching. Keep alternate-mode lanes
safe until Configure is acknowledged. Forward HPD status only after
validating the target, SVID and mode position.

### Managed DisplayPort Alt Mode

On an explicit contract with the local data host, supply
`alt::Config` with the local source VDO, supported pins and whether a
marked active cable needs its own mode. Supply VCONN and listen on SOP'
for such a cable. `discover_display` checks both advertised mode lists
for a common assignment before changing anything. BUSY retries are
bounded by `alt::Retries` and separated by `Timeouts::vdm_busy`.

Keep the result with this port. `start_display` reserves the data role,
enters the cable before the partner, then queries status. A bounded
callback receives the underlying PHY and bus so a shared TCPC can
handle AUX. `Action::Isolate` quiesces the stream and high-speed lanes.
Acknowledge `Display(pin)` only after AUX and the physical lane routing
are ready. Both partner and cable receive Configure before routing.
The worker delivers initial HPD and any pending interrupt afterwards.

Forward an Attention from `Event::Packet` to `display_attention`. The
worker propagates pulses even at a steady HPD level. Losing the sink
or receiving a request for USB restores USB routing within the mode.
`stop_display` isolates first and exits in reverse order before
releasing the port. A failed physical handoff retains `State::Changing`.
Retry stop on a synchronized port. For a cancelled VDM, reset or
detach the port, then call `release_display` to isolate locally before
reattaching. Discovery is invalid after detach, reset or data role swap.
The individual VDM helpers remain available to owners that manage the
entire physical lifecycle and role interlocks externally.

## Verification

Forty-five tests including a doc test. T1 properties cover grid rounding, power arithmetic
and ceiling intersections. T2 uses `halos-charger-model` for source and
sink roles, PPS refresh, expiry, retries, cancellation, cable discovery,
DP and control traffic. Shared and split buses exercise every provider
operation with explicit ordering and a removal on one transport. A removal sweep covers twenty-one PHY operations
through direct supply setup and fallback. Nine routing tests cover
the DP and active cable lifecycle, BUSY backoff, cancellation, switch
failure and removal across 39 PHY operations. Eight T3 Kani harnesses cover
unit conversion, invalid grids, intersections, pack percentage, fixed-voltage power and primary and secondary reservations, plus DP pin compatibility.
Send futures in debug x86-64 builds measure 632 bytes for attach, 640
for discovery, 416 for poll, 1,176 for request, 1,200 for maintenance,
1,360 for swap and 936 for basic DP discovery. Managed display discovery,
start, refresh and stop take 1,000, 1,176, 1,152 and 960 bytes with
an immediate route callback. Criterion builds PDO selection
and PPS validation benchmarks. The WASI demo negotiates fixed and PPS
power and restores the fixed contract.

## Limits

The caller provides charger policy, physical interlocks, debouncing,
hot-plug handling, VBUS and cable measurements, and the controller's
BIST and test-mode authorization. No EPR, multi-message extended policy,
USB4 mode negotiation, certificate handling, analog model or physical
cable validation. The managed display role covers DP 8b/10b source
operation with C through F and at most one active SOP' plug. The host
supplies mux and display actions. Generic chunk assembly lives in `halos-usb-pd`.

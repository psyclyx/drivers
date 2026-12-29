# halos-soundwire

## Scope and Linux sources

Shared MIPI SoundWire register transfers, identities, frame encoding
and port assignments. Fields follow [Linux sdw_registers.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/soundwire/sdw_registers.h).
See [bus.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soundwire/bus.c) and
[stream.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soundwire/stream.c) for paging,
alerts, row and column codes, and transport parameters.

## Layout and integration

- Implement `Bus` for unicast register I/O. Each `Client` represents
  one current logical number. Read the six-byte ID or use the
  manager's enumeration results. Rebind on a change of device number.
  Expose `Bus::generation` when a reset invalidates unicast assignments.
  Use `Bus::assignment(number)` to bind a peripheral. It defaults to
  the manager generation and can distinguish an individual detach.
  Forward both methods through adapters. Reject a change in identity
  or in generation support before reusing a number. Retire assignments
  explicitly when replacing the manager or missing device events.
- Use `Address::new` and `Client::transfer` for 31-bit paged addresses.
  Failed paged operations attempt to restore page zero. Restore both
  selectors explicitly on cancellation or a failed reset.
- `Request` describes a channel group on a discovered peripheral,
  with a link-local target, clock contribution and direction.
  `resolve` checks one matching `Mapping` with the same channel count.
  `connect` joins it to concrete manager and peripheral timings.
  Spare request and path storage has no enabled channels.
- Implement `Manager` to switch frame shape and data ports. Provide a
  complete `Schedule` including other active streams. External policy
  calculates bandwidth, allocates the bit slots and accounts for
  device capabilities. Use one-based port numbers, intervals in
  bit periods and word length in bits. A simple port has no high
  interval register. Optional fields are written only when supplied.
  Multiple paths may share one port using disjoint channel masks
  and the same timing. Requests sharing both ports must preserve
  the order of enabled channel bits. Resolve the actual manager
  bit for a peripheral channel with `Schedule::peer`. A manager must handle unbanked fields before
  a bank switch. An empty schedule removes all data paths.
- The companion model shares a peripheral register file and
  `Target` trait between direct adapter tests and manager models.
  Its direct adapter prepares merged channels and switches banks
  immediately, including stale channel cleanup.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Identity, page addresses, banks, masks and frame shapes | T1/T3 | Exhaustive frame vectors, four property tests, eight Kani harnesses |
| Logical link | T2 | Simulated cascaded IRQ, channel sharing, paging errors, register removal and update elision |

17 tests. Debug x86-64 futures on the direct model are 104 bytes for
identity, 168 for a paged transfer, 80 for update and 72 for alert.
The WASI example reads an ID and a vendor register. Criterion targets
page and endpoint encoding. No measurements.

## Known gaps

Firmware discovery, clock policy, device grouping and the allocation
of transport slots belong above this layer. No hardware execution.

`Path` and `Timing` cannot express the flow control of the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850)
(`drivers/soundwire/swr-mstr-ctrl.c`, DPn 0xC4, 0xCC and 0xD4) for a stream
whose rate is not the port's. The base clock and scale registers for
devices with a class are left out. No device on the OnePlus 15 uses them.

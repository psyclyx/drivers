# halos-slimbus

Allocation-free MIPI SLIMbus client, manager interface and grouped
channel control. See [crate documentation](src/lib.rs) and Linux
`drivers/slimbus/{core,messaging,stream,slimbus}.c` and
`include/linux/slimbus.h`.

## Integration

1. Bring up one `Manager`, resolve each 48-bit `Elemental` and retain
   the returned `Logical` address for that enumeration. `None` means
   the function has no logical address yet.
2. Use `Client` for ordinary values. `Access::exchange` requests the
   old bytes and changes the value or clears information bits in one
   message. The length must be representable exactly. Arbitrary byte
   ranges can be split by `Client::read_bytes` and `write_bytes` after
   a whole-range check. Each message can take effect independently.
3. Ask `Schedule::new` for one channel at the current root clock.
   `Format::pcm` selects hard isochronous transport where the rate can
   be represented exactly. Otherwise a sink uses pushed data and a
   source uses pulled data. A presence slot is included in the cost.
4. Provide unique ports and channel numbers for one function to
   `Stream::new`. Arrange the matching endpoints before `start`.
   Codecs requiring per-port setup may interleave `connect_next`
   with vendor writes, then `activate` the complete group.
   `pause` keeps bandwidth reserved. To reserve separate message slots
   use `Framer::message_slots`, `Command::Reserve` and an explicit
   `Command::Reconfigure`.
5. Serialize operations through the manager. After failure or
   cancellation, recover that transport and call `stop` to unwind
   potentially published changes. A manager unable to repeat a release
   safely may need reset. Only call `after_reset` once the old schedule
   and all port connections are gone. Resolve addresses again.

## Verification

| Coverage | Evidence |
| --- | --- |
| Interface | T0 no_std, bare metal, wasm32, docs and clippy |
| Elemental addresses, exact slices, replies | T1 property and three T3 Kani harnesses |
| Root-clock demand, bandwidth, segment distributions | T1 examples and two properties, T3 minimal multiplier proof |
| Register access, groups, atomic commit, rollback | T2 tests with `halos-slimbus-model`, including removal at every operation |

Fourteen tests including three properties, four Kani harnesses and
`slimbus_wasm_demo`. Miri uses four cases per property. The 64-bit debug
futures over the model occupy 104 bytes for resolution, 224 for a range
read and 336, 272, 272 and 328 for stereo start, pause, resume and stop.
The Criterion targets compile. No benchmark numbers recorded.

## Scope

The manager chooses actual channel placement, arbitrates other clients,
owns gear transitions and services notifications. This interface covers
byte elements and constant-rate channels. It leaves bit elements,
extended and asynchronous transports and the audio data path to other
layers. The model tracks connections, total slots and committed state.
It does not simulate individual cells, electrical timing or audio buffers.

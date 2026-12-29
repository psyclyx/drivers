# halos-ucsi

## Scope

Operating system policy manager for the USB Type-C Connector System
Software Interface 1.0 through 3.0: platform reset, notification setup,
commands with acknowledgement and cancellation, connector status, power
objects, alternate mode lists, role requests and connector reset.

| Linux file | Covered |
| --- | --- |
| [`ucsi.c`](https://github.com/torvalds/linux/blob/master/drivers/usb/typec/ucsi/ucsi.c) | `ucsi_reset_ppm`, `ucsi_init`, `ucsi_sync_control_common`, `ucsi_run_command`, `ucsi_read_error`, `ucsi_notify_common`, `ucsi_get_connector_status`, `ucsi_get_pdos`, `ucsi_register_altmodes`, `ucsi_reset_connector`, the role commands |
| [`ucsi.h`](https://github.com/torvalds/linux/blob/master/drivers/usb/typec/ucsi/ucsi.h) | Mailbox offsets, commands, notification bits, capability and status records |

## Layout and ownership

| Module | Contents |
| --- | --- |
| [`wire`](src/wire.rs) | Versions, commands, change indication and response records |
| [`opm`](src/opm.rs) | `Mailbox` transport trait and the `Opm` state machine |

The platform implements `Mailbox` with a read, a command write and a
nonblocking notification flag. `Opm` keeps the version, capability and a
bitmap of changed connectors. It allocates nothing.

## Integration

1. Bind the mailbox and call `Opm::start`. It resets the interface and
   enables only the notifications the firmware offers.
2. Read `status` of each connector once for its initial state.
3. After a transport notification call `poll`. Pass each returned
   connector to `change`, which reads the status and then acknowledges
   the change. A failed read leaves the change pending.
4. Role and reset requests complete when the firmware accepts them. The
   result arrives as a later connector change.
5. Call `lost` when the firmware restarts, then `start` again. A timeout
   or a cancelled command also needs a new `start`.

## Verification

Model-only. No UCSI hardware was used.

| Tier | Coverage |
| --- | --- |
| T1 | One property test: any status word and response length |
| T2 | Nine scenarios against [the platform model](model/src/lib.rs): startup order, version checks, acknowledgement, batches, roles, busy and lost completions, cancellation, removal at every one of 46 mailbox accesses, `Send` futures |
| T3 | Five [Kani proofs](src/proofs.rs): indication fields, power object windows, notification masks, bit fields, version gates |

The `halos-qcom-pmic-glink` tests run this crate over simulated GLINK,
SMEM and IPCC with the fence, DMA and removal audits. Debug x86-64
futures: `start` 616 bytes, `change` 640 bytes. All are `Send`.

## Known gaps

- Cable properties, PD message reads, current alternate mode, entering a
  new mode and attention VDOs are not decoded. Linux registers them with
  its Type-C class.
- `SET_PDOS`, `SET_SINK_PATH` and firmware download are not offered.
- Linux quirks for particular embedded controllers are not included.

# halos-gsa

Shared firmware ownership and hardware-manager protocol for Google GSA.
The security mailbox and the Trusty service use different transports.
`Loader` submits a standard 4096-byte metadata page and a physical image
address. `Manager` controls the authenticated image on a connection
bound to `Image::port()`. The `google-gsa` driver supplies both adapters.

## Linux references

The Google 6.1 modules tree defines the service protocol in
`soc/gs/drivers/soc/google/gsa/{hwmgr-ipc.h,gsa_core.c,gsa_tz.c}`
and the per-service commands and state words in
`soc/gs/include/linux/gsa/gsa_{dsp,tpu,aoc}.h`. `gsa_mbox.h` defines
the corresponding mailbox load commands.

| Service | Load | Inactive | Loading | Loaded | Running | Suspended |
| --- | --- | --- | --- | --- | --- | --- |
| DSP | 240 | 0 | 1 | 2 | 3 | 4 |
| TPU | 50 | 0 | — | 1 | 2 | 3 |
| AoC | 90 | 0 | — | 1 | 2 | — |

Hardware-manager requests are little-endian. Query, start, suspend,
resume, shutdown and the AoC reset controls use opcode 1 followed by
the command. Unload uses opcode 2 alone. A successful response has
the matching opcode with bit 31 set, a zero error word and one state
word for opcode 1. Remote errors retain the returned status code.
The decoder also accepts a complete error header without a state word.

## Ownership

- Stage a firmware body in physically contiguous memory matching its
  authenticated destination. Keep each mapping pinned from submission
  through confirmed unload. A multi-image DSP load can fail after
  earlier images have transferred ownership. A suspended or reset
  processor still owns its images.
- The mailbox owner holds the processor wake reference and DMA domain.
  Resume an interrupted load with `Loader::finish_load` for the
  corresponding recipient. The transport is serialized across clients.
- Use one `Session` per authenticated connection. `begin` validates a
  request before transmission. `try_send` and `try_recv` perform one
  nonblocking step. `send` and `recv` use separate bounded waits over
  the same steps. The Linux default is ten seconds each.
- A queued operation can be cancelled before successful enqueue.
  After enqueue, only receive can advance the transaction. A cancelled
  future or timeout leaves the phase and request intact. A valid remote
  rejection completes the transaction. After malformed framing or a
  transport failure discard the connection and reconcile state on a
  new one. There is no transaction ID.

`Managed` composes one reservation with the two transports. Reserve an
idle processor, load every file and verify full authentication before
start. After interrupted work, reconcile pending replies and obtain
current state before shutting down or unloading. A late or rejected
reservation cannot adopt another client's running firmware. Serialize
all users externally and keep power, mappings and the loader live
through confirmed release.

## Storage keys

[The KDN service](src/kdn.rs) covers opaque wrapped storage-key updates,
eviction, software-secret derivation, hardware configuration and slot
restoration. The security processor owns interpretation of the wrapped
values. The client drains dependent I/O and keeps the host quiescent
through interrupted keyslot updates. The [mailbox driver](../../drivers/security/google-gsa)
implements this interface independently from the hardware-manager channels.

## Debug telemetry

The security and application processors share the status fields in
[the debug firmware interface](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/sjtag-driver.c).
`sjtag::Status` rejects the entire sample on a command error. Decode
the enforcement bits separately from GSA's possibly absent consent
field. `Report::duration` uses a caller-supplied millisecond timebase
and widens the product before multiplication. These are observations
only. No authentication or policy changes are implemented.

## Verification and limits

T2 covers all command and state tables, wrong tags, truncation, remote
status preservation, cancellation before and after enqueue, response
timeouts, endpoint failure and backpressure. Four reservation tests exercise both transports and fresh-channel recovery.
Nineteen tests include five
generated properties. T3 includes seven Kani harnesses for service command
selection, state interpretation, successful state and unload replies,
remote errors, debug telemetry and storage slot and payload bounds. Both bounded futures measure 256 bytes and are
`Send` with `NopHal` on x86-64 debug.

The service program, cryptography, physical allocation and protection
configuration remain external. This core covers the standard header,
state and unload interfaces. The unused image-config opcode and extended
authentication headers require separate ABI support. No silicon tests.

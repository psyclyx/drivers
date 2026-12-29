# halos-slim-ngd

Qualcomm SLIMbus NGD satellite with a DSP-owned bus manager.
Allocation-free and no_std. See [crate documentation](src/lib.rs),
Linux `drivers/slimbus/{slim-msm-ngd,slim-msm,qcom-ngd-ctrl}.c` and
`slim-msm.h`.

## Integration

1. Supply a complete SLIMbus component region and a packet connection
   to the DSP SLIMBUS QMI service, version 1. The low bit of `Config::id`
   selects one of two satellite windows. The upper bits select a QMI
   hardware instance. Selection sets the *DSP's* role to master. The host
   powers dependent domains, provisions the root clock, owns mappings and
   serializes application clients.
2. `Controller::new` binds an existing message backend. Choose `Pio` for
   register access. For DMA, obtain a remote BAM consumer and producer.
   To discover the pair first, use `Power::acquire`, `Identity::read` and
   `Identity::pipes` before calling `Controller::with_power`. Use
   `halos-qcom-bam` in remote ownership mode. The declared pair must match
   the component's status. Keep all buffers coherent, disjoint and pinned.
3. `Queues::new` takes one transmit staging buffer of at least 32 bytes
   and packed receive slots. `Receiver::Words` needs at least eight
   four-byte slots and eight free producer entries. It waits for both
   BAM retirement and the NGD transmit interrupt. `Receiver::Messages`
   uses 40-byte Linux DMAengine slots with completion by DMA. `tx_only`
   retains PIO reception. Size each ring for at least one permanent
   empty slot beyond the desired depth. A bulk transfer must fit in the
   transmit buffer and one BAM descriptor.
4. `start` acquires power and responds to the master's capability packet
   if the satellite is unassigned. Use `slimbus::Bus` for logical address
   queries and exact element transactions, `slimbus::Manager` for port
   connections, staged groups and bandwidth. `Dialect::Sps` selects the
   Android protocol. `Dialect::Linux` selects mainline protocol numbers
   and the isochronous content flag. Manager operations packing owners
   into five bits require unique low five bits across clients.
5. The owner polls interrupts during transactions. At idle, forward
   snapshots from `IrqHandle::take_irq` to `on_irq`, or use `poll`.
   Capture flushes W1C before the host completes the parent interrupt.
   Recreate the handle after resume and master renegotiation. A capture
   from a previous session or an already consumed `poll` result returns
   `Invalid::Stale` without claiming a message from the new session. Drain
   `notice` for unsolicited or late replies and check `lost`. Quiesce
   clients on a master restart, `renegotiate` if a new capability was
   received, resolve addresses again and recreate streams.
6. After cancellation or timeout, `drain` finishes the published
   transaction without replay. Only `discard_reply` after transmit
   completion. Retry a write only if it is safe after a lost response.
   Do not let stale replies survive ID wrap. A malformed DMA completion
   requires shutdown. Service transactions preserve their own publication
   state until settled or externally reset.
7. `suspend` retains every mapping. Runtime suspend waits for the inactive
   vote. Deferred suspend collects both the power and status responses
   during resume. `Resume::Reinitialized` indicates that clients need
   enumeration and fresh channel setup. Synchronize IRQs before `stop`.
   On remote failure, confirm DMA isolation first, use `after_reset` to
   reclaim the components, then recover the BAM engine and rebuild queues
   from `Queues::into_buffers`.

## Verification

| Coverage | Evidence |
| --- | --- |
| Builds | T0 no_std, bare metal, wasm32, clippy, docs |
| Hardware frames, both channel dialects, partial receive | T1 fixtures and two properties, T3 bounded lengths, SPS cursor, ACK correlation and register geometry |
| QMI votes, both deferred orders, timeout, cancellation | T2 service model, plus real QRTR, GLINK, SMEM and IPCC |
| PIO, BAM words, messages and mixed transport | T2 real BAM driver and simulator, burst and FIFO writes, 32-channel groups, retained and cold wake |
| Register and DMA audits | T2 80 PIO, 276 combined BAM and 83 IPCC removal boundaries |

32 native tests and four Kani harnesses. The WASI demo enumerates a
peripheral, changes a register, starts and stops a stream and exercises
deferred sleep. Criterion encoding and parsing targets compile. No
benchmark numbers recorded.

| 64-bit debug future | Bytes |
| --- | ---: |
| PIO start / resolve / stop | 1064 / 808 / 488 |
| BAM start / resolve / transfer / command | 1064 / 808 / 888 / 976 |
| BAM suspend / resume / stop | 456 / 1088 / 704 |

## Scope

This covers the satellite control and message paths. The DSP schedules
the physical bus and moves audio through its own data ports. Host PGD
sample DMA, master-mode operation, voltage and clock providers, firmware
boot, QRTR discovery policy and DSP recovery orchestration are outside
this driver. The simulator models register and message effects, DMA,
service replies and reservations, without electrical timing or audio
samples. No physical hardware validation.

# halos-nvme-tcp

A pure, verified, `no_std` NVMe/TCP host. It is the protocol knowledge of
Linux `drivers/nvme/host/tcp.c` and `fabrics.c` (and the parts of `core.c`
a fabrics controller goes through) expressed as state machines over plain
data: PDU framing and digests, the per-queue handshake and command slots,
R2T-driven writes, C2H reassembly, Connect, the property bring-up,
keep-alive and the reconnect decision. The network is the caller's: every
queue runs over a non-blocking `Stream` the caller connected. No sockets,
no allocation, no locks, no atomics, no `unsafe`.

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code talks to the target model under `wasmtime`
(`model/examples/nvme_tcp_wasm_demo.rs`). There is no QEMU scenario: QEMU
emulates no NVMe/TCP target, and the bare-metal harness has no network
stack (test tier M).

## Scope

| Implemented | Where |
|-------------|-------|
| Common header, ICReq/ICResp, CapsuleCmd/CapsuleResp headers, H2CData/C2HData, R2T, H2C/C2HTermReq with FES names, header and `PDO`/`PLEN` validation, digest flags | `wire/pdu.rs` |
| CRC32C (slicing by 8) for header and data digests | `wire/crc32c.rs` |
| The byte-stream trait (`read`/`write` that never block; `WouldBlock`, `Closed`) | `stream.rs` |
| One queue per connection: ICReq/ICResp with Linux's checks (PFV, digest agreement, `CPDA = 0`, `MAXH2CDATA`), command ids from a `hw::TagSet` with Linux's 4-bit generation, the SGL choice (null, in-capsule, transport data block), capsule send with in-capsule data, R2T handling with Linux's checks and H2CData in `MAXH2CDATA` pieces, C2HData straight into the caller's buffers by offset, `SUCCESS` completions, data-digest errors as `DATA_XFER_ERROR`, header-digest errors, C2HTermReq, short reads, unknown ids, responses that overtake an unfinished send, reconnect with the aborted ids | `queue.rs` |
| Admin Connect (`SQSIZE` 31, `KATO`, `CNTLID` 0xffff), I/O Connect with the controller id and `SQSIZE` clamped to `MAXCMD`/`MQES`, slot limit to `SQSIZE + 1`, Property Get/Set, `nvme_enable_ctrl()` over properties (`CAP`, `VS`, `CC`, `CRTO`, `CSTS.RDY` wait), Identify Controller with the fabrics checks (`CNTLID`, `KAS`, `IOCCSZ`, `IORCSZ`, `ICDOFF`, SGLs), Identify Namespace, Number of Queues, AEN + AER, Keep Alive (`KATO / 2`, `/ 4` with TBKAS, timeout detection), shutdown (`CC.SHN`/`CSTS.SHST`), the admin command channel, the reconnect policy (`Escalation`) | `ctrl.rs` |

### Linux files covered

* `drivers/nvme/host/tcp.c`: `nvme_tcp_init_connection()`,
  `nvme_tcp_setup_cmd_pdu()`, `nvme_tcp_map_data()`,
  `nvme_tcp_set_sg_{null,inline,host_data}()`, `nvme_tcp_inline_data_size()`,
  `nvme_tcp_try_send()` and its `_cmd_pdu`/`_data_pdu`/`_data`/`_ddgst`
  steps, `nvme_tcp_setup_h2c_data_pdu()`, `nvme_tcp_handle_r2t()`,
  `nvme_tcp_recv_skb()` with `nvme_tcp_recv_pdu()`/`_data()`/`_ddgst()`,
  `nvme_tcp_handle_c2h_data()`, `nvme_tcp_handle_comp()`,
  `nvme_tcp_process_nvme_cqe()`, `nvme_tcp_data_in_short()`,
  `nvme_tcp_handle_c2h_term()`, `nvme_tcp_verify_hdgst()`,
  `nvme_tcp_check_ddgst()`, `nvme_tcp_submit_async_event()`,
  `nvme_tcp_alloc_queue()` (capsule sizes, receive timeout),
  `nvme_tcp_setup_ctrl()` (the `ICDOFF`/SGL/`MAXCMD` checks),
  `nvme_tcp_error_recovery()`, `nvme_tcp_reconnect_or_remove()`,
  `nvme_tcp_timeout()` (the policy).
* `drivers/nvme/host/fabrics.c`: `nvmf_connect_cmd_prep()`,
  `nvmf_connect_data_prep()`, `nvmf_connect_admin_queue()`,
  `nvmf_connect_io_queue()`, `nvmf_reg_read32/64()`, `nvmf_reg_write32()`,
  `nvmf_log_connect_error()`, `nvmf_should_reconnect()`,
  `nvmf_parse_options()` (defaults).
* `drivers/nvme/host/core.c`: `nvme_enable_ctrl()`, `nvme_wait_ready()`,
  `nvme_disable_ctrl(shutdown)`, `nvme_check_ctrl_fabric_info()`,
  `nvme_keep_alive_work()`, `nvme_keep_alive_work_period()`,
  `nvme_keep_alive_end_io()`, `nvme_set_queue_count()`, `nvme_enable_aen()`.
* `include/linux/nvme-tcp.h` (every PDU, flag, FES and constant) and the
  fabrics parts of `include/linux/nvme.h` (in `halos-nvme-spec`).

## Layout and ownership

```text
src/lib.rs      crate docs: layers, ownership, concurrency, lifecycle, kernel wiring
src/wire/       pdu.rs crc32c.rs (pure codecs, usable alone)
src/stream.rs   Stream, StreamError
src/queue.rs    Queue<S, N>, Payload (+ NoData, WriteFrom, ReadInto), Data, Completion, Aborted
src/ctrl.rs     Controller<S, N>, Config, Timeouts, Retries, State, Escalation, escalation()
src/error.rs    one hw::errors! table
src/proofs.rs   Kani harnesses (cfg(kani))
tests/          scenarios against halos-nvme-tcp-model through halos-sim
benches/        criterion: CRC32C, a command round trip over a loopback stream
model/          halos-nvme-tcp-model: the NVMe/TCP target (a sim::Device)
```

```text
Controller<S, N = 32>          one per controller; owns the admin Queue<S, N>, State, CAP/CC, identity,
  │                            Keep Alive and AER bookkeeping
  ├─ connect / enable / identify_controller / identify_namespace / set_io_queue_count /
  │  configure_async_events / shutdown / property_get / property_set      async, &mut self, H: Sleep + Diag
  ├─ connect_io_queue(&self, hal, &mut Queue)        async, &self: I/O queues connect without the admin queue
  ├─ submit_admin / poll_admin                       sync admin channel; poll_admin keeps KA and AER completions
  ├─ admin_command                                   async wrapper: submit, poll under Timeouts::admin, match cid
  ├─ keep_alive(now) -> next deadline                timer-shaped, sync
  ├─ reconnect(hal, new stream) -> old stream        after Escalation::Reconnect
  └─ into_stream()

Queue<S, M>                    one per I/O queue (one TCP connection); owns its stream and M ≤ 64 slots
  ├─ submit(sqe, Data) -> cid                        sync, #[inline], sends nothing
  ├─ poll(&mut impl Payload) -> Option<Completion>   sync, #[inline]: sends, receives, one completion
  ├─ reconnect(new stream) -> (old stream, Aborted)  the cids that were in flight
  └─ into_stream()

Payload (caller's)             source(cid, offset) -> &[u8], sink(cid, offset) -> &mut [u8]
```

Concurrency: no shared state. The controller is driven by one task; each
queue by one context at a time; different queues share nothing. The
caller's readiness notifications (socket readable/writable) say when to
`poll`; a sleeping control future can be woken by them early.

Decisions recorded here:

* **One trait method pair for payload.** The queue never copies payload:
  `Payload::source`/`sink` lend the caller's bytes per command id and
  offset (one scatter piece at a time), so writes stream out of and reads
  land in the caller's buffers, and the data digest is computed on the
  bytes as they pass. Linux's bio iterator in that role.
* **A completion never overtakes its own send.** If the controller answers
  while H2CData of the command is still being written (possible after an
  error), the completion is held until the PDU in flight is out and the
  rest of the R2T window is dropped, so a caller may reuse its buffer the
  moment it sees the completion. Linux has a comment about exactly this
  race in `nvme_tcp_try_send_data()`.
* **Data placed by offset.** C2HData is written at its `DATAO`, checked
  against the command's length; Linux walks its iterator in order and
  ignores the offset.
* **Stricter `PDO`/`PLEN`.** A received PDU with data must have
  `PDO = HLEN + HDGST` and `PLEN` matching (the connection negotiated
  `CPDA = 0`); Linux reads data at the iterator without checking.
* **One `Queue` type for admin and I/O.** The admin queue is a `Queue`
  owned by the controller; Keep Alive and the AER are ordinary slots whose
  completions `poll_admin` keeps.
* **No `regs!` map.** A fabrics controller's registers are properties
  reached with commands; their layouts are `nvme_spec::property`.
* **The reconnect follows Linux's rule** (`nvmf_should_reconnect()`): every
  failure but a command status or the caller's own bad argument reconnects
  after `reconnect_delay` until `max_reconnects` (600 s / 10 s = 60), except
  a Connect refused with DNR, which removes.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `wire::crc32c` | T3 | RFC 3720 vectors; proptest against the bitwise definition and of piecewise updates; Kani `crc_byte_table_is_the_definition` (every CRC × byte) and `crc_slice_tables_obey_the_recurrence` (every table entry: the property slicing by 8 rests on). Proving `update_8` equal to eight byte steps over symbolic data directly is an XOR-equivalence SAT does not finish (stopped after 5 min); the proptest samples it |
| `wire::pdu` | T3 | layout tests against `nvme-tcp.h` and the values Linux writes (ICReq, CapsuleCmd with and without digests and data, H2CData); proptest round trips and "every built header validates"; Kani `built_headers_validate`, `layout_never_exceeds_plen` (any received header), `pdu_codecs_roundtrip` |
| `queue` | T2 | scenario tests (in-capsule and R2T writes, C2H reads in pieces and with `SUCCESS`, digests both ways, 1-to-7-byte stream calls with `WouldBlock` stutter and scattered payload pieces, 9 commands in flight, generations, error statuses, missing payload); a property test of random write/read batches under random chunking, stutter, R2T/H2C/C2H sizes, digests and payload scattering against a byte array (48 cases per run; 1500 run once); fault tests (header digest, data digest, termination, unknown id, short read); Kani `cid_packing_is_injective`, `send_queue_is_fifo_with_removal` |
| `ctrl` | T2 | 13 bring-up scenarios (the Linux sequence of Connect and property commands to the value, I/O Connect, digests, shutdown, never-ready timeout, CFS, refused Connect with DNR → `Remove`, ICResp mismatches, authentication, closed connection, small `MAXCMD`, state checks, `Send` futures); 7 fault/recovery scenarios (failed admin command keeps the controller, silent admin queue → timeout → `Reconnect`, keep alive at `KATO / 2`, TBKAS postponement, unanswered keep alive, AEN, connection loss → reconnect with the aborted ids); Kani `io_sqsize_respects_every_limit`, `keep_alive_period_is_inside_kato` |
| whole stack | T2 | runs under `wasmtime` (`nvme_tcp_wasm_demo`, digests on) |

* Tests: 54 (unit, property and scenario; `cargo nextest run -p halos-nvme-tcp`).
* Kani: `scripts/kani.sh -p nvme-tcp` → 9 harnesses, 9 verified.
* Audit (`tests/audit.rs`): `probe::audit::{fences, sync}` over a bring-up,
  a write and a shutdown find nothing, and the trace holds no register
  access (the crate has no MMIO or DMA; the audit pins that).
* Connection loss (`tests/audit.rs`): every stream of a run is wrapped in
  one `nvme_tcp_model::Cut` that closes the connection after `k` calls, for
  every `k` up to a clean run's count (connect, enable, identify, queue
  count, I/O Connect, an 8 KiB write and read, with a 1000-byte stream and
  a `WouldBlock` every fourth call): every run ends `Gone` (or `Ok`) under
  `Sim::run_within`, no panic, no hang. The stream analogue of the
  surprise-removal sweep.
* Found by the property test: a deterministic peer that refused every
  second call, counted across reads and writes, livelocked a host that
  alternates one write and one read per poll; the model now counts its
  stutter per direction (a real socket's readiness is per direction too).
* Control futures are `Send` (`tests/bringup.rs`); sizes in the test
  profile: `connect` 2032 B (the 1024-byte Connect data lives in it),
  `connect_io_queue` 2104 B, `enable` 632 B, `shutdown` 632 B,
  `set_io_queue_count` 584 B, `identify_controller` 464 B.
  `Controller<_, 32>` is 5184 B, `Queue<_, 64>` 8136 B (64 slots × the
  64-byte SQE they keep until sent, plus two 128-byte PDU buffers).
* Miri: not run (no `unsafe` anywhere in the stack; the property test is
  the long pole).
* T4 (trace equivalence) is not claimed; the bring-up test pins Linux's
  command sequence and values instead.

## Performance

Not measured (benchmarks compile in the gate and are not run per change).
`benches/pdu.rs` measures CRC32C over 4 KiB and one Flush round trip over a
loopback stream, with and without header digests. By construction: no
payload copy in the driver (the stream reads into and writes from the
caller's buffers), one `write` per PDU header (header digest included),
the CRC computed over bytes as they pass (slicing by 8), slot lookup by
the low 12 bits of the command id.

## Integrating

1. Connect one TCP stream per queue to the target (port 4420; 8009 for
   discovery), `TCP_NODELAY`, no linger; implement `Stream` over it (a
   non-blocking socket's `read`/`write`, `EAGAIN` → `WouldBlock`, `EOF`/
   `ECONNRESET` → `Closed`). TLS, if used, sits inside your `Stream`.
2. `Config::linux(host_nqn, subsys_nqn, host_id)`, set `digests` if
   wanted; `Controller::<_, 32>::new(admin_stream, cfg)`, then `connect`,
   `enable`, `identify_controller` (a 4 KiB buffer), `set_io_queue_count`,
   optionally `configure_async_events`.
3. Per I/O queue: `Queue::<_, M>::new(stream, ctrl.io_queue_params(qid)?)`
   (`M` ≤ 64) and `ctrl.connect_io_queue(hal, &mut q)`.
4. Data path: `q.submit(nvme_spec::nvm::ReadWrite::new(..).read()?,
   Data::FromController(len))`, then `q.poll(&mut payload)` whenever the
   stream is readable or writable, until it returns `Ok(None)`. Map cids
   back to requests. Enforce `Timeouts::io` yourself.
5. Control loop: `ctrl.poll_admin(&mut NoData)` when the admin stream is
   readable, `ctrl.keep_alive(now)` at the deadline it returns,
   `ctrl.take_event()` after `poll_admin`.
6. On any error: `escalation(&e, attempts, ctrl.config())`. `Reconnect {
   after }`: wait, open new streams, `ctrl.reconnect(hal, s)`,
   `q.reconnect(s)` per queue (fail or retry the aborted cids), and run
   steps 2–3 again. `Remove`: give up.
7. Stop: `ctrl.shutdown(hal)`, then close the streams (`into_stream`).

## Known gaps

* No TLS (`nvme_tcp_start_tls()`) and no DH-HMAC-CHAP authentication: a
  Connect response asking for either is `Unsupported::Authentication`.
  TLS can live inside the caller's `Stream`.
* `MAXR2T` is 0 (one R2T in flight per command), `HPDA` 0, and a
  controller with `CPDA` ≠ 0 or `ICDOFF` ≠ 0 is refused, all as Linux.
* No discovery log page parsing (`nvmf_disc_rsp_page_entry`); a discovery
  controller can be connected (no Keep Alive Timeout) and its log read
  with `admin_command`.
* No Disconnect, no multipath/ANA, no `nvme_tcp_poll` busy-polling policy,
  no CPU affinity (`io_cpu`): the caller's scheduling.
* No per-command timeout bookkeeping inside the queue (Linux's blk-mq
  timer); the caller applies `Timeouts::io` and escalates.
* Commands submitted together are unordered (as on any NVMe queue); the
  target model executes in arrival order, so tests that depend on order
  complete one before submitting the next.

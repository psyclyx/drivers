# halos-qcom-cpas

Qualcomm camera power and AHB subsystem for Titan 520 and 545 with
CPAS 1.0 or 1.1, Titan 540 with CPAS 1.0 and, in the module `v1080`,
Titan 1080 with CPAS 1.0 (SM8850). Model-only: no silicon has run this
code. One owner handles the CPAS top window and a separate CAMNOC
window, or the two CAMNOC windows of Titan 1080. The driver and traffic
planner are allocation-free. There is no DMA.

## Scope

- Read both hardware IDs and capability bits. Refuse unsupported pairs
  before touching CAMNOC. Set CDM, OPE and one or three TFE priority,
  urgency and threshold registers. A caller can override individual
  port values.
- On Titan 545 with CSID 5.3, supply the full 4 KiB TOP aperture.
  Call `Controller::tfe2` after startup before probing the third decoder.
  `Tfe2::pixel_pipe` returns `None` for a disabled frontend. Otherwise pass
  the boolean to [CSID](../qcom-csid) as `Config::pixel_pipe`. A raw-only
  decoder must leave IPP registers untouched. The two other decoders
  are unaffected. The NoC priority registers remain independently present.
- Capture the full slave error report, including the 48-bit address,
  routing ID, opcode, memory attributes and error code. Read the logger
  before releasing the stalled transaction. Re-arm and return a
  snapshot to the owner for client notification.
- Poll Q-channel handshakes with bounded sleeps. Idle failure leaves
  the owner in `Quiescing` with clocks still required. Retry after
  draining clients and synchronizing IRQs. A timeout without QDENY is
  an error here even on Linux paths that only log it.
- Combine AHB performance levels, AXI average and peak votes, camera
  clock requests and per-path delayed bandwidth reductions. Publish
  direct clock requests and grouped bus votes with cancellation recovery.

- On Titan 1080 (`v1080::Controller`) handshake the real-time, offline and
  PDX NoC, set the arbitration of all 14 ports, capture slave and UBWC
  codec errors of both NoCs per interrupt line, move the priority tables
  of the front-end ports with their bandwidth (`SmartQos`), translate the
  addresses of ICP1, and request the power collapse of IPE and OFE. Votes
  and publication are the common modules. Their tree and tables come from
  the device tree of the board.

Register facts and algorithms come from downstream Linux
`techpack/camera/drivers/cam_cpas`, especially `cam_cpastop_hw.c`,
`cpastop_v520_{100,110}.h`, `cpastop_v540_100.h`,
`cpastop_v545_{100,110}.h`, `cpastop_v1080_100.h`, `cam_cpas_api.h` and `cam_cpas_hw.c`.
The dynamic level lookup follows `cam_cpas_util_get_ahb_level` and
`enum cam_vote_level` in `cam_utils/cam_soc_util.h`.
The TFE history window follows `cam_tfe_top_delay_bw_reduction` in
`cam_tfe_core.c`. TOP fuse offsets and precedence follow
`cam_tfe_csid530.h` and `cam_tfe_csid_hw_probe_init` in
`cam_isp/isp_hw_mgr/isp_hw/tfe_csid_hw`.

## Ownership and clock policy

Supply topology in child-before-parent order to `Votes::new`. Up to
64 nodes can form a forest. Each client ID 0 through 63 owns one or
more leaves. A port has no parent. A nonzero bus width factor marks a
candidate for the direct CAMNOC clock maximum. The alternative
interconnect mode returns a peak camera vote for each root.

`Votes::change` replaces one client's entire request. It checks
ownership and overflow, folds constituent paths together and computes
an external plan. Interleaving halves each camera contribution before
summing. Memory peak and average rates sum independently. Clock
calculation truncates percentage headroom to whole bytes per second
and rounds the final clock up to whole hertz. The optional
`History<P, W>` retains all P path rates from one winning sample over
W updates. Its default W is 12. Use immediate updates on start and
stop.

Apply the proposed `Change::after` votes through the caller's clock,
power and interconnect providers. Roll back partial changes using
`Change::before` on failure. Call `commit` after successful application.
Use `Controller::start` after establishing the initial resources and
before allowing clients to send traffic. With `Config::verify_active`
set, the caller must also supply a power sequence that asserts
QACCEPTN. Serialize owner operations. An IRQ handler can use a cloned
`IrqHandle` while running. Deliver snapshots to `on_irq` and synchronize
this handler before power transitions.

Stop sources and retire all outstanding traffic before reducing the
corresponding requests. For the final release, call `Controller::stop`
while votes are still applied. Only release clocks and the external
power domain after the idle handshake succeeds. A cancelled shutdown
can be retried.

### Bound clock and interconnect providers

For automatic publication, create a `publish::Manager` with a fresh
tree, its policy and `Bindings`. Set the top AHB output and pass one
`Level` per nonzero AHB identifier with its frequency floor and bus
request. For frequency-dependent clients, `Dynamic::level` looks up
an OPP ceiling and maps its voltage corner. An absent ceiling requests
Turbo and an unknown corner requests SVS, as in Linux.

Supply the interconnect vector order. It contains one `Route::Ahb`
and one `Route::Memory(root)` per tree root. With a direct clock policy
bind the CAMNOC AXI clock as well. Otherwise include one
`Route::Camera(root)` per root, carrying the corresponding camera peak.
All provider slots start released. Use a clock manager for shared
outputs. The vector can bind directly to `qcom_icc::Ports`.

1. Call `prepare` with the active level and full path list for a client.
   Release with `None` and an empty list after draining its traffic.
2. Pass the clock and fabric providers and their transports in
   `publish::Ports` to `publish`. The manager reserves enough bandwidth
   on each path for both allocations. It applies AHB increases before
   direct camera changes, lowers AHB afterward and releases excess
   bandwidth last. Only then does it commit the client tree.
3. On interruption or failure keep the same owner and providers.
   `pending` identifies the target and unconfirmed step. Recover that
   provider to its last acknowledged request, such as with
   `qcom_icc::Ports::restore` or `qcom_cc::Controller::restore`. Call
   `publish` again to resume. To abandon the change, call `rollback`
   then `publish`. A failed initial reservation can roll back without
   repeating a rejected vector.

The [provider test](tests/fabric.rs) exercises both real-time and
non-real-time camera routes, AHB configuration, GCC clock rounding,
lost RPM acknowledgements, stalled root updates and idle denial.
All bindings and traffic values in tests are synthetic.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Register and traffic arithmetic | T3 | Eleven Kani harnesses and seven property tests cover fuses, revision pairs, fault fields, overflow, clock bounds and client isolation |
| Voting | T2 | Six tests cover interleaving, external and direct modes, rollback, malformed topologies, independent clients and history |
| Publication | T2 | Nine deterministic tests cover two clock modes, missing slots, OPP fallback, partial failures, rollback, cancellation, `Send` and provider integration |
| Control | T2 | Seven scenarios cover five hardware pairs, live fuse checks, QoS overrides, logger capture, invalid versions, cancellation, QDENY, timeouts, readback and removal |
| Integration | T2 | Three tests cover fence and sync audits, removal across 91 accesses, `Send` and future sizes |
| Titan 1080 | T2 | Seven scenarios cover arbitration values, forced second handshakes, a busy NoC, errors of both lines, wrong revisions and dead enables, priority tables, address translation and engine collapse. Fence and sync audits with removal across 105 accesses, `Send` and future sizes |

On x86-64 debug with `ZeroMmio` and `NopHal`, start and stop futures
measure 424 and 320 B. Those of `v1080` measure 600 and 552 B. A two-path publication over recording providers
uses 256 B. `qcom_cpas_wasm_demo` exercises vote publication,
arbitration, fault capture and shutdown. Criterion targets compile for
fault handling and voting. No benchmark numbers are available.

## Known gaps

The model simulates power transitions, a sideband latch and a single
slave error record. Silicon timing, effective arbitration and actual
throughput remain unverified. The driver omits private test interrupts,
unsupported camera families and kernel-specific debug overrides.
Power domains, access gates, operating point tables, bandwidth provider
IDs, client wiring and secure services belong to the caller.

On Titan 1080 these parts of the Linux driver are left out:

- System cache slice activation. It belongs to the last-level cache driver.
- The domain resource voter and the CESTA debug readout of the camera
  resource manager, another device.
- Secure QoS programming through the secure monitor. The phone does not
  ask for it.
- The private test interrupts, the disabled AHB timeout source and the
  occupancy counters of the NoC, all debug features.

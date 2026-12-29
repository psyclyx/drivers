# halos-dwc3-exynos (`dwc3_exynos`)

## Scope and sources

Exynos9 integration of DWC USB 3.0 and USB 3.1. One controller shares a
Type-C connector and combo PHY with a DisplayPort source. The wrapper
resolves data roles, configures the core, orders external provider and
child lifetimes, and applies host suspend policy.

| Linux source | Functionality |
|---|---|
| `drivers/usb/dwc3/dwc3-exynos.c` and `core-exynos.h` | AXI and host timing, PHY settings, 19.2 MHz reference sequence, xHCI handoff and DMA width |
| `include/linux/usb/dwc3-exynos.h` | Link and low power timers |
| `drivers/usb/dwc3/dwc3-exynos-otg.c` | role arbitration, startup, disconnect, live PIPE control |
| `drivers/usb/host/xhci-exynos.c` | USB2 companion power, audio and hub remote wake policy and ReWA |

## Layout

* `regs` is an audit map over the common DWC3 aperture. `setup` updates
  the shared controls with masked readback. Host setup clears INCR after
  enabling the permitted fixed bursts. Gen1 forcing is re-evaluated
  across speed changes.
* `wire` selects revision workarounds and the effective USB allocation.
  `topology` reduces a complete host device snapshot into wake and
  companion power decisions. `ctrl` coordinates both kinds of change.
* `model` combines the DWC3 and xHCI models with ordering checks for the
  providers, clock-gated access, refused transitions and lost writes.
  Its shared `sim::Presence` lives in the DWC3 model. Removal also
  reaches xHCI and stops event DMA and interrupt delivery.
* The wrapper owns no interrupts or DMA buffers. The USB child owners
  have their own register maps, command rings, queues and IRQ handlers.

## Integration

1. Resolve platform providers, timing, clock rates and integration
   properties. Map the whole core aperture, starting at xHCI, and apply
   a 36-bit DMA mask to coherent and streaming allocations.
2. Feed `Route::resolve` debounced extcon or Type-C role indications,
   orientation, maximum speed and any negotiated DP assignment.
   `switch` accepts the resulting option directly. Power role and VBUS
   sourcing remain separate decisions.
3. Implement a bounded `async |request| -> bool` with cancellation-safe
   provider operations. Return true after completion and false with
   unchanged resource state. Optional absent resources can succeed.
   `hw::lifecycle::Votes` marks an interrupted request as unknown.
   Confirm the new target idempotently on the next provider call. The
   wrapper resolves gated-clock uncertainty before accessing registers.
   Keep role, core, DP and PHY changes serialized.
4. For `Phy` call the PHY owner with deferred PIPE startup, then enable
   PIPE on its own request. On `Display` reserve the DP lanes and apply
   the initial mux, restoring the USB configuration on release. Do this
   before starting a child for a changed allocation. Four DP lanes
   limit USB to high speed. Quiesce a running USB connection around
   shared mux changes and end DP streaming before replacing or releasing
   its assignment. A DP vote prevents dynamic PHY shutdown.
5. Start the generic DWC3 owner on `Core` with `Route::effective`, then
   select the role on `Port`. Apply `Request::host` to the xHCI child.
   On `Transport` connect the gadget or run xHCI. Reclaim borrowed DMA,
   stop traffic and synchronize IRQs before releasing it. See
   `tests/common/children.rs` and `tests/stack.rs` for the complete callback pattern.
6. Forward peripheral speed changes to `connected`. Rebuild `Topology`
   after host changes. Add configured descendants as indirect devices.
   Supply any caller-approved autosuspend exceptions explicitly.
   `PortOff` gates the SuperSpeed companion via xHCI. If a particular
   PHY supports manual RX detect gating, implement that in this callback.
7. For application processor sleep with active offloaded audio, confirm
   the remote producer has valid endpoint loans, for example with
   `aoc_usb::Controller::host_sleep`. Keep xHCI and all DMA mappings
   live. Use `park_host` to block conflicting changes while the remote
   stream runs. This requires an audio device and a topology that allows
   processor sleep, including every hub descendant. On wake `resume`
   restores local ownership without issuing any power callbacks. Verify
   the remote boot generation before continuing.
   For retained USB suspend, save xHCI state or quiesce the gadget on
   `TransportSleep`, retain the core on `CoreSleep`, arm the indicated
   PHY `Assist` and route wake interrupts. A DP assignment keeps clocks
   available. When releasing `WakeIrq`, mask and drain the routed
   lines. Capture pending HS and LFPS sources separately with the
   handle for the current suspend interval. On `Assist` release,
   complete queued wake snapshots and hand control back to the link.
   Use `abort` to cancel wake assist when system suspend is abandoned.
8. On startup failure the wrapper attempts to unwind. After a failed
   in-place change, release active DP traffic and call `stop`. Retry a
   refused release with `stop`. After isolation and permanent removal,
   use `release_removed` with callbacks that release only software state.

## Negotiated DisplayPort

`tests/alt.rs` binds a real TCPCI owner and PD worker to the USB and
display controllers through their provider calls. For a DP Configure
or Exit, stop video before applying `Route::isolated`, release LINK and
isolate the sideband switch. The temporary route retains a USB2 role
only while attached. After the peer and any active cable acknowledge
a DP assignment, vote for the AUX supply, route SBU and apply the new
allocation. Start LINK in the display callback. Run receiver discovery
and training only on HPD high, and service pulses over AUX. Restore
the original USB route on explicit exit. A detach skips all PD commands
and ends local traffic. The fixture includes a failed voltage change and
recovery of the shared rail before unwinding the accepted mode.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Whole crate | T0 | no_std, unsafe forbidden, clippy, bare metal, wasm32 and docs |
| Connector, revision and power policy | T3 | 4 Kani harnesses and 3 property tests |
| Roles | T2 | 6 tests covering either core family, role and speed changes, DP sharing, timing and provider rollback |
| Cancellation | T2 | 96 provider boundaries from host startup through retention, role switch and gadget shutdown |
| Power | T2 | 6 tests covering active audio parking, ordinary and shared retention, remote wake, cancellation and hub descendants |
| Child integration | T2 | real DWC3 and gadget, running xHCI with state loss and restore, combo PHY, DP mux and ReWA |
| DMA | T2 | `tests/dma.rs` runs gadget enumeration and bulk transfers at both speeds around an xHCI session. A configured SuperSpeed device survives power gating with a SysMMU v9 mapping restored before wake. Audits cover the shared DWC3 and xHCI window |
| DP negotiation | T2 | 3 tests across both orientations with TCPCI PD, shared voltage, AUX routing, active cable, live assignment changes, EDID, training, video, HPD IRQ, exit and removal |
| Boundaries | T2 | 4 tests covering register audit, every-access removal, interruption and isolated shutdown |
| Future placement | T1 | 1 Send test |

26 integration tests. After the checked xHCI handoff and deferred
wake changes, Miri passed the six power tests and the combined stack
scenario, including aborted suspend and simultaneous HS and LFPS wake.
Use `PROPTEST_CASES=4` under Miri.
Run `dwc3_exynos_wasm_demo` in Wasmtime for the
role and shared-retention sequence. Debug future sizes in bytes with
`NopHal`, `ZeroMmio` and a ready provider are 408 for start, 472 for
switch, 264 for ports, 232 for restart_pipe, 152 for connected, 328 for
suspend, 288 for resume, 360 for stop and 248 for release_removed.
The criterion benchmark builds. No timings have been recorded.

## Known gaps

One dual-role port. The 1.80a–1.90a DWC USB 3.1 frame and link recipes
assume a 19.2 MHz reference. The platform supplies clock frequencies,
memory protection and idle or latency policy. Link training and PD
negotiation belong to their respective owners. No validation on
physical hardware or against captured Linux traces.

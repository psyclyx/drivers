# halos-qcom-pas

Qualcomm Peripheral Authentication Service for secure peripheral firmware
and remote processors. Linux references include
[peripheral-loader.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/peripheral-loader.c),
[subsys-pil-tz.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/subsys-pil-tz.c),
[the PAS transport](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/firmware/qcom_scm.c),
[Q6V5 PAS](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/remoteproc/qcom_q6v5_pas.c),
[PIL information format](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/peripheral-loader.h),
[IMEM record storage](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/remoteproc/qcom_pil_info.c)
and [MDT loading](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/mdt_loader.c).

## Integration

1. Reserve physically contiguous image and page-aligned, uncached
   metadata buffers. Supply physical addresses in the monitor's domain.
   A VM grant requires an additional 64-byte-aligned assignment list.
   The primary image contains the PAS memory window including any
   configured tail. Fixed loads outside the window can use additional
   disjoint mappings. All windows must be dedicated to the controller.
2. Supply the authenticated-image policy, PAS ID and physical memory
   mappings. `Config::processor` waits for ready and handover edges.
   `Config::firmware` releases the proxy after authentication. Use
   `Setup::Relocated` for monitor variants that omit a fixed memory setup.
3. Bind a running `scm::Scm`, power provider and sideband. `power::Votes`
   aggregates clock and regulator requests across the proxy, persistent
   and secure-call groups. Use `port` for separate connections or `shared`
   for supplies and clocks on a common transport such as RPM. Keep the
   vote state between bindings. If an operation is interrupted, drop the
   ports, restore the affected providers and bind the same clients again
   before shutdown. When interconnect bandwidth is also required,
   create a dedicated `power::Reservation` for each route and list the
   vote groups using that route. `Reservation::LINUX` requests the
   downstream peak of `u32::MAX` kB/s. Lend the underlying power provider,
   interconnect path and its bus with `port`. The returned `Fabric`
   enables the path before requesting clocks and supplies, then releases
   it after the last user disables those resources. Preserve the same
   reservation and provider bindings through cancellation and recovery.
   An uncertain bandwidth request sets `granted` to `None`. Recover the
   provider before retrying the vote or its release.
4. Use `Smp2p` with an `ipc::Signals` port connected to the selected
   SMEM entries. Subscribe to rising edges of the configured masks.
   Feed separate physical watchdog events with `latch`. Clear previous
   boot events at the source before reuse. A simple `Signals` latch
   suffices for a peripheral without a force-stop line.
5. Build an `mdt::Plan` from a split or embedded image. `boot` validates
   every destination before I/O, publishes metadata and requests memory
   setup. Optional hypervisor sharing temporarily permits the host and
   target to access the primary region. The driver writes initialized
   bytes and BSS, releases host ownership, then asks firmware to
   authenticate and release reset. Only successful readiness starts
   normal client access.
6. Call `poll` on interrupts and at `proxy_deadline` for timed handover.
   After a crash, quiesce dependent services and DMA before secure
   shutdown. An orderly stop requests a force-stop acknowledgment and
   reports timeout separately from secure shutdown failure.

## SM8850

`Subsystem` has the constants of the five processors: PAS IDs, SMEM items, signal
masks, minidump entries and the load state message for the always-on
processor. `config` and `tree` turn one into the settings of its images.
The references are `qcom_q6v5_pas.c` and `qcom_spss.c` in
`drivers/remoteproc` of the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

- **ADSP, CDSP, modem, SoCCP:** their device tree is a second image with a PAS ID of
  its own. `Paired` starts it first and stops it last.
- **Modem:** its shutdown is refused while it still decrypts, so it is
  repeated for up to 20 s. Give its two extra regions to VM 15 around the
  boot with `scm::memory::assign`.
- **SoCCP:** the bootloader starts it. `Paired::attach` takes it over if it is ready
  and answers a ping. Boot it only after a crash.
- **SPSS:** it has no SMP2P. `Spss` reads its signals from registers and
  implements `Sideband`. Call `spss::share_rest` once before the first
  boot, for the memory behind its image.
  [qcom-spcom](../qcom-spcom/) talks to it.

After a crash release the hardware lock of the dead host with
`qcom_smem::Controller::bust`. The wake and sleep requests to the SoCCP are
in [qcom-smp2p](../qcom-smp2p/). The board names no lines for them, so nothing here uses them. `qcom,extra-size` of
the SPSS is not used.

## PIL relocation records

If firmware uses the shared PIL IMEM table, map its dedicated word-aligned
window and start one `imem::Table` at cold boot while all processors are
stopped. Supply the actual byte count. The table accepts one to sixteen
20-byte entries. Each name occupies a stable slot for the table lifetime.
Use one to seven printable characters with C-string firmware. The alternate
fixed-width format also supports exactly eight characters.

Before boot, call `publish_record` with the authorized name and same MDT
plan. The driver validates every destination, writes two address words
even for odd slots, then commits the size with readback. The record covers
the primary image excluding the optional PAS tail. A range containing an
all-ones field fails validation so a removed window stays distinguishable.
After secure shutdown or a rejected boot, call `clear_record` on the
same table to clear size and address and retain the name. Retry any failed
clear before recovering buffers. Failed publication may also require this
step, indicated by `record().is_some()`.

## Recovery

An ordinary boot error triggers shutdown and vote release. After an
interrupted operation, retry immediate shutdown with the same providers.
A lost SCM reply retains all memory and blocks further secure commands.
Resume the monitor continuation or establish that the call was rejected.
Supply the actual final reply to `resolve`, or `None` for a confirmed
rejection. Then retry shutdown. If the result cannot be established,
keep memory pinned pending platform recovery. Recover buffers only with
`into_buffers` after secure firmware and all VMs have released them.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Range and signal invariants | T3 | Eight Kani harnesses, arbitrary edge masks and interconnect group selection and shared supply and clock maxima |
| Image, power and ownership sequencing | T2 | Monitor model checks metadata and payload bytes, BSS, ownership lists, cancellation, rejection and late completion |
| [SM8850](tests/canoe.rs) | T2 | Twelve tests on paired images with every failure and cancellation, modem refusals, attach, secure processor signals and shared carveout, with audit and removal |
| PIL and SCM bandwidth | T2 | Shared votes, cancellation, partial releases, firmware lifecycle and real Qualcomm ICC and RPM clock providers |
| [PIL power over RPM](tests/rpm.rs) | T2 | Two railway LDOs and a shared clock, including all 24 cancellation boundaries around RPM messages |
| Secure transport and SMP2P | T2 | Real SCM adapter plus SMEM and IPCC, ordering audits and surprise removal at 18 and 38 accesses |
| IMEM image metadata | T2 | Byte differential, lost writes, interrupted publication, late shutdown and removal at all 40 accesses |

All 53 tests passed natively and under Miri with four randomized
cases per property. The WASI demo exercises boot and
shutdown over a synthetic monitor. Debug x86-64 Send futures with
HostDma, NopHal and scripted providers occupy 1248 bytes for boot, 240
for polling, 744 for shutdown, 160 for support discovery and 224 for an
interconnect vote. Paired images take 2192 bytes for boot, 408 to attach and 976 for shutdown. The
signal-decoding benchmark compiled without timing measurements.

Image lookup, secure keys and validation, the interconnect topology,
firmware-specific watchdog routing, platform restart policy, crash dump
storage and client teardown stay outside this driver. Verification used
simulation. No hardware or signed production firmware was available.

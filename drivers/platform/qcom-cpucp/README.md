# halos-qcom-cpucp

The control processors of the SM8850 (Canoe, mainline name Kaanapali) CPU
subsystem. CPUCP runs the memory latency governor and other algorithms, PDP0
sets the clocks of the CPU clusters. Both take SCMI messages in shared
memory, with doorbells in a mailbox.

- `Sender`, `Receiver` and `Irq` are the two directions of the mailbox.
- `Agent` sends one SCMI command and polls for the reply. `Inbox` takes
  events from the other direction.
- `Perf` sets, reads and limits the clock of a CPU cluster. `FastLevel`
  does the same with one register write, from the scheduler.
- `Vendor` sets parameters of the algorithms in CPUCP.
- `Vendor::port` is the `scmi::Firmware` port of one algorithm, for a driver
  whose device the firmware runs, such as `halos-coresight-uetm`.
- `log` finds and copies the text logs.
- `vendor::mpam` divides the CPU caches, the bus and the system cache between
  partitions, and reads their monitors.
- `telemetry` reads the counters of the subsystem, among them the sleep
  statistics of each CPU, cluster and the whole (`cpuss-sleep-stats-v6`).

This is a new crate, as no existing driver has this mailbox or speaks SCMI.
The formats of the standard are in `halos-scmi`.

## Sources

| Part | File |
| --- | --- |
| Mailbox | `drivers/mailbox/qcom-cpucp-mbox.c`, vendor `drivers/soc/qcom/qcom_cpucp.c` |
| Commands over shared memory | `drivers/firmware/arm_scmi/shmem.c`, `mailbox.c`, `driver.c` |
| Performance domains | `drivers/firmware/arm_scmi/perf.c` |
| Parameters | vendor `drivers/firmware/arm_scmi/qcom_scmi_vendor.c` |
| Memory latency governor | vendor `drivers/soc/qcom/dcvs/memlat.c`, `pmu_scmi.c` |
| Cache heuristics | vendor `drivers/soc/qcom/llcc_heuristics.c` |
| Hints, logs | vendor `drivers/soc/qcom/cpucp_fast.c`, `cpucp_log.c` |
| Partitions | vendor `drivers/soc/qcom/mpam/`: `mpam.c`, `cpu_mpam.c`, `platform_mpam.c`, `mpam_msc_slc.c` |
| Counters, sleep statistics | vendor `drivers/soc/qcom/cpuss_telemetry.c`, `qcom_cpuss_sleep_stats_v4.c` |

Mainline 7.4-rc2 and the OnePlus kernel for the SM8850 (6.12).

## Channels of the phone

| Processor | Channels |
| --- | --- |
| CPUCP | 0 requests, 1 log, 2 events, 7 migration hints |
| PDP0 | 0 requests, 1 events, 2 log |
| PDP1 | 3 log, in the receive registers of PDP0 |

PDP0 has two performance domains: 0 for CPUs 0 to 5, 1 for CPUs 6 and 7.
All memory latency monitors of the phone run in CPUCP
(`qcom,cpucp-enabled`), so there is no governor loop on the CPU side. The
limits statistics of the vendor (`lmh-stats`) only sum up
`perf::Event::Limits`.

## Layout

| File | Contents |
| --- | --- |
| `src/mbox.rs` | doorbells |
| `src/agent.rs` | one command at a time, events |
| `src/perf.rs` | performance domains, fast channel |
| `src/vendor.rs` | protocol 0x80 |
| `src/vendor/memlat.rs` | memory latency governor |
| `src/vendor/misc.rs` | counters, cache slices, trip temperature, hints, log levels |
| `src/vendor/mpam.rs` | memory partitions and monitors |
| `src/vendor/port.rs` | port of one algorithm for other drivers |
| `src/log.rs` | text logs |
| `src/telemetry.rs` | counters, sleep statistics |
| `src/regs.rs` | registers |

## Verification

Model-only. No SM8850 has run this driver.

| T1 | T2 | T3 |
| --- | --- | --- |
| 1 property: events of any length | 29 [model tests](tests/) with removal at each of 272 accesses, and at each of 432 for a trace monitor behind the port | 5 [Kani proofs](src/proofs.rs): log bounds, counter map, hints, monitor memory |

Futures: `Perf::start` 576 bytes, `Perf::set` 560, `Perf::levels` 1064,
`Vendor::stop` 760, finding a trace monitor 832. A WASI demo is in `model/examples` and a benchmark in
`benches`.

## Differences from Linux

- A command is polled each 5 us in place of the reply interrupt.
- `Irq::take` clears only the channels it was asked for, because PDP0 and
  PDP1 share the receive registers.
- Linux waits for steady counters without a limit. The driver gives up
  after 10 ms.
- `Receiver::start` drops rings from before the driver.

## Known gaps

- The units and ranges of most parameters are known only to the firmware.
  The driver sends what the caller gives.
- Left out, as the phone has no node for them or they are for debugging:
  C1 DCVS, dynamic prefetch, bandwidth profile,
  frequency statistics.
- Partitions: the names of the system cache clients are not read, as the
  device tree has them. The caller keeps to the number of monitors of each
  kind. The bandwidth limit of the compute DSP goes over GLINK
  (`mpam_rpmsg.c`) and is left out. Partition numbers of tasks and the
  MPAM registers of the CPUs belong to the scheduler.
- The unit of the sleep times is not in the sources.
- The SCMI clock protocol has a node, but no user on the phone.

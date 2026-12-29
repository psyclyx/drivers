# halos-qcom-imem

Records in the internal memory of Qualcomm processors through which the kernel,
the boot code, the modem and debug tools leave each other notes. Each is
a child node of `qcom,msm-imem`. The references are in the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).

| Node on the SM8850 | API | Linux |
| --- | --- | --- |
| `dload_type@1c` | `download::Target` | `drivers/power/reset/qcom-dload-mode.c` |
| `diag_dload@c8` | `usb::Identity` | `drivers/usb/dwc3/dwc3-msm-core.c` |
| `boot_stats@6b0` | `boot::Stats` | `drivers/soc/qcom/boot_stats.c` |
| `kaslr_offset@6d0` | `kernel::Slide` | `drivers/soc/qcom/qcom_cpu_vendor_hooks.c` |
| `pil@6dc` | `remote::timeouts_disabled` | `drivers/remoteproc/qcom_pil_info.c` |
| `modem_dsm@c98` | `remote::modem_partitions` | `drivers/remoteproc/qcom_q6v5_pas.c` |

`download::Dump` is the dump mode of the same driver. It is a register
behind the secure monitor, on the SM8850 at 0x1fd9000, and not in this memory.

Other nodes have drivers already: `mem_dump_table@10` in
[qcom-memdump](../qcom-memdump/), `pil@94c` in [qcom-pas](../qcom-pas/) and
`restart_reason@65c` in [qcom-pshold](../../power/qcom-pshold/). The vendor kernel has no
user of `sys_dbg@af8`.

## Integration

1. Map each node and pass its size.
2. Set a `Dump` mode at boot if crashes shall be dumped, and `Dump::None` before
   an orderly restart. The `Target` says where the boot code puts the dump.
3. Publish the `Slide` if crash tools need it. Everything that can read this memory
   then knows where the kernel is.
4. Do not trust the modem partitions. Dump only what lies in memory assigned to the
   modem.
5. Store the USB identity when the diagnostic function of vendor 0x05c6
   is connected.

Magic numbers are cleared before a record changes and written last. Linux
writes the one of the slide first and the USB record in one copy.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Any serial number is stored and padded |
| T2 | Nine tests in all, with the memory of the SM8850 and a monitor: every record at its place, unknown values, stuck words, refused, lost and dropped monitor calls, loss of the device at each of 100 accesses, fence audit |
| T3 | Three Kani harnesses for partitions, words and times |

Send futures take 200 bytes to set the dump mode and 200 to read it.
The WASI demo leaves the notes of one boot. Benchmarks compile only. Nothing ran on
hardware.

## Known gaps

The emergency download mode is left out. So is the request to the secure monitor
that turns its watchdog debugging off, which Linux sends when it enters that mode and
when dumps are disabled. When the modem writes its partitions is not known. Linux
reads them once while its driver probes.

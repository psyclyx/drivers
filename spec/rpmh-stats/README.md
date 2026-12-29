# halos-rpmh-stats

The 32-byte Qualcomm subsystem sleep record used by
[`rpmh_master_stat`](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom)
and `subsystem_sleep_stats`. The SMEM partition and controller belong
to the platform. Select an item from `item`, obtain a synchronized
`hw::DmaBytes` view, and use `Record::parse`. Include ongoing sleep with
`observe` and pass consecutive observations of the same master to `since`.
The caller reads the firmware-domain timer and discards old observations
at a restart. Conversion preserves subsecond intervals. It rejects a zero
frequency, counter reversal, arithmetic overflow or inconsistent residency.
The wire format lacks an atomic generation field. Use stable snapshots and
the platform's synchronization rules for live firmware.

Five native tests cover wire and DMA parity, timer units, ratios, ongoing
sleep and counter errors. Five Kani harnesses check offsets, layout,
open intervals, monotone differences and completed periods.

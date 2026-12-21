# interconnect

One bound path per client with sustained and peak rates in bytes per second.
Providers choose routing, aggregation scope and clock sequencing. The optional
devfreq adapter rounds the peak to an operating point then converts both
fields through decimal kB/s, as in Qualcomm's
[devfreq_icc.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/devfreq/devfreq_icc.c).

Use `Path<B, Traffic>` on a fabric that carries separate read, write,
peak and real-time reservations. `Traffic::checked_add` sums simultaneous
streams, including their peaks. `Traffic::OFF` releases the reservation.
`interconnect_model::Directional` records these requests.

Use `Path<B, [Bandwidth; N]>` for a provider that can commit several
bound paths together. `Table::new` validates caller-supplied rows with
strictly increasing keys. `exact` resolves discrete operating modes.
`ceiling` selects the first sufficient threshold and clamps above the
highest row as in Linux `sdhci_msm_bus_get_vote_for_bw`. Every row is in
the binding's path order and carries bytes per second. Recover the path
provider after a lost or cancelled request before changing another vote.

Properties and Kani cover aggregation overflow, units and operating point
selection, including exact and clamped vectors. Provider tests exercise binding and request lifetimes. No hardware,
control futures or benchmark targets in this crate.

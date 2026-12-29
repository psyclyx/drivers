# halos-gs-ppc

## Scope

Google SoC bus performance counters and adaptive MIF and INT clock
requests. Register programming follows [gs-ppc.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/gs-ppc.c).
The measurement window, hysteresis, idle threshold, high load floor and
delayed release follow [governor_simpleinteractive.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/governor_simpleinteractive.c)
and [gs-devfreq.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/devfreq/google/gs-devfreq.c).

## Integration

Supply powered register windows in group order. Each group contributes
the complete snapshot of the channel with the highest PMCNT1. The
later channel wins a tie. A capture stops the whole set before the
first read and restarts it after the last. Reset mode gives each window
fresh counts. Continuous mode exposes the physical readings in
`Sample::raw` and computes interval deltas modulo 2³² for the governor.
Choose an interval that allows fewer than 2³² events per counter.

Provide the target loads in parts per thousand, the optional descending
MIF to INT table, delay ranges and clock limits. The default history
has ten slots including a spare. At each poll pass the actual memory
clock in kHz. Honor the returned timer deadlines and apply the plan on
a dedicated `clock::Pair`. If a vote fails, recover the provider before
restoring the previous pair. Release both votes on shutdown. Reinitialize
the load history when restarting after a power loss.

## Verification

T1 checks interval arithmetic, bank partitioning, scaling and QoS
against independent models. T2 checks clocked counters, failure
recovery, a full ACPM frequency vote with the DVFS service model,
WASI and removal at all 72 register accesses. A separate differential
run compared one million measurement windows against the compiled
LineageOS load calculation. T3 checks counter rollover, layout,
selection, scaled load bounds and clamping. Local control and sampling
are synchronous. Criterion covers selection and load conversion.

## Known gaps

Event routing, timer jitter and actual throughput need hardware
validation. The caller handles polling and power, including idle
deferral. The model uses synthetic event counts.

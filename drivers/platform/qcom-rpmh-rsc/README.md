# halos-qcom-rpmh-rsc

## Scope

Qualcomm resource state coordinator, the way every clock, rail and bus
vote leaves the processor on RPMh platforms. After
`drivers/soc/qcom/rpmh-rsc.c` and `rpmh.c` of
`android_kernel_oneplus_sm8850` (b41ca28f) and of mainline. Covers block
versions 2 and 3, and on SM8850 `rsc@18900000` DRV 2 (applications) and
`rsc@9545000` DRV 0 to 2 (camera, with hardware channels).

`qcom-rpm` drives the older SMD RPM, a message channel to a firmware.
Here the driver writes addresses and values into registers, so this is a
separate crate.

## Layout

| Module | Contents |
|---|---|
| `tcs` | TCS groups, kept votes, slot assignment |
| `regs` | register layouts of both versions |
| `ctrl` | `Controller`: active requests, `flush`, hardware channels, fast path |

`Controller` implements `rpmh::Rpmh` and `rpmh::FastPath`. `R` is the
number of resources with kept votes and `B` the size of a batch. Call
`flush` from the last processor before it powers down and do not sleep if
it fails.

Where it differs from Linux:

- Every wait has a bound. Linux polls for a free TCS and for the camera
  channel without one.
- A timed out or dropped request keeps its TCS until the hardware
  completes it. Linux reuses the request memory.
- `flush` checks that the votes fit before it changes a TCS.
- All parts of an active batch are sent, as in mainline. The vendor
  `rpmh_write_batch` sends only the first part.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| TCS groups, slots | T1, T3 | three Kani proofs |
| Votes, sleep and wake | T1 | property test against a map, with and without own active TCSes |
| Request flow, channels, fast path, faults | T2 | thirteen model tests, one of them with the memory votes of `rpmh::dcvs` |
| Ordering, removal | T2 | audit and removal at every access for both RSCs |

The model rejects a trigger on a busy TCS, two requests for one resource
in flight, and a mode change before the trigger is cleared. Also a `Send`
test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- The debug dumps (`rpmh_rsc_debug`) and the IPC logs are left out.
- `rpmh_rsc_init_fast_path` uses one TCS, and so does `arm`. A second
  fast path TCS stays unused.
- Whether the solver may be used on the application RSC is for the
  platform to decide. `solve` only stops active requests.

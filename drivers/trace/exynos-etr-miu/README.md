# halos-exynos-etr-miu

## Scope and Linux files

The GS101-compatible ETR memory interface unit exposes a trace stream
to a USB bulk IN endpoint. Register offsets, transfer blocks, the two
alternate settings and drain timing follow
[f_etr_miu.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/usb/gadget/function/f_etr_miu.c).
The ETR peer window and the CPU idle constraint on affected silicon
follow the external ETR path in
[exynos-coresight-etm-zuma.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-coresight-etm-zuma.c).

## Layout and ownership

Supply the ETR write aperture as a bus segment. `Ports` holds the two
addresses the USB controller reads. `Ports::GS101` uses the hardware
values from the vendor driver. The apertures may belong to different
address spaces. The MIU programs a 64 KiB normal TRB followed by a link
back to the first entry. It restores the hardware ownership bit before
each new transfer. There is no CPU-managed payload ring.

## Integrating

Route only authorized trace sources. Use `Function::descriptors` to
populate the composite configuration at each supported USB speed.
Reserve the logical IN endpoint and its physical DWC3 index exclusively.
Implement the idempotent provider for `bind`, `set_alt` and `stop`.

| Request | Platform operation |
| --- | --- |
| Access | Hold power, clocks, the ETR Q-channel and any required CPU idle restrictions |
| Trace | Start the peer sink and upstream route. On release, stop the sources and quiesce the sink |
| Endpoint | Configure the reserved endpoint and start the external descriptor chain. On release, end the transfer and disable the endpoint |

See [the integration test](tests/bridge.rs) for `coresight_tmc` and
`dwc3` calls. A real system supplies the device mappings. The test
mirrors the two ports between simulator buses.

Setting zero leaves the function bound. Setting one starts the USB
endpoint. Stop retires the endpoint and the trace path before draining
and releasing access. Retry `stop` after failures or cancellation. Use
`after_isolation` only after platform isolation has retired every
pending bus transaction.

## Verification

| Tier | Coverage |
| --- | --- |
| T1 | Generated bus address pairs, descriptor sizes, speeds and endpoint assignments |
| T2 | 11 tests including a 64 KiB CoreSight-to-DWC3 transfer, fence and sync audits, 31 removal points, 16 provider interruption boundaries, refusal and drain recovery. Miri passed |
| T3 | Three Kani harnesses for port separation, handoff and descriptor bounds |
| Reference | Compiled vendor TRB writes matched all eight words. The C USB tables with 64-byte full-speed autoconfiguration matched 15,360 interface, endpoint and speed combinations |

WASI exercises bind, stream and release. The native Send futures measure
288 bytes for bind, 304 for alternate selection, 224 for drain and 328
for stop or isolation. The descriptor benchmark builds without a timing run.

## Known gaps

The host controls authentication, trace selection, clock and power
arbitration, composite setup dispatch and DWC3 recovery. The simulator
checks the exposed port contents and transfer chain. It does not model
continuous trace rates, electrical signaling or clock domain crossings.
No physical hardware was tested.

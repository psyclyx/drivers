# halos-scm

Qualcomm Secure Channel Manager request formats and memory transactions.
The [SCM driver](../../drivers/security/qcom-scm/) implements the monitor
transport. Clients use the `Scm` trait and own any longer-lived grants.
See Linux `drivers/firmware/qcom_scm.c` and the individual service
references in [the source](src/).

## Integration

Start the transport and serialize its scratch storage. The transport
may yield before retrying a rejected request. After firmware accepts
a request, complete the exchange before yielding to another caller.
The service owns the final interpretation of returned registers.

Use `memory` to construct and publish assignment lists. Supply pinned
physical addresses and keep every descriptor and payload valid until
the operation completes. The [secure buffer driver](../../drivers/security/qcom-secure-buffer/)
coordinates these transitions. Use `bridge` for shared-memory registration
and `display` for display stream handoff. Revoke outstanding grants before
releasing the memory or stopping the transport.

`aperture::set` routes one context bank of the GPU's SMMU to the command
processor. Without it the first page table switch faults or hangs the
GPU. Repeat it after the SMMU or GPU loses power. If the monitor stays
busy through the transport's own retries, the whole call is made once
more, as the vendor GPU driver does. Success is the transport status: the
returned words are ignored there and here. See
`__qcom_scm_kgsl_set_smmu_aperture` in Linux `qcom_scm-smc.c`.

`service::gic_cpu_class` puts a CPU into class 0 or 1 of the interrupt
controller, once for each CPU at boot. The GIC driver then limits a shared
interrupt to a class. See `qcom_scm_set_gic_cpuclass` and
`gic_intr_routing.c` in the SM8850 kernel. The call has not run on hardware.

## Verification

[T1 tests](tests/) cover descriptors, bridge requests, register access
and multimedia arguments. The [model](model/) supplies the service
boundary for T2 driver tests. [Ten T3 proofs](src/proofs.rs) cover
argument bounds, VM masks, page ordering, media windows, the aperture
words and the GIC class call. The aperture command has not run on hardware. The caller
validates firmware availability and resource ownership on hardware.

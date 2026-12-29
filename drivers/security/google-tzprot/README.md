# halos-google-tzprot

Client for the Google Trusty media protection service.
[LineageOS tzprot.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/gsa/tzprot.c) drives engine protection
requests. [tzprot-ipc.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/gsa/tzprot-ipc.h) also defines the
packed histogram response. Use that command only on firmware providing
it. The CAL 9865 display driver normally requests bins through SMCCC.

## Integration

Connect the caller's Trusty packet channel to `PORT`, then pass it to
`Controller::new` with the channel limits. Serialize engine and buffer
ownership across all connections. Firmware decides whether to accept
each transition. Check for a successful acknowledgement before using
or releasing resources. When a wait is interrupted, `finish` resumes
the same transaction. Only queued operations can be cancelled. Close a
failed connection and reconcile the engine state before reusing it.

## Verification

T1 checks the 12-byte command union, 520-byte response, direction,
signed status and endianness. T2 covers latency, refusal, cancellation,
malformed replies, loss of the endpoint and a complete virtio Trusty
session with DMA audit and removal at every monitor access. T3 proves
both request layouts and response matching. The service model tracks
engine state and supplies synthetic bins. Physical enforcement, platform
policy and physical-device testing are outside the model.

The debug x86-64 Send futures measure 376 bytes for protection, 392 for
histogram readback and 312 for finish. The Criterion target builds
without timings. `google_tzprot_wasm_demo` exercises both commands.

# halos-gcip

Wire formats and checked address arithmetic for the Google Common IP
accelerator firmware interface. The library uses no allocator and performs
no register, DMA synchronization or authentication operations.

## Interfaces

* `image` reads both legacy generations, delegated signatures and the
  extended post-quantum header. It validates target, configuration bounds,
  permissions, mapping sizes, host-visible IOVA overlap and 36-bit address
  arithmetic. A protected image exposes only shared fixed mappings and
  nonsecure scratch requests through `Config::host`. The backing for
  scratch entries is a byte offset into caller-granted storage.
* `ring` validates explicit wrap bits and non-power-of-two queue capacities.
  Invalid pointers or impossible consumer progress produce an error.
* `kci` encodes control requests, including exchange, telemetry, client
  allocation, offload links, thermal control and device properties. Scratch
  input and output sizes are separate. Response decoding retains firmware
  statuses and reverse commands even when a type is unknown.
* `uci` and `extra` encode DSP client commands, inter-IP fence notifications
  and aligned supplementary objects. `Additional::emit` writes directly to
  caller storage, including zero padding between arrays. A consumer can use
  `View` to validate the same v0 layout before walking it.
* `vii` handles standard TPU client packets. The runtime is responsible for
  payload semantics. The host assigns identities and checks memory grants.
* `usage` iterates bounded v2/v3 metric reports, accepting longer compatible
  records. `telemetry` reads raw traces and wrapped log entries from slices or
  `hw::DmaBytes`. Only publish a new head after consuming the record.

## Boundaries and sources

A parsed image describes a request for resources. The embedding must check
each region against authorized storage, authenticate the exact header and
body, and retain the mappings until the processor and DMA are quiescent.
`Image::body` covers all bytes after the actual header. The signed length
field is exposed separately. A short standard image is readable because
all format probes are bounds checked, including the probe for an extended
header. Secure loader support for a particular format is a platform
capability. This crate does not validate signatures or interpret runtime
programs. It transports the log CRC as metadata. Litebuf VII, debug
injection and obsolete v1 metrics are outside the supported host API.

The wire contracts come from the Linux Google accelerator modules,
`gcip-common-image-header.h`, `gcip-image-config.[ch]`, `gcip-mailbox.h`,
`gcip-kci.h`, `gcip-telemetry.[ch]` and `gcip-usage-stats.[ch]` in the
shared GCIP library, plus `gxp-{kci,uci}.[ch]`, `gxp-iif.c`,
`edgetpu-kci.[ch]`, `edgetpu.h` and `edgetpu-vii-packet.c`.

## Verification

`scripts/check.sh -p gcip` exercises 25 tests including generated
queue, packet, image and log cases, and 11 Kani proofs. All 25 tests
also passed under Miri with four cases per generated test. An independent
local C comparison against the vendor headers and inline functions matched
26 sizes and offsets, 1,013,700 valid ring operations and 169,884 UCI
supplementary headers and roots. These checks cover the protocol layer.
Firmware interoperability still requires hardware validation.

# halos-rpmb

Wire codec for legacy JEDEC eMMC and UFS replay protected memory blocks.
The corresponding RAM target is `halos-rpmb-model`. Both transports use the
same 512-byte big-endian frame with 256 bytes of user data.

## Sources

Linux [frame definition](https://github.com/torvalds/linux/blob/master/include/linux/rpmb.h),
[eMMC routing](https://github.com/torvalds/linux/blob/master/drivers/mmc/core/block.c)
(`mmc_route_rpmb_frames` and `mmc_blk_rpmb_add`) and
[UFS routing](https://github.com/torvalds/linux/blob/master/drivers/ufs/core/ufs-rpmb.c)
(`ufs_rpmb_route_frames`). The read count, final-frame checks and grouping
also follow the
[OP-TEE RPMB client](https://github.com/OP-TEE/optee_os/blob/master/core/tee/tee_rpmb_fs.c)
(`tee_rpmb_req_pack` and `tee_rpmb_resp_unpack_verify`).

## Layout and ownership

`Frame` owns one wire record. Its `authenticated` suffix starts at byte
228. `Geometry` records limits discovered from the medium. A `Plan` checks
the whole request, lengths, 16-bit address range and counter headroom.
`steps` yields an outbound transfer followed by an inbound transfer,
with an extra outbound result request on a write. eMMC uses CMD23 for
the read count. UFS encodes the read count inside its request frame.
The host driver serializes the exchange and handles DMA.

## Integrating

1. Obtain a fresh challenge from the secure owner for every counter
   query and read. For writes supply the current confirmed counter,
   repeat the group start and count in every frame and have the secure
   owner authenticate all suffixes in order. Place the tag only on the
   last frame.
2. Keep the request, reply storage and DMA mapping private throughout the
   exchange. The driver returns a `Plan` on transport success.
3. Pass that plan and the exact response frames to `Plan::verify` with a
   provider that verifies HMAC-SHA256 in constant time. Process the data
   and counter only after successful verification. Device errors are
   untrusted. Reconcile ambiguous writes using a fresh authenticated
   query and the application's record policy before issuing another.

## Verification

| Scope | Tier | Coverage |
| --- | --- | --- |
| Frames and lengths | T3 | Three Kani harnesses cover integer encoding, arbitrary address and capacity bounds, and read staging sizes. Two property tests cover whole headers, region IDs and transfer limits |
| Routes and target | T2 | Seven examples cover wire vectors, multi-frame reads and writes, counter expiry, replay, lost results, malformed batches, bad tags and stale challenges. `rpmb_wasm_demo` exercises both media in WASI |

The Criterion target covers encoding and batch validation. There are
no control futures.

## Known gaps

The target uses sparse volatile RAM. Its optional `fixture_tag` has no
key or security properties. It exercises transport behavior only.
The protocol crate does not implement key programming, cryptography,
key derivation, a secure random source, an application transaction log,
advanced RPMB or NVMe encapsulation. No hardware verification is claimed.

# halos-qcom-smmu-proxy

Asks a trusted virtual machine to map lent memory for a camera, display or video device.
On the SM8850 that machine owns the context banks for protected content, so
Linux cannot map there itself. The reference is `smmu-proxy` of
`securemsm-kernel` in the
[SM8850 modules](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850-modules),
its sender half. The receiver half runs in the other machine and is not
part of this crate.

## Integration

1. Bind the Gunyah message queue with `LABEL_OFFSET` as an `ipc::Packet`.
2. Lend the memory to every machine in the request, then call `map` with
   the handle of the parcel. The address that comes back only holds for the devices
   of that bank.
3. `unmap` removes the parcel everywhere and zeroes it. Reclaim the
   memory only after that succeeded.
4. `switch` moves the stream IDs of a bank to the trusted machine and back,
   around a protected camera session.
5. The messages have no number. After a timeout or a dropped future the
   response is owed, and `settle` returns it. A mapping that turns up this
   way still has to be unmapped. Linux waits without a bound instead.

Which machine may use a camera buffer in the older and newer interface
(`Access`) is up to the caller. The checks of the DMA heap and
the file descriptors of user space are left out.

## Verification

| Tier | Evidence |
| --- | --- |
| T1 | Any response is parsed without a panic, requests keep their fields |
| T2 | Nine tests in all, with a model of the trusted machine: mapping, stream IDs, late, cancelled and wrong responses, removal at each access |
| T3 | Two Kani harnesses |

Send futures take 528 bytes to map, 504 to unmap and 232 to settle.
The WASI demo maps and unmaps a parcel. Benchmarks compile only. Nothing
ran on hardware or against a real trusted machine.

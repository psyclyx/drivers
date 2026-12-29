# halos-pablo-cmdq

Samsung Pablo common camera control for IPs with the shared three-word
command, 16-bit frame ID and queue-zero register layout. The client
supplies the expected IP version, event masks and clock behavior.
The owner verifies that identity before issuing any register write.

## Register images

One `Program` emits typed dwords, address-incrementing blocks and
repeated-address ports. The queue first checks each span against the
IP control windows and excludes the dedicated loader gate. It computes
the exact number of command packets before changing DMA memory. Direct
APB applies the same sequence in order. The DMA path builds little-endian
16-byte headers and 64-byte payloads in one caller mapping, with eight
address/value pairs or sixteen values per packet. The writer stages one
64-byte packet and uses one DMA buffer write for each complete payload
and header. C-loader addresses
can use byte or 16-byte units. The issuer supplies the register bus base
separately. `loader_bytes` gives the minimum contiguous arena length.

A program must be deterministic and authorized for the particular IP.
The client checks individual register fields and image buffer bounds.
No program may touch the shared queue, IRQ or security registers. Keep
the IP-specific DMA buffers pinned and synchronized through submission,
and reclaim them after a clean completion or confirmed reset.

### Image DMA

The `dma` module describes shared YUV selectors and relative channel
registers. Each processor selects a channel base, addressing and
supported formats. `Channel` checks the full address window and emits
image and auxiliary data pointers into a `Sink`. Byte address channels
have sixteen fast-readout slots per plane. Wider channels split up to
eight addresses into high words and four-bit tails. Zero pointers can
clear stale slots. The command transport is selected independently via
`Controller::mapped`.

The `detail` module describes a single high-frequency plane shared
between RGBP and MCSC. `Detail::new` validates the original and reduced
rasters, one-byte pitch, exact aspect ratio and DJAG scale limit.
`Detail::emit` writes one common DMA channel with the supplied base
and address format. The two roles use different cache hints. They
share an identical pitch and need one line token per original row.
The client owns the [virtual service](../pablo-votf) and both leases.
This follows [is-subdev-mcs.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-subdev-mcs.c),
[is-hw-rgbp.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-rgbp.c) and
[is-hw-djag-v3.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/is-hw-djag-v3.c).

## Lifecycle

`Controller::with_startup` selects the common interrupt-ignore,
PREADY or hardware-finish policy on compatible ISP blocks. `new`,
`mapped` and `with_loader` preserve the reset policy. Each override
is checked after both the initial reset and recovery.

Start locks command pop and reload, waits for configuration to drain,
resets and arms owned interrupts. One command image can drive one frame
or an indexed burst of up to sixteen frames. The caller selects input
and output handshakes and FIFO frame synchronization. Fast readout
queues all indices with dispatch stopped, enables only the initial
start and final end groups and then releases the queue. IRQ delivery
and polling use the same masked sources. A fault wins over a concurrent
frame end. A timeout or cancellation retains the lease. Reset and stop
remain retryable and no recovery path writes an unknown IP version.

The platform controls clocks, power, IOMMU mappings, security and
external stream routing. This family leaves COREX shadow swapping,
DMA preloading, urgent queues and private image tuning to separate
clients. Hardware validation is outstanding.

## Linux references

The interface follows Samsung's published camera kernel code at
revision `9e185c89ca87aaba553c62dac6f18b7e1994b189`.

- DMA uses [pablo-mmio.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/include/pablo-mmio.h),
[pmio-cache.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/lib/pmio-cache.c).
- Image DMA uses [is-hw-common-dma.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/include/is-hw-common-dma.h),
[is-hw-mcscaler-v3.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/include/is-hw-mcscaler-v3.h),
[pablo-hw-reg-gdc-v1100.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-reg-gdc-v1100.h).
- Queue fields, fast readout and the two IP control variants use
[is-sfr-mcsc-v11_0.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/is-sfr-mcsc-v11_0.h),
[is-hw-api-mcscaler-v11_0.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/is-hw-api-mcscaler-v11_0.c),
[pablo-hw-reg-gdc-v1011.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-reg-gdc-v1011.h),
[pablo-hw-api-gdc-v1011.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-hw-api-gdc-v1011.c).
- Pop locking and reset timing follow
[pablo-hw-api-common-ctrl.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/api/pablo-hw-api-common-ctrl.c),
[pablo-sfr-common-ctrl-v1_3.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/hardware/sfr/pablo-sfr-common-ctrl-v1_3.h).
- The event integration test uses Google LWIS
`dt-bindings/lwis/platform/zuma/{gdc,mcsc}.h`.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Pointer slots and DMA bounds | Queue publication and recovery | Command headers and arena limits |

`scripts/check.sh -p pablo-cmdq` covers 28 native tests and eleven Kani
proofs. The model fetches command headers and payloads through the
simulated DMA bus. It supports independent FIFO pacing, error injection
and IP-specific frame processors. The LWIS test releases a second
submission from the first frame-end event. The fence and sync audit
includes both transports with a removal sweep over 241 accesses.
Start, wait, recover and stop futures measure 456, 240, 464 and 464
bytes in the native debug test. Miri passed 24 tests excluding the sweep.
The WASI example `pablo_cmdq_wasm_demo` loads one two-frame burst.

A separate comparison against the three Linux `pmio-cache.c` formatters
covered 1,542 images with lengths 1 through 257 and both address shifts.
All 4,070,880 bytes matched including partial packets and padding.

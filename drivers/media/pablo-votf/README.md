# halos-pablo-votf

Samsung virtual on-the-fly camera and media transport. This family
crate programs C2COM rings, C2SERV connections and byte-counted
C2AGENT services. Producers and consumers own payload DMA and their
frame interrupts. The ring carries notifications and credits.

## Port maps

| Module | Writers | Readers | Token size |
| --- | --- | --- | --- |
| `Server0x4` | 0 | 4 | Lines |
| `Server2x2` | 2 | 2 | Lines |
| `Server3x1` | 3 | 1 | Lines |
| `Server16x16` | 16 | 16 | Lines |
| `Agent6x4` | 6 | 4 | Packed bytes |

Large-server writers and readers skip page gaps. Agent writer five
starts on a new page. Camera-server frame and token fields are 14 and
8 bits. Agent frame and token fields are 30 and 20 bits. The planner
checks all byte products before narrowing, including a separate
first-token length. Agent rates must yield whole bytes.

## Ownership and sequence

1. Map one 64 KiB aperture per IP and enable its power and clock domain.
   Provide up to 16 `Node` entries matching the MMIO array order. Supply
   ring addresses and optional wrapper presence explicitly. Linux media
   endpoints use extended 16-bit IP addresses. Select `Addressing::Short`
   for earlier four-bit implementations. The caller identifies the IP
   variant and owns all endpoint and stream routing policy.
2. `start` checks every local clock and ring gate before touching any
   IP. It resets requested wrappers, creates the rings, selects
   immediate updates on set A and disables all unclaimed ports.
   Use one controller per group of exclusively owned modules.
3. `Service::lines` builds a one-line route. Adjust per-side rates and
   outstanding limits for conversions. Optional token cropping and a
   shorter first token are selected on the reader. `connect` validates
   both ends and reserves one writer and one reader. Server recovery
   and automatic flushing on lost connection are independent flags.
   `reserve_hwfc` excludes a three-writer group when hardware flow
   control uses the corresponding MCSC output.
4. Use `Service::input` or `Service::output` when the peer belongs to
   an external engine, such as a codec. Omit that peer from the
   controller’s node array. Both endpoints must be active before
   allowing traffic. The [MFC](../exynos-mfc) driver uses the same
   `LineReader` programming with a dedicated linear reader layout.
5. `status` samples busy, occupancy and available diagnostic fields.
   `reject_waiting` injects a rejection token only if both local
   servers report their corresponding connection-wait states. Stop
   production before `disconnect`, which flushes the writer first.
   Agent readers lack a flush pulse and must drain independently.
6. `stop` drains connections and resets each owned module. After a
   cancelled transition or timeout, quiesce all affected image engines
   externally and call `recover` or `stop`. `reset_core` drops all
   routes while preserving the local APB and ring gates. Full recovery
   recreates every gate and clears reservations. After removal the
   integration must isolate all DMA endpoints independently.

## Sources and verification

| [T1 properties](tests/layout.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Service IDs and packet sizing | Ring connection and drain | Service isolation and field widths |

The service, lost-connection, reset, wrapper and rejection-token paths
follow Samsung's Linux camera code and SFR tables in
[pablo-votf-reg.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/lib/votf/pablo-votf-reg.h),
[pablo-votf.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/lib/votf/pablo-votf.c),
[pablo-hw-api-votf.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/lib/votf/pablo-hw-api-votf.c),
[pablo-votf-common-enum.h](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/lib/votf/pablo-votf-common-enum.h),
[pablo-votf-kunit-test.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/testing/kunit/lib/votf/pablo-votf-kunit-test.c),
[is-votfmgr.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/is-votfmgr.c),
[is-votf.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/ischain/is-v11_0_0/is-votf.c),
[pablo-gdc-core.c](https://raw.githubusercontent.com/s5e9945-aosp/android_kernel_samsung_s5e9945/9e185c89ca87aaba553c62dac6f18b7e1994b189/drivers/media/platform/exynos/camera/post/gdc/pablo-gdc-core.c).
Dedicated codec setup follows
[mfc_core_hw_reg_api.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/media/platform/exynos/mfc/mfc_core_hw_reg_api.c).

A host comparison against the C ring and service functions covered
4096 configurations and 81,104 field values. Of those, 78,820 matched
at identical offsets. The other 2284 matched after resolving these
C2AGENT differences against the absolute SFR tables.

- The generic linear writer calculation places writer five at `0x2f0`.
  The explicit M6S4 table places it at `0x300`.
- The C frame and first-token functions pass field indices in place
  of register indices. That selects reader-relative offsets `0x20`
  and `0x2c`, labeled read bytes and crop enable. This driver uses the
  table's frame size and first token registers at `0x1c` and `0x28`.

The simulated fabric independently decodes all port bases, forwards
credit-limited token counts, implements diagnostics and schedules
resets and flushes. Timing and loss are models. Exact silicon behavior,
agent IRQ routing and endpoint-specific conversion policy need separate
validation. The [MFC integration](../exynos-mfc/tests/compose.rs)
holds a firmware DMA fetch until both planes of a simulated GDC
writeback have reached the codec’s virtual readers.

Tests cover each port, mixed agent and server routes, crop and credit
boundaries, lost connections, conflicts, cancellation, bounded faults
and removal at every access in a 420-access scenario. Six Kani harnesses
check disjoint registers, packet bits, field bounds, packed sizes and
ownership. The debug host `Send` futures for start, disconnect, core
reset, recover and stop measure 408, 512, 416, 464 and 552 bytes.
The WASI demo is `pablo_votf_wasm_demo`. The Criterion target covers
route encoding and mixed-service planning.

# halos-qcom-uaudio

## Scope and Linux sources

USB audio offload for an ADSP client of the QMI UAUDIO v01 service.
See [the Linux USB service](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/sound/usb/usb_audio_qmi_svc.c)
and [the QMI wire tables](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/sound/usb/usb_audio_qmi_v01.c).

## Layout and integration

- Register `SERVICE` at a QRTR endpoint and use its socket as
  `ipc::Datagram`. Authenticate the selected `Config::peer` externally.
  Bind a single peer per controller. Supply a dedicated secondary xHCI
  interrupter, a DSP IOMMU domain and its invalidation channel.
- Reserve the range from `Window::base` to `Window::end` in the DSP
  domain. There is one shared event page plus 26 pages per `Slot`.
  Each live stream uses a data ring, optional feedback ring and one to
  24 payload pages. The service validates page alignment, range, aliasing
  and slot ownership. It maps only the active extents and prepends the
  stream ID to the firmware address. `Mapping::tagged` and `Plan::encode`
  reject carry into another stream or overflow of the exclusive end.
- Implement `Platform` on the USB resource owner. Find the requested PCM
  format, channels, rate and interval through the USB class driver.
  Program the interface and clock. Use `Descriptors::from_configuration`
  to check the selected altsetting, endpoint descriptors and function
  association against a complete USB configuration. For a host with
  separate descriptor spans use `Descriptors::parse`. The service
  checks nominal packet capacity at full and high speed. Validate
  SuperSpeed companion limits and clock drift on the host. Lend each
  data and explicit feedback endpoint through
  `XhciHost::lend_isoch`. Hand out freshly initialized single-page
  rings, a physically contiguous coherent buffer and the output of
  `Secondary::start`. Keep all pages pinned through `release`.
- After `start`, call `service` until empty. Size the workspace for the
  router's largest incoming datagram. The server retains pending replies
  across backpressure and handles a repeated transaction without a
  second hardware transition. Serialize all calls and handle one
  outstanding client request at a time. A transport generation change
  invalidates both cached transactions and pending responses. A stale
  socket cannot publish the DMA addresses to a replacement peer.
- On a disable request, `quiesce` the device with
  `XhciHost::reclaim_isoch` and stop the secondary interrupter on the
  last stream. Close the alternate setting and recycle memory in
  `release` after DSP invalidation. Call `disconnect` before device
  removal. This sends an indication and services release requests.
  Call `lost` on out-of-band service withdrawal. Isolate the DSP before
  forced `shutdown` on timeout, cancellation or peer loss. Once shutdown
  succeeds use `rebind` for the freshly authorized endpoint, then `start`. Retry shutdown with the same ownership records after
  a host or invalidation failure. If the invalidation channel requires
  recovery, `transport` lends the same domain and mutable channel.
  Keep the peer quiescent while reinitializing and reattaching the SMMU.

## SM8850

The service of the OnePlus 15 kernel speaks the same UAUDIO v01 messages
with the same layout in the DSP domain, so it is a configuration of this
crate. Its devicetree gives stream ID `0x0b` and interrupter 2
(`usb_audio_qmi_dev`), and the event page is at `0x1000`. The Linux side
moved from the vendor xHCI hooks to the `xhci-sideband` API:

- An endpoint is claimed before its ring is handed out and released again
  after it stopped. `Platform::prepare` and `Platform::quiesce` are these
  two points.
- When the host frees a transfer ring in use, the DSP receives the
  disconnect indication (`uaudio_sb_notifier`). Call `disconnect` before
  the ring goes away.
- The vendor sets a 5 ms delay after control messages for all headsets.
  This is a quirk of the USB class driver on the host.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| QMI codec, USB descriptors, mapping plan | T1/T3 | Vectors, six proptests, seven Kani harnesses |
| Controller and DMA ownership | T2 | Duplex, duplicate requests, peer loss, failures at map, flush, unmap, host acquisition and release, cancellation recovery |
| Transport | T2 | QRTR, GLINK, SMEM and IPCC, sync and fence audits, removal across 66 accesses plus 92 during GLINK reboot with a live stream, pinned pages, and reuse of transaction and stream identifiers |
| SMMUv2 v500 | T2 | Hardware table walks for all four QMI extents, delayed invalidation recovery, sync and fence audits, removal at 127 accesses |
| USB | T2 | Enumerate, bind and open real USB audio and xHCI drivers against UAC1 and UAC2 device models. Lend actual rings, verify remote playback, feedback and capture on a secondary interrupter, reclaim and close |

38 tests. The WASI example lends and returns a PCM stream. Debug x86-64
Send futures for service, disconnect and shutdown measure 976, 1160
and 344 bytes with the IOMMU model. With the SMMU driver over ZeroMmio,
HostDma and NopHal they measure 1376, 1560 and 744 bytes. Criterion targets QMI request decoding and mapping
layout. No measurements.

## Known gaps

The controller model uses synthetic class descriptors and a simulated
IOMMU. The xHCI tests attach `usb-model` class devices. Host integration
owns USB quirks, clock policy, modem or DSP reset, controller access
for the peer and the physical page allocator. UAC1, UAC2 and UAC3 BADD
descriptors are supported. Full UAC3 and multi-segment rings require
another service profile. No hardware execution.

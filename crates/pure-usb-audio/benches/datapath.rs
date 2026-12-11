//! Data-path cost of the USB audio driver against `pure_hw::NopHal` with
//! `HostDma` memory and a host whose `submit_isoch` only accepts: what
//! remains is the crate's own work per packet (the HCD's queue/doorbell
//! half is `pure-xhci`'s bench).
//!
//! Measured:
//!
//! * `size_unsynced_44k1` / `size_synced_48k`: one `next_frames` of the
//!   two accumulators (`next_packet_size`, `synced_next_packet_size`).
//! * `playback_submit_complete`: plan a packet (sizing, ring offset, wrap),
//!   fence, submit it to the host, commit; then retire its completion
//!   (token match, period accounting): one packet's whole data path.
//! * `capture_submit_complete`: post a slot and retire its completion
//!   (fence, frame truncation, period accounting).
//! * `feedback_complete`: a feedback packet's completion: DMA read of the
//!   value, decode, the format detection and window check.
//! * `probe_uac2`: the control-path descriptor parse of the UAC2 model's
//!   configuration into an `AudioFunction`, for scale.

#![allow(
    missing_docs,
    clippy::unused_async_trait_impl,
    clippy::many_single_char_names
)]

use core::time::Duration;

use criterion::{Criterion, Throughput, black_box, criterion_group, criterion_main};
use pure_hw::dma::HostDma;
use pure_hw::{ArrayMmio, BusAddr, DmaBuffer, Hal as _, NopHal, Segment};
use pure_usb::config::{Configuration, ParseContext};
use pure_usb::host::{
    Completion, DeviceHandle, EndpointInfo, HostController, HubInfo, IsochStart, PortOp, Topology,
    Transfer, TransferError,
};
use pure_usb::wire::ch9::{SetupPacket, Speed};
use pure_usb::wire::hub::{PortChange, PortStatus};
use pure_usb_audio::wire::feedback::encode_high_speed;
use pure_usb_audio::wire::stream::{RateRange, RateSet};
use pure_usb_audio::{
    AudioFunction, AudioQuirks, Capture, DeviceInfo, Direction, FrameRing, Opened, PacketSizer,
    PcmFormats, Playback, Request, SizerParams, SlotRing, SyncEndpoint, UsbId,
};
use pure_usb_model::audio::Uac2Interface;

type Dma = HostDma<Vec<u8>>;
type Hal = NopHal<ArrayMmio<4>, Dma>;

/// A host that accepts every isochronous packet and does nothing else.
struct NullHost;

impl HostController for NullHost {
    fn root_ports(&self) -> u8 {
        0
    }
    fn root_port_is_usb3(&self, _: u8) -> bool {
        false
    }
    fn root_port_status(&self, _: u8) -> Option<(PortStatus, PortChange)> {
        None
    }
    fn root_port_op(&mut self, _: u8, _: PortOp) -> Result<(), TransferError> {
        Ok(())
    }
    async fn enable_device<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: Topology,
        _: Speed,
        _: Duration,
    ) -> Result<DeviceHandle, TransferError> {
        Ok(DeviceHandle(1))
    }
    async fn address_device_bsr<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn address_device<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<u8, TransferError> {
        Ok(1)
    }
    async fn set_ep0_max_packet<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u16,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn control<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: SetupPacket,
        _: Option<Segment>,
        _: Duration,
    ) -> Result<u32, TransferError> {
        Ok(0)
    }
    async fn configure_endpoints<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: &[EndpointInfo],
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn update_hub_device<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: HubInfo,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn reset_device<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn disable_device<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    async fn reset_endpoint<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    fn submit<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: Transfer,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    fn poll<H: pure_hw::Hal>(&mut self, _: &H) -> bool {
        false
    }
    fn take_completion(&mut self, _: DeviceHandle, _: u8) -> Option<Completion> {
        None
    }
    fn take_any_completion(&mut self) -> Option<Completion> {
        None
    }
    async fn cancel<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        _: u8,
        _: Duration,
    ) -> Result<(), TransferError> {
        Ok(())
    }
    fn take_port_changes(&mut self) -> u64 {
        0
    }
    #[inline]
    fn submit_isoch<H: pure_hw::Hal>(
        &mut self,
        _: &H,
        _: DeviceHandle,
        xfer: Transfer,
        _: IsochStart,
    ) -> Result<(), TransferError> {
        black_box(xfer);
        Ok(())
    }
}

fn function() -> AudioFunction {
    let blob = Uac2Interface::device().config_descriptor();
    let cfg: Configuration<8, 16> =
        Configuration::parse(&blob[..], blob.len(), ParseContext::new(Speed::High, 0x200)).unwrap();
    let info = DeviceInfo {
        speed: Speed::High,
        id: UsbId::new(0x1209, 2),
        quirks: AudioQuirks::NONE,
    };
    AudioFunction::probe(&cfg, &blob[..], info, 0).unwrap()
}

fn opened(f: &AudioFunction, index: usize, rate: u32) -> Opened {
    let mut format = f.formats()[index];
    let mut r = RateSet::EMPTY;
    r.push(RateRange::single(rate));
    format.rates = r;
    let frame_bytes = 8;
    Opened {
        index,
        format,
        request: Request {
            direction: format.direction,
            format: PcmFormats::S32_LE,
            rate,
            channels: 2,
        },
        frame_bytes,
        sizer: PacketSizer::new(SizerParams {
            speed: Speed::High,
            rate,
            datainterval: 0,
            maxpacksize: format.maxpacksize,
            frame_bytes,
            fill_max: false,
            synced: format.sync.is_some(),
        })
        .unwrap(),
        device_rate: Some(rate),
    }
}

fn bench(c: &mut Criterion) {
    let hal = Hal::new();
    let mut host = NullHost;
    let dev = DeviceHandle(1);
    let mut g = c.benchmark_group("usb_audio");
    g.throughput(Throughput::Elements(1));

    let mut fs = PacketSizer::new(SizerParams {
        speed: Speed::Full,
        rate: 44100,
        datainterval: 0,
        maxpacksize: 180,
        frame_bytes: 4,
        fill_max: false,
        synced: false,
    })
    .unwrap();
    g.bench_function("size_unsynced_44k1", |b| {
        b.iter(|| black_box(fs.next_frames(black_box(u32::MAX))));
    });
    let mut hs = PacketSizer::new(SizerParams {
        speed: Speed::High,
        rate: 48000,
        datainterval: 0,
        maxpacksize: 288,
        frame_bytes: 8,
        fill_max: false,
        synced: true,
    })
    .unwrap();
    hs.freqm += 300;
    g.bench_function("size_synced_48k", |b| {
        b.iter(|| black_box(hs.next_frames(black_box(u32::MAX))));
    });

    let f = function();
    let o = opened(&f, 0, 48000);
    let mut play = Playback::new(
        &o,
        dev,
        FrameRing {
            base: BusAddr(0x10_0000),
            bytes: 8 * 4801,
            guard: 288,
        },
        16,
        480,
    )
    .unwrap();
    g.bench_function("playback_submit_complete", |b| {
        b.iter(|| {
            play.commit(64);
            let p = play.submit_next(&mut host, &hal).unwrap().unwrap();
            let c = Completion {
                device: dev,
                endpoint: p.xfer.endpoint,
                token: p.xfer.token,
                transferred: p.xfer.data.len,
                status: Ok(()),
            };
            black_box(play.complete(black_box(&c)))
        });
    });

    let oc = opened(&f, 2, 48000);
    let mut cap = Capture::new(
        &oc,
        dev,
        SlotRing {
            base: BusAddr(0x20_0000),
            slots: 8,
            slot_bytes: 288,
        },
        480,
    )
    .unwrap();
    let mut token = 0u32;
    g.bench_function("capture_submit_complete", |b| {
        b.iter(|| {
            cap.submit_next(&mut host, &hal).unwrap();
            let c = Completion {
                device: dev,
                endpoint: 0x82,
                token,
                transferred: 48,
                status: Ok(()),
            };
            token = token.wrapping_add(1);
            black_box(cap.complete(&hal, black_box(&c)))
        });
    });

    let mut fb_buf: Dma = HostDma::new(vec![0u8; 16], BusAddr(0x30_0000));
    for i in 0..4 {
        fb_buf.write_bytes(i * 4, &encode_high_speed(48_010_000 + i as u64 * 1000));
    }
    let mut sync = SyncEndpoint::new(o.format.sync.unwrap(), dev, fb_buf).unwrap();
    let mut ftoken = 0u32;
    g.bench_function("feedback_complete", |b| {
        b.iter(|| {
            sync.fill(&mut host, &hal).unwrap();
            let c = Completion {
                device: dev,
                endpoint: 0x81,
                token: ftoken,
                transferred: 4,
                status: Ok(()),
            };
            ftoken = ftoken.wrapping_add(1);
            if let Some(v) = sync.complete(&hal, black_box(&c)) {
                black_box(play.feedback(v));
            }
        });
    });

    let blob = Uac2Interface::device().config_descriptor();
    let cfg: Configuration<8, 16> =
        Configuration::parse(&blob[..], blob.len(), ParseContext::new(Speed::High, 0x200)).unwrap();
    let info = DeviceInfo {
        speed: Speed::High,
        id: UsbId::new(0x1209, 2),
        quirks: AudioQuirks::NONE,
    };
    g.bench_function("probe_uac2", |b| {
        b.iter(|| {
            black_box(
                AudioFunction::probe(&cfg, black_box(&blob[..]), info, 0)
                    .unwrap()
                    .formats()
                    .len(),
            )
        });
    });
    g.finish();
    let _ = hal.now();
    let _ = Direction::Playback;
}

criterion_group!(benches, bench);
criterion_main!(benches);

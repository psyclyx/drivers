//! UAUDIO service, USB Audio Class, xHCI host and secondary interrupter.
//! UAC1 speaker and UAC2 I/O device borrowed from the USB bus model.
mod common;
use common::{Memory, stop};
use hw::{BusAddr, DmaBuffer, Hal, Kind, Segment, time::ms};
use qcom_uaudio::{
    Backing, Controller, Descriptors, Direction, Format, Outcome, Platform, Reject, Request,
    Resources, Slot, Speed, Token, wire,
};
use qcom_uaudio_model::{Model, ModelConfig, PLAY};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use usb::{ctrl::Config, enumerate};
use usb_audio::{Bus, Controller as Audio, Opened, PcmFormats};
use usb_model::audio::{Uac1Speaker, Uac2Interface};
use xhci::{
    hcd::SharedRing,
    ring::EventRing,
    wire::{Isoch, NormalFlags},
    xfer::Secondary,
};
use xhci_model::{
    ModelConfig as XModel, XhciModel,
    fixture::{self, ConfigurationView, Configured, SimHost},
};
type M = SimMmio<XhciModel>;
type D = SimDma<XhciModel>;
struct Lending {
    host: SimHost,
    dev: enumerate::Device,
    config: ConfigurationView,
    scratch: D,
    alts: [u8; 32],
    audio: Audio,
    opened: Option<Opened>,
    feedback: Option<SharedRing>,
    events: Secondary<M, D>,
    buffer: D,
    lent: Option<SharedRing>,
    released: bool,
}
fn memory(bus: Segment) -> Backing {
    Backing {
        physical: bus.addr.0,
        bus,
    }
}
fn ring_page(ring: SharedRing) -> Backing {
    assert_eq!(ring.segments, 1);
    memory(Segment::new(ring.first, ring.per_segment * 16))
}
impl Platform for Lending {
    async fn prepare<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        request: Request,
        bytes: u32,
        first: bool,
    ) -> Result<Resources, Reject> {
        assert!(first);
        assert_eq!(request.token.card, PLAY.token.card);
        assert_eq!(bytes as usize, self.buffer.len());
        let pcm = usb_audio::Request {
            direction: match request.token.direction {
                Direction::Playback => usb_audio::Direction::Playback,
                Direction::Capture => usb_audio::Direction::Capture,
            },
            channels: request.channels.try_into().unwrap(),
            rate: request.rate_hz,
            format: PcmFormats(request.format.pcm_mask()),
        };
        let mut bus = Bus {
            host: &mut self.host,
            hal: &h,
            usb: &Config::LINUX,
            dev: &self.dev,
            config: &self.config,
            alts: &mut self.alts,
            scratch: &mut self.scratch,
        };
        let opened = self.audio.open(&mut bus, pcm).await.unwrap();
        let f = opened.format;
        assert_eq!(self.alts[usize::from(f.interface)], f.altsetting);
        let descriptors = Descriptors::from_configuration(
            &self.config,
            self.audio.function().control_interface,
            f.interface,
            f.altsetting,
            f.endpoint,
            f.sync.map(|s| s.endpoint),
        )
        .unwrap();
        descriptors.check(request, self.dev.speed).unwrap();
        let event = self.events.start(h, true).unwrap();
        let ring = self
            .host
            .lend_isoch(h, self.dev.handle, f.endpoint)
            .unwrap();
        assert_eq!(ring.slot, self.dev.handle.0);
        assert_eq!(u32::from(ring.max_packet), f.maxpacksize);
        self.lent = Some(ring);
        self.feedback = f.sync.map(|s| {
            self.host
                .lend_isoch(h, self.dev.handle, s.endpoint)
                .unwrap()
        });
        self.opened = Some(opened);
        self.buffer.sync_for_device(0, self.buffer.len());
        Ok(Resources {
            slot: ring.slot,
            speed: self.dev.speed,
            descriptors,
            event: memory(event),
            data: ring_page(ring),
            feedback: self.feedback.map(ring_page),
            transfer: memory(Segment::new(self.buffer.bus_addr(), bytes)),
        })
    }
    async fn quiesce<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        token: Token,
        last: bool,
    ) -> Result<(), Kind> {
        assert_eq!(token.card, PLAY.token.card);
        assert!(last);
        for ring in [self.lent.take(), self.feedback.take()]
            .into_iter()
            .flatten()
        {
            self.host
                .reclaim_isoch(&h, self.dev.handle, ring.endpoint)
                .await
                .unwrap();
        }
        self.events.stop(h).unwrap();
        Ok(())
    }
    async fn release<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        _token: Token,
        last: bool,
    ) -> Result<(), Kind> {
        assert!(last);
        assert!(!self.events.active() && self.lent.is_none() && self.feedback.is_none());
        self.buffer.sync_for_cpu(0, self.buffer.len());
        let mut bus = Bus {
            host: &mut self.host,
            hal: &h,
            usb: &Config::LINUX,
            dev: &self.dev,
            config: &self.config,
            alts: &mut self.alts,
            scratch: &mut self.scratch,
        };
        self.audio
            .close(&mut bus, &self.opened.take().unwrap())
            .await
            .unwrap();
        assert_eq!(self.alts, [0; 32]);
        self.released = true;
        Ok(())
    }
}
fn setup(sim: &Sim<XhciModel>, function: usb_model::VirtualDevice) -> Lending {
    let Configured {
        mut host,
        device,
        config,
        mut scratch,
    } = fixture::enumerate(sim, function);
    let cfg = Config::LINUX;
    let mut audio = Audio::attach(&config, &device, usb_audio::Config::LINUX, 0).unwrap();
    let mut alts = [0; 32];
    let mut bus = Bus {
        host: &mut host,
        hal: sim,
        usb: &cfg,
        dev: &device,
        config: &config,
        alts: &mut alts,
        scratch: &mut scratch,
    };
    sim.run(audio.bind(&mut bus)).unwrap();
    let events = host
        .controller()
        .secondary(
            sim.mmio(),
            1,
            EventRing::new(sim.alloc(4096, 4096), 256).unwrap(),
            sim.alloc(64, 64),
        )
        .unwrap();
    Lending {
        host,
        dev: device,
        config,
        scratch,
        alts,
        audio,
        opened: None,
        feedback: None,
        events,
        buffer: sim.alloc(8192, 4096),
        lent: None,
        released: false,
    }
}
fn run(function: usb_model::VirtualDevice, req: Request) {
    let sim = Sim::new(
        XhciModel::new(XModel {
            scratchpad_count: 0,
            ..XModel::default()
        }),
        DMA_BASE,
    );
    let mut owner = setup(&sim, function);
    let mut slots = [Slot::EMPTY];
    let mut mem = Memory::default();
    let mut service: Controller<'_, _, _> = mem.controller(&mut slots);
    let mut peer = Model::new(ModelConfig::default());
    service.start(&sim).unwrap();
    peer.post(req, 11);
    let mut temp = [0; wire::REQUEST];
    let outcome = sim
        .run(service.service(&mut owner, &mut peer, &sim, &mut temp))
        .unwrap();
    assert_eq!(outcome, Some(Outcome::Enabled(req.token)));
    let ring = owner.lent.unwrap();
    let r = peer.reply(0);
    let extents = r.bytes(0x1a).unwrap();
    let address = |offset: usize| {
        BusAddr(u64::from_le_bytes(
            extents[offset + 8..offset + 16].try_into().unwrap(),
        ))
    };
    assert_eq!(address(0), owner.events.segment().addr);
    assert_eq!(address(20), ring.first);
    assert_eq!(address(60), owner.buffer.bus_addr());
    assert_eq!(r.bytes(0x15).unwrap()[2], ring.endpoint);
    let interrupter = u16::from(r.u8(0x1b).unwrap());
    let doorbell = |shared: SharedRing, offset: u64, length: u32| {
        let remote = Isoch {
            buffer: address(60).0 + offset,
            length,
            interrupter,
            sia: true,
            flags: NormalFlags {
                ioc: true,
                ..NormalFlags::default()
            },
            ..Isoch::default()
        }
        .encode(shared.cycle);
        sim.with_device(|_, cx| cx.write(shared.first, &remote.to_bytes()));
        owner
            .host
            .controller()
            .doorbells()
            .ring(&sim, owner.dev.handle.0, shared.dci, 0);
        sim.run(hw::wait::delay(&sim, ms(1)));
    };
    let playing = req.token.direction == Direction::Playback;
    let pcm = [5, 7, 12, 8];
    let bytes = if playing { 4 } else { 48 };
    sim.with_device(|_, cx| cx.write(address(60), &pcm));
    doorbell(ring, 0, bytes);
    let high = owner.dev.speed == Speed::High;
    sim.with_device(|m, cx| {
        assert_eq!(cx.read_u64_le(address(0)), address(20).0);
        let peer = m.device_mut(1).unwrap().function_mut().unwrap();
        if playing {
            let received = if high {
                let u = peer.class_mut::<Uac2Interface>().unwrap();
                assert_eq!(u.playback_alt, 2);
                assert_eq!(u.internal_rate, req.rate_hz);
                &u.received
            } else {
                let u = peer.class_mut::<Uac1Speaker>().unwrap();
                assert_eq!(u.rate_sets.last(), Some(&req.rate_hz));
                assert_eq!(u.alt, 1);
                &u.received
            };
            assert_eq!(received.len(), 1);
            assert_eq!(received[0].data, pcm);
            assert!(received[0].at_ns > 0);
        } else {
            let u = peer.class_mut::<Uac2Interface>().unwrap();
            assert_eq!(u.capture_alt, 1);
            assert_eq!(u.captured_bytes, 48);
            let mut data = [0; 48];
            cx.read(address(60), &mut data);
            assert_eq!(data, core::array::from_fn(|i| i as u8));
        }
    });
    if let Some(feedback) = owner.feedback {
        assert_eq!(address(40), feedback.first);
        assert_eq!(r.bytes(0x16).unwrap()[2], feedback.endpoint);
        doorbell(feedback, 256, 4);
        sim.with_device(|m, cx| {
            let peer = m.device_mut(1).unwrap().function_mut().unwrap();
            assert_eq!(peer.class_mut::<Uac2Interface>().unwrap().feedback_sent, 1);
            assert_eq!(cx.read_u64_le(BusAddr(address(0).0 + 16)), address(40).0);
            assert_eq!(
                cx.read_u32_le(BusAddr(address(60).0 + 256)),
                (req.rate_hz / 8_000) << 16
            );
        });
    }
    peer.post(stop(req), 12);
    let stop = sim
        .run(service.service(&mut owner, &mut peer, &sim, &mut temp))
        .unwrap();
    assert_eq!(stop, Some(Outcome::Disabled(req.token)));
    assert!(owner.released);
    sim.with_device(|m, _| {
        let device = m.device_mut(1).unwrap().function_mut().unwrap();
        if high {
            let u = device.class_mut::<Uac2Interface>().unwrap();
            assert_eq!((u.playback_alt, u.capture_alt), (0, 0));
        } else {
            assert_eq!(device.class_mut::<Uac1Speaker>().unwrap().alt, 0);
        }
    });
    sim.run(service.shutdown(&mut owner, &sim)).unwrap();
    assert!(mem.domain.maps.is_empty());
}

#[test]
fn uac1_playback() {
    run(
        Uac1Speaker::device(),
        Request {
            interval_us: Some(1000),
            ..PLAY
        },
    );
}
#[test]
fn uac2_playback_and_feedback() {
    run(
        Uac2Interface::device(),
        Request {
            rate_hz: 96_000,
            ..PLAY
        },
    );
}
#[test]
fn uac2_capture() {
    run(
        Uac2Interface::device(),
        Request {
            format: Format::S32Le,
            ..common::CAP
        },
    );
}

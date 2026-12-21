//! AoC USB and audio services over production DMA queues and GS mailbox.
//! xHCI enumerates the device. The remote producer uses only the ring
//! addresses delivered through the USB service and a secondary interrupter.
#[path = "integration/interrupt.rs"]
mod interrupt;
#[path = "integration/translated.rs"]
mod translated;
use aoc_audio::{
    Link, Service,
    command::output as audio,
    external::{Endpoint, Feedback, Usb},
};
use aoc_audio_model::{Model as AudioPeer, ModelConfig as AudioConfig};
use aoc_usb::{
    Direction, Session,
    wire::{MAX_COMMAND, compatible},
};
use aoc_usb_model::{Model as UsbPeer, ModelConfig as UsbConfig};
use dwc3_exynos::{
    Config as WrapperConfig, Controller as Wrapper, Peripheral, Role, Route, State as WrapperState,
    Topology, Usb as HostRoute,
};
use dwc3_exynos_model::{ExynosModel, ModelConfig as WrapperModel, resources};
use google_aoc::{Controller as Aoc, Image, Kind};
use google_aoc_model::{Layout, Manager, Model, duplex, image, mailbox};
use hw::{BusAddr, DmaBuffer, time::ms};
use interrupt::Restart;
use ipc::Packet;
use sim::{DMA_BASE, Sim};
use usb::host::{HostController, TransferError};
use usb::wire::ch9::Speed;
use usb_audio::{Bus, Controller as Class, Opened, PcmFormats, Request};
use usb_model::audio::{Uac1Speaker, Uac2Interface};
use usb_pd::typec::Orientation;
use xhci::{
    ring::EventRing,
    wire::{Isoch, NormalFlags},
};
use xhci_model::{
    ModelConfig as XConfig, XhciModel,
    fixture::{self, Configured},
};
const IPC: usize = 256;
const AOC_BASE: BusAddr = BusAddr(0x4000_0000);

struct Queue<'a, P, F> {
    s: &'a Sim<Model>,
    port: P,
    service: &'a google_aoc_model::Service,
    peer: &'a mut F,
}
impl<P: Packet, F: Packet<Error = hw::Kind>> Packet for Queue<'_, P, F> {
    type Error = P::Error;
    fn generation(&self) -> Option<u64> {
        self.port.generation()
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, P::Error> {
        if !self.port.try_send(bytes)? {
            return Ok(false);
        }
        self.s.with_bus(|bus| {
            let mem = &mut bus.region_mut(AOC_BASE)[IPC..];
            let raw = self.service.down.recv(mem).unwrap();
            assert_eq!(raw, bytes);
            assert!(self.peer.try_send(&raw).unwrap());
            let mut response = [0; MAX_COMMAND];
            while let Some(n) = self.peer.try_recv(&mut response).unwrap() {
                assert!(self.service.up.send(mem, &response[..n]));
            }
        });
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, P::Error> {
        self.port.try_recv(bytes)
    }
}

struct Stream {
    opened: Opened,
    device: aoc_usb::Device,
    direction: Direction,
    feedback: Option<Feedback>,
}
impl Stream {
    fn open(
        sim: &Sim<XhciModel>,
        cfg: &mut Configured,
        class: &mut Class,
        alts: &mut [u8; 32],
        req: Request,
    ) -> Self {
        let device = aoc_usb::Device {
            bus: 1,
            number: cfg.device.address,
            slot: cfg.device.handle.0,
        };
        assert!(compatible(&cfg.config));
        let mut bus = Bus {
            host: &mut cfg.host,
            hal: sim,
            usb: &usb::ctrl::Config::LINUX,
            dev: &cfg.device,
            config: &cfg.config,
            alts,
            scratch: &mut cfg.scratch,
        };
        sim.run(class.bind(&mut bus)).unwrap();
        let opened = sim.run(class.open(&mut bus, req)).unwrap();
        let f = opened.format;
        let direction = Direction::from_endpoint(f.endpoint).unwrap();
        let feedback = f.sync.map(|sync| {
            assert!(!sync.implicit);
            let raw = cfg
                .config
                .endpoints_of(f.interface, f.altsetting)
                .find(|e| e.desc.address == sync.endpoint)
                .unwrap()
                .desc;
            Feedback {
                bus: device.bus,
                device: u16::from(device.number),
                slot: u16::from(device.slot),
                endpoint: u16::from(raw.address & 15),
                max_packet: u32::from(raw.max_packet_size),
                interval: u16::from(raw.interval),
                // This UAC2 device uses a seven-byte endpoint descriptor.
                refresh: 0,
            }
        });
        Self {
            opened,
            device,
            direction,
            feedback,
        }
    }
    fn pcm(&self) -> Usb {
        let f = self.opened.format;
        let req = self.opened.request;
        let ep = Endpoint {
            number: u16::from(f.endpoint & 15),
            format: req.format.0.trailing_zeros(),
            rate_hz: req.rate,
            channels: f.channels,
            width: f.fmt_sz * 8,
        };
        Usb {
            bus: self.device.bus,
            device: u16::from(self.device.number),
            tx: (self.direction == Direction::Playback).then_some(ep),
            rx: (self.direction == Direction::Capture).then_some(ep),
        }
    }

    fn transfer(
        &self,
        sim: &Sim<XhciModel>,
        cfg: &Configured,
        events: BusAddr,
        peer: &UsbPeer,
        buffer: &impl DmaBuffer,
    ) {
        assert_eq!(peer.devices, [self.device]);
        assert!(peer.offloading && peer.dcbaa.is_none());
        buffer.sync_for_device(0, 512);
        let pcm = [5, 7, 9, 11];
        if self.direction == Direction::Playback {
            sim.with_device(|_, cx| cx.write(buffer.bus_addr(), &pcm));
        }
        let doorbell = |endpoint: u8, index: u64, length: u32| {
            let dir = Direction::from_endpoint(endpoint).unwrap();
            let ring = peer.rings[dir as usize].unwrap();
            assert!(length <= u32::from(ring.max_packet));
            let remote = Isoch {
                buffer: buffer.bus_addr().0 + index * 256,
                length,
                interrupter: 1,
                sia: true,
                flags: NormalFlags {
                    ioc: true,
                    ..NormalFlags::default()
                },
                ..Isoch::default()
            }
            .encode(ring.cycle);
            sim.with_device(|_, cx| cx.write(ring.first, &remote.to_bytes()));
            let target = (endpoint & 15) * 2 + (endpoint >> 7);
            cfg.host
                .controller()
                .doorbells()
                .ring(sim, self.device.slot, target, 0);
            sim.run(hw::wait::delay(sim, ms(1)));
            sim.with_device(|_, cx| {
                let addr = events.0 + 16 * index;
                assert_eq!(cx.read_u64_le(BusAddr(addr)), ring.first.0);
                assert_eq!(cx.read_u32_le(BusAddr(addr + 8)) >> 24, 1);
            });
        };
        let play = self.direction == Direction::Playback;
        doorbell(self.opened.format.endpoint, 0, if play { 4 } else { 48 });
        if let Some(sync) = self.opened.format.sync {
            doorbell(sync.endpoint, 1, 4);
        }
        sim.with_device(|m, cx| {
            let dev = m.device_mut(1).unwrap().function_mut().unwrap();
            if let Some(speaker) = dev.class_mut::<Uac1Speaker>() {
                assert_eq!(speaker.rate_sets.last(), Some(&self.opened.request.rate));
                assert_eq!(speaker.received[0].data, pcm);
            } else {
                let interface = dev.class_mut::<Uac2Interface>().unwrap();
                if play {
                    assert_eq!(interface.received[0].data, pcm);
                    assert_eq!(interface.feedback_sent, 1);
                    assert_eq!(
                        cx.read_u32_le(BusAddr(buffer.bus_addr().0 + 256)),
                        (self.opened.request.rate / 8000) << 16
                    );
                } else {
                    assert_eq!(interface.captured_bytes, 48);
                    let mut samples = [0; 48];
                    cx.read(buffer.bus_addr(), &mut samples);
                    assert_eq!(samples, core::array::from_fn(|i| i as u8));
                }
            }
        });
        buffer.sync_for_cpu(0, 512);
        // Inspect physical backing through the original CPU view as well.
        // The capture packet straddles the two translated pages.
        if !play {
            let mut captured = [0; 48];
            buffer.read_bytes(0, &mut captured);
            assert_eq!(captured, core::array::from_fn(|i| i as u8));
        } else if self.feedback.is_some() {
            assert_eq!(
                buffer.read_u32_le(256),
                (self.opened.request.rate / 8000) << 16
            );
        }
    }
}

fn run(function: usb_model::VirtualDevice, req: Request) {
    exercise(function, req, Restart::None);
}

fn exercise(function: usb_model::VirtualDevice, req: Request, reset: Restart) {
    let x = Sim::new(
        XhciModel::new(XConfig {
            scratchpad_count: 0,
            ..XConfig::default()
        }),
        DMA_BASE,
    );
    // Separate the platform power model from the xHCI class fixture.
    // Retain the wrapper votes through the entire host lifetime.
    let power = Sim::new(ExynosModel::new(WrapperModel::default()), DMA_BASE);
    let mut wrapper = Wrapper::new(power.mmio(), WrapperConfig::new(0)).unwrap();
    let route = Route {
        orientation: Orientation::Cc1,
        usb: Some(HostRoute {
            role: Role::Host,
            maximum: Speed::Super,
        }),
        display: None,
    };
    power
        .run(wrapper.start(&power, &mut resources(&power), route))
        .unwrap();
    let mut cfg = fixture::enumerate(&x, function);
    // The fixture approves CPU sleep with USB awake on these devices.
    let audio_device = Peripheral::configured(
        cfg.device.speed,
        cfg.device.descriptor.class,
        &cfg.config,
        true,
    );
    let mut topology = Topology::EMPTY;
    topology.add(audio_device, true);
    power
        .run(wrapper.ports(&power, &mut resources(&power), topology))
        .unwrap();
    let mut alts = [0; 32];
    let mut class = Class::attach(&cfg.config, &cfg.device, usb_audio::Config::LINUX, 0).unwrap();
    let stream = Stream::open(&x, &mut cfg, &mut class, &mut alts, req);
    translated::with_active(&x, |ring, erst, pcm| {
        let mut events = cfg
            .host
            .controller()
            .secondary(x.mmio(), 1, EventRing::new(ring, 256).unwrap(), erst)
            .unwrap();
        let event_ring = events.start(&x, true).unwrap();
        let s = Sim::new(Model::default(), AOC_BASE);
        let irq = mailbox();
        let mb = gs_mailbox::Mailbox::new(irq.mmio(), gs_mailbox::Config::AOC).unwrap();
        let output = Service::Output;
        let table = Layout::new(&[
            duplex(aoc_usb::SERVICE, Kind::Queue, 2080, 2),
            duplex(output.name(), Kind::Queue, 520, 2),
        ]);
        let mut aoc = Aoc::new(s.mmio(), s.alloc(16384, 4096), google_aoc::Config::LINUX).unwrap();
        let bytes = image(IPC as u32);
        let image = Image::parse(&bytes).unwrap();
        let mut peer = UsbPeer::new(UsbConfig::default());
        let mut audio = AudioPeer::new(AudioConfig::new(output));
        let mut session = Session::new(aoc_usb::Config::LINUX);
        let mut scratch = [0; MAX_COMMAND];
        let dev = cfg.device.handle;
        let last = 1 + u64::from(reset != Restart::None);
        let mut manager = loop {
            s.run(aoc.stage(&s, &image)).unwrap();
            let mut manager = Manager::loaded(&s, AOC_BASE, IPC, &table);
            s.run(aoc.start(&s, &mut manager, &[])).unwrap();
            let generation = aoc.generation();
            let port = aoc.open(0, &mb, 1, &s).unwrap();
            assert_eq!(port.generation(), Some(generation));
            let queue = Queue {
                s: &s,
                port,
                service: &table.services[0],
                peer: &mut peer,
            };
            let mut c = session.bind(queue, &mut scratch);
            if generation == 2 {
                assert!(!c.current());
                assert_eq!(s.run(c.stop(&s)), Err(aoc_usb::Error::Gone));
                assert_eq!(s.run(c.offload(&s, false)), Err(aoc_usb::Error::Gone));
                for dir in [Direction::Playback, Direction::Capture] {
                    assert!(c.loan(dir).unwrap().published);
                    assert_eq!(
                        x.run(c.reclaim(&x, &mut cfg.host, dir)),
                        Err(aoc_usb::Invalid::Loan.into())
                    );
                }
                // The old service has stopped. No remote controller has
                // rung the isoch doorbell. Retire and reclaim its reservations.
                c.after_reset(&s);
                assert!(c.current());
                for dir in [Direction::Playback, Direction::Capture] {
                    assert!(!c.loan(dir).unwrap().published);
                    x.run(c.reclaim(&x, &mut cfg.host, dir)).unwrap();
                }
            }
            s.run(c.start(&s, None)).unwrap();
            s.run(c.notify(&s, stream.device, true)).unwrap();
            s.run(c.offload(&s, true)).unwrap();
            let f = stream.opened.format;
            s.run(c.lend(&s, &mut cfg.host, dev, f.endpoint)).unwrap();
            if let Some(feedback) = f.sync {
                if generation < last && reset.interrupt() {
                    // Bind the live queue without the normal responding peer.
                    // Doorbell loss and reply cancellation both happen after
                    // the firmware-visible ownership change.
                    let plan = probe::Removal::after(if reset == Restart::Mailbox {
                        0
                    } else {
                        u64::MAX
                    });
                    let stalled = gs_mailbox::Mailbox::new(
                        probe::Faulty::new(irq.mmio(), &plan),
                        gs_mailbox::Config::AOC,
                    )
                    .unwrap();
                    let bare = aoc.open(0, &stalled, 1, &s).unwrap();
                    let mut interrupted = session.bind(bare, &mut scratch);
                    let from = s.records().len();
                    let result = s.run_within(
                        ms(1),
                        interrupted.lend(&s, &mut cfg.host, dev, feedback.endpoint),
                    );
                    if reset == Restart::Mailbox {
                        assert_eq!(result, Some(Err(aoc_usb::Error::Gone)));
                        assert_eq!(plan.lost_reads(), 1);
                    } else {
                        assert!(result.is_none());
                        assert_eq!(plan.lost_reads(), 0);
                    }
                    assert_eq!(interrupted.state(), aoc_usb::State::Pending);
                    assert!(interrupted.host_sleep(Some(dev), None).is_err());
                    for direction in [Direction::Playback, Direction::Capture] {
                        assert!(interrupted.loan(direction).unwrap().published);
                        assert_eq!(
                            x.run(interrupted.reclaim(&x, &mut cfg.host, direction)),
                            Err(aoc_usb::Invalid::Loan.into())
                        );
                    }
                    interrupt::committed(&s, &table.services[0], &mut peer, from);
                } else {
                    s.run(c.lend(&s, &mut cfg.host, dev, feedback.endpoint))
                        .unwrap();
                }
            }
            assert_eq!(session.generation(), Some(generation));
            if generation == last {
                break manager;
            }
            assert_eq!(generation, 1);
            assert_eq!(
                x.run(cfg.host.disable_device(&x, dev, ms(10))),
                Err(TransferError::Busy)
            );
            aoc.watchdog(&s);
            s.run(aoc.stop(&s, &mut manager)).unwrap();
            peer = UsbPeer::new(UsbConfig::default());
        };
        assert_eq!(
            x.run(cfg.host.disable_device(&x, dev, ms(10))),
            Err(TransferError::Busy)
        );
        let mut link = Link::new(output, aoc_audio::Timeouts::LINUX);
        {
            let port = aoc.open(1, &mb, 2, &s).unwrap();
            let mut queue = Queue {
                s: &s,
                port,
                service: &table.services[1],
                peer: &mut audio,
            };
            let mut c = link.bind(&mut queue, &mut scratch).unwrap();
            s.run(c.usb(&s, stream.pcm())).unwrap();
            if let Some(fb) = stream.feedback {
                s.run(c.usb_feedback(&s, fb, true)).unwrap();
            }
            s.run(c.usb_offload(&s, true)).unwrap();
        }
        {
            let port = aoc.open(0, &mb, 1, &s).unwrap();
            let c = session.bind(port, &mut scratch);
            let playback = (stream.direction == Direction::Playback).then_some(dev);
            let capture = (stream.direction == Direction::Capture).then_some(dev);
            assert_eq!(
                c.host_sleep(playback, capture),
                Ok(aoc_usb::HostSleep::KeepRunning)
            );
            wrapper.park_host(&power).unwrap();
            assert_eq!(wrapper.state(), WrapperState::Parked);
            assert!(!cfg.host.suspended());
            stream.transfer(&x, &cfg, event_ring.addr, &peer, &pcm);
            power
                .run(wrapper.resume(&power, &mut async |_| panic!(), false))
                .unwrap();
            assert!(c.current());
        }
        {
            let port = aoc.open(1, &mb, 2, &s).unwrap();
            let mut queue = Queue {
                s: &s,
                port,
                service: &table.services[1],
                peer: &mut audio,
            };
            let mut c = link.bind(&mut queue, &mut scratch).unwrap();
            s.run(c.usb_offload(&s, false)).unwrap();
            if let Some(fb) = stream.feedback {
                s.run(c.usb_feedback(&s, fb, false)).unwrap();
            }
        }
        assert_eq!(audio.history[0].cmd, audio::USB_CONFIG_V2);
        assert_eq!(audio.history[0].body, stream.pcm().encode().unwrap());
        if let Some(fb) = stream.feedback {
            assert_eq!(audio.history[1].body, fb.encode(true));
        }
        {
            let port = aoc.open(0, &mb, 1, &s).unwrap();
            let queue = Queue {
                s: &s,
                port,
                service: &table.services[0],
                peer: &mut peer,
            };
            let mut c = session.bind(queue, &mut scratch);
            s.run(c.offload(&s, false)).unwrap();
            for dir in [Direction::Playback, Direction::Capture] {
                if c.loan(dir).is_some() {
                    x.run(c.reclaim(&x, &mut cfg.host, dir)).unwrap();
                }
            }
            events.stop(&x).unwrap();
            assert_eq!(c.host_sleep(None, None), Ok(aoc_usb::HostSleep::Suspend));
            let mut bus = Bus {
                host: &mut cfg.host,
                hal: &x,
                usb: &usb::ctrl::Config::LINUX,
                dev: &cfg.device,
                config: &cfg.config,
                alts: &mut alts,
                scratch: &mut cfg.scratch,
            };
            x.run(class.close(&mut bus, &stream.opened)).unwrap();
            assert_eq!(alts, [0; 32]);
            s.run(c.notify(&s, stream.device, false)).unwrap();
            s.run(c.stop(&s)).unwrap();
        }
        assert!(!peer.host && !peer.offloading);
        x.run(cfg.host.disable_device(&x, dev, ms(10))).unwrap();
        x.run(cfg.host.controller().halt(&x)).unwrap();
        power
            .run(wrapper.stop(&power, &mut resources(&power)))
            .unwrap();
        power.with_device(|m, _| {
            assert!(m.held().is_empty(), "{:?}", m.held());
            assert!(m.violations().is_empty(), "{:?}", m.violations());
        });
        s.run(aoc.stop(&s, &mut manager)).unwrap();
    });
}
const PLAY: Request = Request {
    direction: usb_audio::Direction::Playback,
    channels: 2,
    rate: 48000,
    format: PcmFormats::S16_LE,
};

#[test]
fn uac1_playback() {
    run(Uac1Speaker::device(), PLAY);
}
#[test]
fn uac2_capture() {
    run(
        Uac2Interface::device(),
        Request {
            direction: usb_audio::Direction::Capture,
            format: PcmFormats::S32_LE,
            ..PLAY
        },
    );
}
#[test]
fn uac2_playback_and_explicit_feedback() {
    run(
        Uac2Interface::device(),
        Request {
            rate: 96000,
            ..PLAY
        },
    );
}

#[test]
fn watchdog_same_queues_and_endpoints_require_fresh_loans() {
    exercise(
        Uac2Interface::device(),
        Request {
            rate: 96000,
            ..PLAY
        },
        Restart::Active,
    );
}

#[test]
fn mailbox_removed_after_feedback_publication() {
    exercise(
        Uac2Interface::device(),
        Request {
            rate: 96000,
            ..PLAY
        },
        Restart::Mailbox,
    );
}

#[test]
fn cancelled_feedback_with_live_queue() {
    exercise(
        Uac2Interface::device(),
        Request {
            rate: 96000,
            ..PLAY
        },
        Restart::Cancelled,
    );
}

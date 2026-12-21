//! Route the CP control vector and independent downlink vectors.
use super::{Client, Stack};
use super::{Controller, Op, Signal};
use cpif::{
    Command, Flags, Interrupt, Mode,
    pktproc::{Rx, Status},
};
use exynos_cpif::{Event, Irq, Lane, Source, boot::Image};
use exynos_pcie::LinkPower;
use hw::MsiMsg;
use ipc::Datagram;
use s51xx_power::traffic::{Measure, Meter, Protocol, Queues, Rule, Step, Timing};
use sim::Device;

const RADIO: u8 = 245;
const CHANNEL: u8 = 185;

fn meter(platform: &Stack) -> Meter {
    Meter::new(
        platform.rc.now(),
        Timing {
            trigger_min_ms: 1,
            trigger_max_ms: 4,
            monitor_ms: 1,
            hold_ms: 2,
            stop_mbps: 0,
            idle_ms: 0,
        },
    )
    .unwrap()
}

fn tcp(payload: &[u8]) -> Vec<u8> {
    let mut b = vec![0; 40];
    b[0] = 0x45;
    b[9] = 6;
    b[32] = 0x50;
    b[33] = 0x10;
    b.extend_from_slice(payload);
    raw_ip::repair(&mut b, raw_ip::Checksum::Full).unwrap();
    b
}

impl Stack {
    fn queue_vectors(&self) -> [MsiMsg; 4] {
        let range = &self.bound.as_ref().unwrap().queues;
        core::array::from_fn(|i| range[i].message(0).unwrap())
    }
    fn control(&self) {
        let b = self.bound.as_ref().unwrap();
        let msi = b.hw.with_device(|m, _| m.message(0)).unwrap();
        assert!(self.rc.with_device(|m, _| m.message(msi)));
        let event = self.root.irq_handle().take_bank(0).unwrap();
        assert_eq!(event.vectors().collect::<Vec<_>>(), [b.lease.first()]);
        let ack = b.endpoint.irq_handle().unwrap().take_irq(msi).unwrap();
        assert_eq!(b.endpoint.on_irq(ack), Ok(s51xx_pcie::Source::Message));
    }
}

impl Client {
    fn event(&mut self, platform: &Stack) -> (Event, Irq) {
        assert!(self.s.irq_asserted());
        platform.control();
        let irq = self.ipc.take_irq(&self.s, Source::Message).unwrap();
        self.s.with_device(|m, _| m.radio.ack(Source::Message));
        (self.ipc.on_irq(&self.s, irq).unwrap(), irq)
    }
    fn announce(&mut self, platform: &mut Stack, expected: Interrupt) {
        let t = self.ipc.publish(&self.s).unwrap().unwrap();
        assert_eq!(t.message(), Some(expected));
        platform.notify(7);
        let received = self
            .s
            .with_device(|m, cx| m.radio.bell(cx, t.signal()))
            .unwrap();
        assert_eq!(received, t.message());
        self.ipc.notified(&self.s, t).unwrap();
    }
    pub(super) fn load(&mut self, platform: &mut Stack, payload: &[u8]) {
        self.ipc.prepare(&self.s, Mode::Boot, 0).unwrap();
        self.packet.prepare(&self.s).unwrap();
        self.ipc
            .begin_image(Image::Single, payload.len() as u32)
            .unwrap();
        self.ipc.append_image(payload).unwrap();
        self.ipc.offer(&self.s).unwrap();
        let ticket = self.ipc.publish(&self.s).unwrap().unwrap();
        assert!(ticket.image());
        platform.notify(7);
        self.s.with_device(|m, cx| {
            m.radio.boot(cx, Image::Single).unwrap();
            assert_eq!(m.radio.images[0], payload);
        });
        self.ipc.notified(&self.s, ticket).unwrap();
        self.s.run(self.ipc.finish_image(&self.s)).unwrap();
    }
    pub(super) fn negotiate(&mut self, platform: &mut Stack) {
        self.ipc.start(&self.s).unwrap();
        self.s
            .with_device(|m, cx| m.radio.send(cx, Interrupt::Command(Command::InitStart)))
            .unwrap();
        assert_eq!(self.event(platform).0, Event::Init);
        self.packet.arm(&self.s).unwrap();
        self.ipc.ack_init(&self.s).unwrap();
        self.announce(platform, Interrupt::Command(Command::InitDone));
        self.s.with_device(|m, cx| m.network.negotiate(cx)).unwrap();
        assert_eq!(self.event(platform).0, Event::Phone(self.ipc.config().caps));
        self.packet.start(&self.s).unwrap();
        self.ipc.activate(&self.s).unwrap();
        self.ipc.announce(&self.s).unwrap();
        self.announce(platform, Interrupt::Command(Command::InitEnd));
        self.s.run(self.ipc.wait_online(&self.s)).unwrap();
    }

    fn downlink(
        &mut self,
        platform: &mut Stack,
        body: &[u8],
        meter: &mut Meter,
    ) -> exynos_pktproc::Irq {
        let msgs = platform.queue_vectors();
        let queues = &platform.bound.as_ref().unwrap().queues;
        let route = self.packet.irq_handle(&msgs).unwrap();
        let descriptor = Rx {
            channel: CHANNEL,
            status: Status::DONE | Status::IPCS | Status::TCPC,
            ..Rx::default()
        };
        self.s.with_device(|m, cx| {
            for q in 0..4 {
                m.network.deliver(cx, q, descriptor, body).unwrap();
            }
            assert_eq!(m.network.asserted_vectors(), [0, 1, 2, 3]);
        });
        platform.rc.with_device(|m, _| {
            for msg in msgs {
                assert!(m.message(msg));
            }
        });

        for (i, msg) in msgs.iter().enumerate() {
            let q = i as u8;
            let capture = platform
                .root
                .irq_handle()
                .capture_bank(queues[i].bank())
                .unwrap();
            let pending = platform
                .root
                .on_capture(&platform.rc, capture, &[&queues[i]])
                .unwrap()
                .unwrap()
                .msi;
            assert_eq!(pending.vectors().collect::<Vec<_>>(), [queues[i].first()]);
            platform.root.mask_msi(&queues[i], 1).unwrap();
            let irq = route.take_irq(*msg).unwrap();
            assert_eq!(self.packet.on_irq(&self.s, irq), Ok(1 << q));
            let mut bytes = [0; 512];
            let mut port = self.packet.port(&self.s, q).unwrap();
            assert_eq!(
                port.try_recv_from(&mut bytes),
                Ok(Some((CHANNEL, body.len())))
            );
            assert_eq!(&bytes[..body.len()], body);
            meter.packet(&bytes[..body.len()]);
            self.s.with_device(|m, _| m.network.ack(q));
            assert_eq!(self.packet.on_irq(&self.s, irq), Ok(0));
            platform.root.mask_msi(&queues[i], 0).unwrap();
        }
        assert_eq!(self.packet.available(&self.s, 0), Ok(0));
        route.take_irq(msgs[3]).unwrap()
    }

    pub(super) fn traffic(&mut self, platform: &mut Stack, tag: u8) -> exynos_pktproc::Irq {
        self.send_receive(platform, tag, &mut meter(platform))
    }

    pub(super) fn monitor(&mut self, platform: &mut Stack, c: &mut Controller<Signal>) {
        let mut meter = meter(platform);
        let mut rule = Rule::new(
            true,
            &[Step {
                raise: 2,
                lower_mbps: 1,
                value: false,
            }],
            Protocol::Tcp,
            Measure::Rate,
        )
        .unwrap();
        assert_eq!(self.send_receive(platform, 1, &mut meter).queues(), 8);
        let clock = platform.rc.clone();
        clock.advance(hw::time::ms(1));
        let sample = meter.sample(clock.now(), Queues::default());
        // Four physically translated downlinks, each carrying 72 bytes.
        assert_eq!(sample.trigger.unwrap().tcp, 2);
        assert_eq!(rule.update(sample), Some(false));
        platform.command(c, Op::L1(rule.target()));
        assert_eq!(platform.root.link_power(), LinkPower::Off);
        clock.advance(hw::time::ms(1));
        assert_eq!(
            rule.update(meter.sample(clock.now(), Queues::default())),
            None
        );
        clock.advance(hw::time::ms(1));
        assert_eq!(
            rule.update(meter.sample(clock.now(), Queues::default())),
            Some(true)
        );
        platform.command(c, Op::L1(rule.target()));
        assert_eq!(platform.root.link_power(), LinkPower::L12);
    }

    fn send_receive(
        &mut self,
        platform: &mut Stack,
        tag: u8,
        meter: &mut Meter,
    ) -> exynos_pktproc::Irq {
        let ack = tcp(&[]);
        let body = tcp(&[tag; 32]);
        assert!(self.ipc.send(&self.s, RADIO, &[tag; 18]).unwrap());
        assert!(self.packet.send(&self.s, CHANNEL, &ack).unwrap());
        assert!(self.packet.send(&self.s, CHANNEL, &body).unwrap());
        self.ipc.notify(self.packet.notification()).unwrap();
        self.packet.notified();
        self.announce(platform, Interrupt::Data(Flags::SEND_FMT | Flags::SEND_RAW));
        assert!(self.packet.tx_pending(&self.s).unwrap());
        self.s.with_device(|m, cx| {
            assert_eq!(m.radio.collect(cx, Lane::Formatted, Mode::Ipc), Ok(1));
            assert_eq!(m.radio.packets.last().unwrap().body, [tag; 18]);
            for (q, expected) in [(0, &ack), (1, &body)] {
                assert_eq!(m.network.collect(cx, q), Ok(1));
                assert_eq!(&m.network.packets.last().unwrap().data, expected);
            }
            m.radio
                .deliver(cx, Lane::Formatted, RADIO, &[!tag; 10], 256)
                .unwrap();
        });
        assert!(!self.packet.tx_pending(&self.s).unwrap());
        assert_eq!(self.event(platform).0, Event::Data(Flags::SEND_FMT));
        let mut data = [0; 10];
        let header = self
            .ipc
            .receive_frame(&self.s, Lane::Formatted, &mut data)
            .unwrap()
            .unwrap();
        assert_eq!(header.channel(), RADIO);
        assert_eq!(data, [!tag; 10]);
        self.downlink(platform, &body, meter)
    }

    pub(super) fn crash(&mut self, platform: &Stack) -> Irq {
        // A prepared packet is still pending when the modem dies.
        assert!(
            self.packet
                .send(&self.s, CHANNEL, &tcp(b"unfinished"))
                .unwrap()
        );
        assert!(self.packet.tx_pending(&self.s).unwrap());
        self.s
            .with_device(|m, cx| m.radio.send(cx, Interrupt::Command(Command::CrashExit)))
            .unwrap();
        let (event, irq) = self.event(platform);
        assert_eq!(event, Event::Crash(Command::CrashExit));
        self.packet.stop(&self.s);
        assert!(self.ipc.send(&self.s, RADIO, b"x").is_err());
        assert!(self.packet.send(&self.s, CHANNEL, &tcp(b"x")).is_err());
        irq
    }
}

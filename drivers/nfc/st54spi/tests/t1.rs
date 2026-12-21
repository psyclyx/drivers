//! Synthetic T=1 peer, byte-level transport faults and bounded retries.
use hw::{Bound, time::ms};
use iso7816::{
    Command, Header,
    t1::{Address, Checksum, MAX_BLOCK},
};
use nfc::{
    Domains,
    Endpoint::{Controller as Nfcc, Element},
    Package,
};
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::{SimSpi, TargetBus};
use st54spi::{
    Config as Physical, Error, Fault, Invalid, Power, Wait,
    t1::{Card, Config, Progress, Retries, State},
};
use st54spi_model::{
    CLIENT, Control,
    t1::{Output, Peer, Request},
};

const CMD: &[u8] = &[0x80, 0, 2, 4];
const OK: &[u8] = &[0x90, 0];
fn config() -> Config {
    Config {
        block: Bound::new(ms(8), ms(2)),
        ..Config::GTO
    }
}
fn physical() -> Physical {
    Physical::new(CLIENT, Power::St54LEnable)
}
struct Fixture {
    h: Sim<FlatRegs>,
    bus: SimSpi,
    pins: Control,
    scratch: [u8; MAX_BLOCK],
    card: Card,
}
impl Fixture {
    fn new(cfg: Config, ifsc: u8) -> Self {
        let peer = Peer::new(cfg.address, cfg.checksum, ifsc);
        Self {
            h: Sim::new(FlatRegs::new(0), DMA_BASE),
            bus: SimSpi::new(TargetBus::default().with(CLIENT.cs, peer)),
            pins: Control::default(),
            scratch: [0; MAX_BLOCK],
            card: Card::new(physical(), cfg).unwrap(),
        }
    }
    fn peer(&mut self) -> &mut Peer {
        self.bus.bus.target::<Peer>(CLIENT.cs).unwrap()
    }
    fn start(&mut self) -> st54spi::Result<()> {
        self.h
            .run_within(
                ms(100),
                self.card
                    .link(&mut self.bus, &mut self.pins, &mut self.scratch)
                    .start(&self.h),
            )
            .unwrap()
    }
    fn opened() -> Self {
        let mut f = Self::new(config(), 32);
        f.start().unwrap();
        f
    }
    fn send<'d>(
        &mut self,
        cmd: &[u8],
        dst: &'d mut [u8],
    ) -> st54spi::Result<iso7816::Response<'d>> {
        self.h
            .run_within(
                ms(5000),
                self.card
                    .link(&mut self.bus, &mut self.pins, &mut self.scratch)
                    .exchange(&self.h, cmd, dst),
            )
            .unwrap()
    }
    fn stop(&mut self) {
        let mut link = self
            .card
            .link(&mut self.bus, &mut self.pins, &mut self.scratch);
        assert!(!link.stop(&self.h).unwrap());
        assert!(!link.stop(&self.h).unwrap());
        assert_eq!(self.card.state(), State::Stopped);
        assert_eq!(self.peer().invalid, 0);
        assert!(!self.pins.routed);
    }
}
#[test]
fn block_validation() {
    for cfg in [
        Config {
            ifsc: 0,
            ..config()
        },
        Config {
            ifsd: 255,
            ..config()
        },
        Config {
            address: Address::new(0, 0).unwrap(),
            ..config()
        },
        Config {
            block: Bound::new(ms(1), ms(3)),
            ..config()
        },
        Config {
            block: Bound::new(ms(1), ms(0)),
            ..config()
        },
        Config {
            retries: Retries {
                attempts: 0,
                ..Retries::AOSP
            },
            ..config()
        },
        Config {
            retries: Retries {
                multiplier: 0,
                ..Retries::AOSP
            },
            ..config()
        },
    ] {
        assert!(matches!(
            Card::new(physical(), cfg),
            Err(Error::Invalid(Invalid::Client))
        ));
    }
    let p = Physical {
        limit: MAX_BLOCK - 1,
        ..physical()
    };
    assert!(Card::new(p, config()).is_err());
    let mut f = Fixture::opened();
    assert_eq!(
        f.send(&CMD[..3], &mut [0; 2]),
        Err(Invalid::Apdu(iso7816::Error::Short).into())
    );
    assert_eq!(f.send(CMD, &mut [0; 1]), Err(Invalid::Response(2).into()));
    assert_eq!(f.peer().commands.len(), 0);
    f.stop();
}
#[test]
fn reset_and_chaining() {
    let mut cmd = [0; 1024];
    let payload: Vec<u8> = (0..700_u16).map(|i| i as u8).collect();
    let n = Command::new(
        Header {
            cla: 0x80,
            ins: 1,
            p1: 0,
            p2: 0,
        },
        &payload,
        Some(1024),
    )
    .unwrap()
    .encode(&mut cmd)
    .unwrap();
    let mut data = payload.clone();
    data.extend(OK);
    for (checksum, ifsc, ifsd) in [(Checksum::Lrc, 32, 17), (Checksum::Crc, 254, 254)] {
        let mut f = Fixture::new(
            Config {
                checksum,
                ifsd,
                ..config()
            },
            ifsc,
        );
        f.start().unwrap();
        assert_eq!(f.card.ifsc(), ifsc);
        assert_eq!(
            f.card.atr(),
            Some(&[0x80, 0x81, 0x11, ifsc, 0x10 ^ ifsc][..])
        );
        assert_eq!(f.peer().controls, [0xc5, 0xc1]);
        if checksum == Checksum::Lrc {
            assert_eq!(
                &f.bus.bus.messages[..4],
                &[
                    (0, vec![0x12, 0xc5, 0, 0xd7]),
                    (0, vec![0]),
                    (0, vec![0; 3]),
                    (0, vec![0; 5])
                ]
            );
        }
        f.peer().reply(&data);
        let mut out = [0; 1024];
        let r = f.send(&cmd[..n], &mut out).unwrap();
        assert_eq!(r.data, payload);
        assert!(r.status.success());
        assert_eq!(
            f.card.progress(),
            Progress {
                sent: n,
                received: data.len()
            }
        );
        f.peer().reply(&[0x61, 7]);
        assert_eq!(f.send(CMD, &mut out).unwrap().status.more(), Some(7));
        assert_eq!(f.peer().commands, [&cmd[..n], CMD]);
        f.stop();
    }
}
#[test]
fn incoming_supervisory_requests() {
    let mut f = Fixture::new(
        Config {
            ifsd: 2,
            ..config()
        },
        3,
    );
    f.start().unwrap();
    let peer = f.peer();
    peer.request(Request::Wait(7));
    peer.request(Request::Size(1));
    peer.request(Request::Acknowledge);
    peer.reply(&[1, 2, 3, 0x90, 0]);
    let mut out = [0; 8];
    assert_eq!(f.send(CMD, &mut out).unwrap().data, [1, 2, 3]);
    assert_eq!(f.card.ifsc(), 1);
    assert_eq!(f.peer().waits, [1]);
    assert_eq!(
        f.peer().controls,
        [0xc5, 0xc1, 0x20, 0xe3, 0xe1, 0x40, 0x80, 0x90, 0x80]
    );
    assert_eq!(f.peer().commands, [CMD]);
    f.stop();
}
#[test]
fn bounded_extensions_and_retry() {
    let mut f = Fixture::new(
        Config {
            retries: Retries {
                extensions: 1,
                multiplier: 4,
                ..Retries::AOSP
            },
            ..config()
        },
        32,
    );
    f.start().unwrap();
    f.peer().request(Request::Wait(3));
    f.peer().request(Request::Wait(4));
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Fault::Extensions.into()));
    assert_eq!(f.peer().waits, [3]);
    assert_eq!(f.card.state(), State::Failed);
    f.h.run(
        f.card
            .link(&mut f.bus, &mut f.pins, &mut f.scratch)
            .warm_reset(&f.h),
    )
    .unwrap();
    for _ in 0..3 {
        f.peer().request(Request::Reject);
    }
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Fault::Sequence.into()));
    assert_eq!(f.peer().commands.len(), 0);
    f.stop();
}
#[test]
fn retransmit_on_explicit_rejection_only() {
    for output in [Output::Corrupt, Output::Lost, Output::Delay(2)] {
        let mut f = Fixture::new(config(), 3);
        f.start().unwrap();
        f.peer().request(Request::Reject);
        f.peer().inject(Output::Good);
        f.peer().inject(output.clone());
        f.peer().inject(Output::Good);
        f.peer().inject(output);
        f.peer().reply(OK);
        assert!(f.send(CMD, &mut [0; 2]).unwrap().status.success());
        assert_eq!(f.peer().commands, [CMD]);
        let info: Vec<_> = f
            .peer()
            .controls
            .iter()
            .copied()
            .filter(|v| v & 0x80 == 0)
            .collect();
        assert_eq!(info, [0x20, 0x20, 0x40]);
        f.stop();
    }
}
#[test]
fn previous_card_block_does_not_advance() {
    let mut f = Fixture::new(
        Config {
            ifsd: 2,
            ..config()
        },
        32,
    );
    f.start().unwrap();
    f.peer().reply(&[1, 2, 3, 4, 0x90, 0]);
    f.peer().inject(Output::Good);
    f.peer().inject(Output::Duplicate);
    f.peer().inject(Output::Corrupt);
    assert_eq!(f.send(CMD, &mut [0; 8]).unwrap().data, [1, 2, 3, 4]);
    assert_eq!(f.peer().controls, [0xc5, 0xc1, 0, 0x90, 0x90, 0x91, 0x80]);
    f.stop();
}
#[test]
fn card_abort_and_resync() {
    let mut f = Fixture::opened();
    f.peer().request(Request::Resync);
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Fault::Resynchronized.into()));
    assert_eq!(f.peer().controls, [0xc5, 0xc1, 0, 0xc0, 0xc1]);
    assert_eq!(f.card.state(), State::Ready);
    f.peer().request(Request::Abort);
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Fault::Aborted.into()));
    assert_eq!(f.peer().controls.last(), Some(&0xe2));
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Invalid::State.into()));
    assert_eq!(f.peer().commands.len(), 0);
    f.stop();
}
#[test]
fn oversize_response_is_drained() {
    let mut f = Fixture::new(
        Config {
            ifsd: 2,
            ..config()
        },
        32,
    );
    f.start().unwrap();
    f.peer().reply(&[0, 1, 2, 3, 0x90, 0]);
    f.peer().reply(&[0x6c, 0]);
    assert_eq!(f.send(CMD, &mut [0; 3]), Err(Invalid::Response(6).into()));
    assert_eq!(
        f.card.progress(),
        Progress {
            sent: 4,
            received: 6
        }
    );
    assert_eq!(
        f.send(CMD, &mut [0; 2]).unwrap().status.corrected(),
        Some(256)
    );
    assert_eq!(f.peer().commands, [CMD, CMD]);
    f.stop();
}
#[test]
fn malformed_or_missing() {
    let mut f = Fixture::new(config(), 32);
    f.peer()
        .inject(Output::Substitute(0xe5, vec![0x80, 0x81, 0x11, 32, 0]));
    assert_eq!(
        f.start(),
        Err(Fault::Frame(iso7816::Error::Checksum).into())
    );
    f.stop();
    f.peer().inject(Output::Good);
    f.peer().inject(Output::Substitute(0xe1, vec![10]));
    assert_eq!(f.start(), Err(Fault::Sequence.into()));
    f.stop();
    f.peer().inject(Output::Corrupt);
    f.start().unwrap();
    f.peer().reply(&[0x90]);
    assert_eq!(
        f.send(CMD, &mut [0; 2]),
        Err(Fault::Frame(iso7816::Error::Short).into())
    );
    f.stop();
    f.start().unwrap();
    assert!(matches!(
        f.send(CMD, &mut [0; 2]),
        Err(Error::Timeout {
            waiting_for: Wait::Block,
            ..
        })
    ));
    f.stop();
    f.start().unwrap();
    f.bus.vanish();
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Error::Gone));
    assert_eq!(f.card.transport(), st54spi::State::Failed);
    f.stop();
}
#[test]
fn malformed_control_and_size() {
    for (packet, fault) in [
        (
            Output::Substitute(0xc1, vec![0]),
            Fault::Frame(iso7816::Error::Length),
        ),
        (
            Output::Substitute(0x04, vec![1]),
            Fault::Frame(iso7816::Error::Control),
        ),
        (Output::Substitute(0xe1, vec![2]), Fault::Sequence),
        (Output::Substitute(0x82, vec![]), Fault::Sequence),
        (Output::Substitute(0, vec![1, 2, 3]), Fault::Sequence),
    ] {
        let mut f = Fixture::new(
            Config {
                ifsd: 2,
                ..config()
            },
            32,
        );
        f.start().unwrap();
        f.peer().reply(OK);
        f.peer().inject(packet);
        assert_eq!(f.send(CMD, &mut [0; 3]), Err(fault.into()));
        assert_eq!(f.card.state(), State::Failed);
        assert_eq!(f.peer().commands, [CMD]);
        f.stop();
    }
}
#[test]
fn command_too_early_and_partial_read() {
    let mut f = Fixture::new(config(), 2);
    f.start().unwrap();
    f.peer().inject(Output::Substitute(0, OK.to_vec()));
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Fault::Sequence.into()));
    assert_eq!(f.peer().commands.len(), 0);
    f.stop();
    let mut f = Fixture::opened();
    f.peer().reply(OK);
    // One complete command, NAD and one byte of the prologue.
    f.bus.inject(spi_model::Fault::FailAfter(CMD.len() + 4 + 2));
    assert_eq!(
        f.send(CMD, &mut [0; 2]),
        Err(Fault::Bus(hw::Kind::Device).into())
    );
    assert_eq!(f.card.transport(), st54spi::State::Failed);
    assert_eq!(f.peer().commands, [CMD]);
    let mut link = f.card.link(&mut f.bus, &mut f.pins, &mut f.scratch);
    assert_eq!(f.h.run(link.warm_reset(&f.h)), Err(Invalid::State.into()));
    f.h.run(link.recover(&f.h)).unwrap();
    f.peer().reply(OK);
    assert!(f.send(CMD, &mut [0; 2]).unwrap().status.success());
    f.stop();
}
#[test]
fn handoff_and_renegotiate() {
    let mut f = Fixture::new(config(), 32);
    let mut link = f.card.link(&mut f.bus, &mut f.pins, &mut f.scratch);
    f.h.run(link.handoff(&f.h)).unwrap();
    f.h.run(link.resync(&f.h)).unwrap();
    assert_eq!(f.peer().controls, [0xc0, 0xc1, 0xc0, 0xc1]);
    assert!(!f.pins.enabled);
    assert_eq!(f.card.atr(), None);
    f.peer().reply(OK);
    assert!(f.send(CMD, &mut [0; 2]).unwrap().status.success());
    f.stop();
}
#[test]
fn interrupted_reset_and_missing_response() {
    let mut f = Fixture::new(config(), 32);
    let mut package = Package::new(Domains::Separate);
    package.claim(Nfcc).unwrap();
    let mut link = f
        .card
        .shared(&mut f.bus, &mut f.pins, &mut f.scratch, &mut package);
    assert_eq!(
        f.h.run(link.start(&f.h)),
        Err(Invalid::Package(nfc::Error::Closed).into())
    );
    package.claim(Element).unwrap();
    let mut link = f
        .card
        .shared(&mut f.bus, &mut f.pins, &mut f.scratch, &mut package);
    assert!(f.h.run_within(ms(16), link.start(&f.h)).is_none());
    assert_eq!(package.resetting(), Some(Element));
    assert_eq!(f.card.state(), State::Starting);
    assert_eq!(f.peer().controls, [0xc5]);
    let mut link = f
        .card
        .shared(&mut f.bus, &mut f.pins, &mut f.scratch, &mut package);
    f.h.run(link.recover(&f.h)).unwrap();
    assert!(package.resetting().is_none());
    assert_eq!(f.send(CMD, &mut [0; 2]), Err(Invalid::State.into()));
    let mut link = f
        .card
        .shared(&mut f.bus, &mut f.pins, &mut f.scratch, &mut package);
    assert!(
        f.h.run_within(ms(1), link.exchange(&f.h, CMD, &mut [0; 2]))
            .is_none()
    );
    assert_eq!(f.card.state(), State::Exchanging);
    assert_eq!(f.peer().commands, [CMD]);
    let mut link = f
        .card
        .shared(&mut f.bus, &mut f.pins, &mut f.scratch, &mut package);
    assert_eq!(
        f.h.run(link.exchange(&f.h, CMD, &mut [0; 2])),
        Err(Invalid::State.into())
    );
    f.h.run(link.recover(&f.h)).unwrap();
    assert!(link.stop(&f.h).unwrap());
    package.route(true).unwrap();
}
#[test]
fn futures() {
    let mut spi =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let h = hw::NopHal::new();
    let mut pins = Control::default();
    let mut card = Card::new(physical(), config()).unwrap();
    let mut buf = [0; MAX_BLOCK];
    let mut r = [0; 2];
    let mut link = card.link(&mut spi, &mut pins, &mut buf);
    let check = |s: &str, n: usize| println!("{s} {n}");
    {
        let f = link.start(&h);
        hw::testing::assert_send(&f);
        check("start", size_of_val(&f));
    }
    {
        let f = link.exchange(&h, CMD, &mut r);
        hw::testing::assert_send(&f);
        check("exchange", size_of_val(&f));
    }
    {
        let f = link.recover(&h);
        hw::testing::assert_send(&f);
        check("recover", size_of_val(&f));
    }
}

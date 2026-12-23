//! LPASS hardware votes and codec gates through the actual AFE provider.
mod common;
#[path = "clocks/dma.rs"]
mod dma;
use bolero_model::Supply as Feed;
use common::{Memory, sim};
use lpass_clock::{Clock, Clocks as _, Manager, Mask, State};
use q6::afe::{self, Block, Divider};
use q6audio::{Clocks, Error, Fault, Invalid, Source};
use q6audio_model::{Fault as Inject, Port, clock_sources as all_sources};

fn rate(id: u32) -> afe::Clock {
    afe::Clock::internal(id, 12_288_000)
}
#[test]
fn aliases_share_only_identical_votes() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let block = Source::Hardware(Block::Macro);
    let mut clocks = Clocks::new(&[(Clock::Macro, block), (Clock::Audio, block)]).unwrap();
    for clock in [Clock::Macro, Clock::Macro, Clock::Audio] {
        s.run(clocks.bind(&mut client).set(&s, clock, true))
            .unwrap();
    }
    assert_eq!(client.channel().owned(), 1);
    assert_eq!(clocks.vote(Clock::Macro), clocks.vote(Clock::Audio));
    let vote = clocks.vote(Clock::Audio).unwrap();
    assert_eq!(
        s.with_device(|m, _| m.votes[&(Block::Macro as u32)]),
        vote.value()
    );
    s.run(clocks.bind(&mut client).set(&s, Clock::Macro, false))
        .unwrap();
    assert_eq!(clocks.enabled(), Mask::AUDIO);
    assert_eq!(s.with_device(|m, _| m.requests.len()), 3);
    s.with_device(|m, _| m.inject(Inject::Reject(7)));
    assert_eq!(
        s.run(clocks.bind(&mut client).set(&s, Clock::Audio, false)),
        Err(Error::Device(Fault::Status(7)))
    );
    assert_eq!(clocks.vote(Clock::Audio), Some(vote));
    s.run(clocks.bind(&mut client).set(&s, Clock::Audio, false))
        .unwrap();
    assert_eq!(client.channel().owned(), 0);
    assert_eq!(clocks.enabled(), Mask::NONE);
    assert!(s.with_device(|m, _| m.votes.is_empty()));
    assert!(
        Clocks::new(&[
            (Clock::Rx, Source::Rate(rate(9))),
            (Clock::Tx, Source::Rate(afe::Clock::internal(9, 128)))
        ])
        .is_err()
    );
    assert!(Clocks::new(&[(Clock::Macro, block), (Clock::Macro, block)]).is_err());
    assert!(Clocks::new(&[(Clock::Rx, Source::Rate(rate(0)))]).is_err());
}
#[test]
fn divider_falls_back_only_on_unsupported() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let internal = rate(11);
    let external = afe::Clock {
        divider: Some(Divider {
            twice: 4,
            m: 1,
            n: 4,
            d: 2,
        }),
        ..internal
    };
    assert!(Clocks::new(&[(Clock::Rx, Source::External(external, rate(4)))]).is_err());
    assert!(Clocks::new(&[(Clock::Rx, Source::External(internal, external))]).is_err());
    let mut clocks = Clocks::new(&[(Clock::Rx, Source::External(external, internal))]).unwrap();
    s.with_device(|m, _| m.inject(Inject::Reject(4)));
    assert_eq!(
        s.run(clocks.bind(&mut client).set(&s, Clock::Rx, true)),
        Err(Error::Device(Fault::Status(4)))
    );
    assert!(clocks.rate(Clock::Rx).is_none());
    s.with_device(|m, _| m.inject(Inject::Reject(3)));
    s.run(clocks.bind(&mut client).set(&s, Clock::Rx, true))
        .unwrap();
    assert_eq!(clocks.rate(Clock::Rx), Some(internal));
    assert_eq!(s.with_device(|m, _| m.requests.len()), 5);
    assert_eq!(s.with_device(|m, _| m.clocks[&internal.id]), internal.hz);
    s.run(clocks.bind(&mut client).set(&s, Clock::Rx, false))
        .unwrap();
    s.run(clocks.bind(&mut client).set(&s, Clock::Rx, true))
        .unwrap();
    assert_eq!(clocks.rate(Clock::Rx), Some(external));
    s.run(clocks.bind(&mut client).set(&s, Clock::Rx, false))
        .unwrap();
    assert!(s.with_device(|m, _| m.clocks.is_empty()));
}
#[test]
fn manager_reconciles_only_definite_rejections() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let mut clocks = Clocks::new(&[
        (Clock::Macro, Source::Hardware(Block::Macro)),
        (Clock::Tx, Source::Rate(rate(2))),
    ])
    .unwrap();
    let mut manager = Manager::<2>::new();
    {
        let mut gates = clocks.bind(&mut client);
        assert!(
            s.run(
                manager
                    .port(&mut gates, 0)
                    .unwrap()
                    .request(&s, Mask::MACRO | Mask::RX)
            )
            .is_err()
        );
        assert_eq!(manager.state(), State::Rejected);
        assert_eq!(manager.physical(), Mask::MACRO);
        s.run(manager.recover(&mut gates, &s)).unwrap();
        assert_eq!(manager.physical(), Mask::NONE);
        s.run(
            manager
                .port(&mut gates, 0)
                .unwrap()
                .request(&s, Mask::MACRO),
        )
        .unwrap();
        s.with_device(|m, _| m.inject(Inject::Missing));
        assert!(
            s.run(manager.port(&mut gates, 1).unwrap().request(&s, Mask::TX))
                .is_err()
        );
        assert_eq!(manager.state(), State::Unknown);
        assert!(s.run(manager.recover(&mut gates, &s)).is_err());
        assert_eq!(manager.physical(), Mask::MACRO);
        assert_eq!(s.with_device(|m, _| m.clocks.len()), 1);
    }
    assert_eq!(clocks.after_reset(&c), Err(Error::Invalid(Invalid::Peer)));
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    clocks.after_reset(&c).unwrap();
    manager.reset(&s);
    assert_eq!(clocks.enabled(), Mask::NONE);
    assert_eq!(manager.state(), State::Ready);
}
#[test]
fn bolero_gate_and_mux_with_live_afe_votes() {
    exercise_codec(false);
}
#[test]
fn reference_clock_holds_digital_vote_until_lpi_and_codec_stop() {
    exercise_codec(true);
}
fn digital_profile() -> bolero::Config {
    use bolero::{Bank, Config, Divider, Root, Timeouts};
    Config {
        hardware: Mask::MACRO | Mask::AUDIO,
        npl: Mask::TX_NPL | Mask::RX_NPL | Mask::VA_NPL,
        rx_root: Root::Transmit,
        va_root: Root::Dedicated,
        capture_bus: Bank::Va,
        reset_links: true,
        frame_sync: true,
        tx_dmic: Divider::Div3,
        va_dmic: Divider::Div16,
        bcl: None,
        timeouts: Timeouts::LINUX,
    }
}
fn exercise_codec(share_pins: bool) {
    use bolero::{Bank, Controller, Family};
    use bolero_model::{Model, ModelConfig, windows};
    use lpass_lpi::{
        Config as PinConfig, Controller as Pins, Direction, Pad, Pull, Settings, Slew,
    };
    use lpass_lpi_model::{Model as PinModel, ModelConfig as PinProfile};
    use sim::{DMA_BASE, Sim};
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let entries = all_sources();
    let mut clocks = Clocks::new(&entries).unwrap();
    let mut manager = Manager::<2>::new();
    let bs = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let cfg = digital_profile();
    let mut codec = Controller::new(windows(bs.mmio()), cfg).unwrap();
    let mut feed = Feed::with_provider(&bs, clocks.bind(&mut client), Mask::NONE);
    let pin_bus = Sim::new(PinModel::new(PinProfile::default()), DMA_BASE);
    let pads = [Pad {
        slot: 4,
        functions: 0b101,
        slew: Some(Slew::Local(12)),
    }];
    let mut pins = Pins::new(pin_bus.mmio(), None, PinConfig::new(&pads)).unwrap();
    let vote = || s.with_device(|m, _| m.votes.get(&(Block::Digital as u32)).copied());
    let boot = if share_pins {
        let mut slot = manager.port(&mut feed, 1).unwrap();
        s.run(slot.request(&s, Mask::AUDIO)).unwrap();
        pins.start(&pin_bus).unwrap();
        let boot = pins.save(0).unwrap();
        pins.configure(
            0,
            Settings {
                mux: 2,
                pull: Pull::Keeper,
                drive_ma: 6,
                direction: Direction::Input,
                slew: Some(2),
            },
        )
        .unwrap();
        Some((boot, vote().unwrap()))
    } else {
        None
    };
    let mut slot = manager.port(&mut feed, 0).unwrap();
    bs.run(codec.start(&mut slot, &bs)).unwrap();
    assert_eq!(s.with_device(|m, _| m.votes.len()), 2);
    bs.run(codec.receive_link(&mut slot, &bs, Some(Family::Native)))
        .unwrap();
    bs.run(codec.capture_link(&mut slot, &bs, Some(Bank::Va)))
        .unwrap();
    assert!(bs.with_device(|m, _| m.native()));
    assert!(s.with_device(|m, _| m.clocks.contains_key(&(Clock::Rx as u32))));
    bs.run(codec.capture_link(&mut slot, &bs, None)).unwrap();
    bs.run(codec.receive_link(&mut slot, &bs, None)).unwrap();
    // The pin controller can keep the same reference-clock request
    // across a codec sleep. Its own idle transition releases the
    // final digital vote without reprogramming the mux.
    bs.run(codec.suspend(&mut slot, &bs)).unwrap();
    assert_eq!(vote(), boot.map(|(_, handle)| handle));
    assert!(s.with_device(|m, _| m.clocks.is_empty() && m.votes.len() == usize::from(share_pins)));
    bs.run(codec.resume(&mut slot, &bs)).unwrap();
    if let Some((_, handle)) = boot {
        assert_eq!(vote(), Some(handle));
    }
    assert_eq!(s.with_device(|m, _| m.votes.len()), 2);
    bs.run(codec.suspend(&mut slot, &bs)).unwrap();
    if share_pins {
        pins.stop(&pin_bus, &[]).unwrap();
        let mut slot = manager.port(&mut feed, 1).unwrap();
        s.run(slot.request(&s, Mask::NONE)).unwrap();
        assert!(vote().is_none());
        assert!(pins.save(0).is_err());
        s.run(slot.request(&s, Mask::AUDIO)).unwrap();
        pins.start(&pin_bus).unwrap();
        assert_eq!(pins.save(0).unwrap().settings().mux, 2);
    }
    let retained = vote();
    let mut slot = manager.port(&mut feed, 0).unwrap();
    bs.run(codec.resume(&mut slot, &bs)).unwrap();
    bs.run(codec.stop(&mut slot, &bs)).unwrap();
    assert_eq!(bs.with_device(|m, _| (m.glitches, m.unpowered)), (0, 0));
    if let Some((boot, _)) = boot {
        assert_eq!(feed.active(), Mask::AUDIO);
        assert_eq!(vote(), retained);
        assert!(retained.is_some());
        assert_eq!(pins.save(0).unwrap().settings().mux, 2);
        pins.stop(&pin_bus, &[boot]).unwrap();
        let mut slot = manager.port(&mut feed, 1).unwrap();
        s.run(slot.request(&s, Mask::NONE)).unwrap();
    }
    assert_eq!(feed.active(), Mask::NONE);
    assert_eq!(clocks.enabled(), Mask::NONE);
    assert!(s.with_device(|m, _| m.votes.is_empty() && m.clocks.is_empty()));
    c.stop(&s).unwrap();
}

#[test]
fn duplicate_and_aliased_clock_enables_check_firmware_lifetime() {
    for next in [Clock::Macro, Clock::Audio] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let block = Source::Hardware(Block::Macro);
        let mut clocks = Clocks::new(&[(Clock::Macro, block), (Clock::Audio, block)]).unwrap();
        s.run(
            clocks
                .bind(&mut c.bind(&mut Port(&s)))
                .set(&s, Clock::Macro, true),
        )
        .unwrap();
        let mut replacement = ipc_model::Boot::new(Port(&s), 0);
        assert_eq!(
            s.run(
                clocks
                    .bind(&mut c.bind(&mut replacement))
                    .set(&s, next, true)
            ),
            Err(Error::Gone)
        );
        assert_eq!(c.state(), q6audio::State::Failed);
        assert_eq!(clocks.enabled(), Mask::MACRO);
        assert!(clocks.after_reset(&c).is_err());
        c.after_reset(&s).unwrap();
        clocks.after_reset(&c).unwrap();
        assert_eq!(clocks.enabled(), Mask::NONE);
    }
}

#[test]
fn shared_digital_request_fails_before_a_restarted_provider_can_be_reused() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut clocks = Clocks::new(&all_sources()).unwrap();
    let mut mgr = Manager::<2>::new();
    s.run(
        mgr.port(&mut clocks.bind(&mut c.bind(&mut Port(&s))), 0)
            .unwrap()
            .request(&s, Mask::AUDIO),
    )
    .unwrap();
    let mut replacement = ipc_model::Boot::new(Port(&s), 0);
    let mut client = c.bind(&mut replacement);
    let result = s.run(
        mgr.port(&mut clocks.bind(&mut client), 1)
            .unwrap()
            .request(&s, Mask::AUDIO),
    );
    assert_eq!(result, Err(lpass_clock::Error::Gone));
    assert_eq!(mgr.state(), State::Unknown);
    assert_eq!(c.state(), q6audio::State::Failed);
    assert_eq!(mgr.requested(1), Ok(Mask::NONE));
    assert_eq!(clocks.enabled(), Mask::AUDIO);
    s.with_device(|m, _| m.reset());
    c.after_reset(&s).unwrap();
    clocks.after_reset(&c).unwrap();
    mgr.reset(&s);
    let mut client = c.bind(&mut replacement);
    s.run(client.start(&s)).unwrap();
    s.run(
        mgr.port(&mut clocks.bind(&mut client), 1)
            .unwrap()
            .request(&s, Mask::AUDIO),
    )
    .unwrap();
    s.run(
        mgr.port(&mut clocks.bind(&mut client), 1)
            .unwrap()
            .request(&s, Mask::NONE),
    )
    .unwrap();
    c.stop(&s).unwrap();
}

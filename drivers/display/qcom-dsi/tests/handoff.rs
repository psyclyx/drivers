//! Continuous video, stale DMA state and surprise removal.
use dsi_model::{CLIENT, LINK};
use hw::Mmio;
use probe::{Faulty, Removal, audit};
use qcom_dsi::{
    Config, Controller, Error, Fault, Invalid, Revision, State,
    regs::{
        CLK_CTRL, CLKOUT_TIMING_CTRL, CTRL, DSI, EOT_PACKET_CTRL, ERR_INT_MASK0, HS_TIMER_CTRL,
        INT_CTRL, LANE_CTRL, LANE_SWAP_CTRL, MISR_VIDEO_CTRL, SPLIT_LINK, STATUS, TIMING_DB_MODE,
        VIDEO_MODE_CTRL, VIDEO_MODE_TOTAL,
    },
};
use qcom_dsi_model::Host;
use sim::{Access, DMA_BASE, Sim};

const CFG: Config = Config::new(LINK, 12, 8);

fn firmware(s: &Sim<Host>, commands: bool) -> Revision {
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    s.run(c.stop(s)).unwrap();
    c.start(s).unwrap();
    c.stream(s, true).unwrap();
    c.interrupts(true).unwrap();
    s.run(CLIENT.brightness(&mut c, s, 0x1234)).unwrap();
    if !commands {
        s.mmio().write(CTRL, s.mmio().read(CTRL) & !4);
    }
    s.with_device(|d, _| d.vblank());
    c.revision().unwrap()
}

fn readonly(s: &Sim<Host>, start: usize) {
    assert!(
        s.trace()[start..]
            .iter()
            .all(|a| !matches!(a, Access::Write { .. }))
    );
}

#[test]
fn live_video_keeps_pending_events_and_opens_commands_on_first_use() {
    for commands in [false, true] {
        for stream_off in [false, true] {
            let s = Sim::new(Host::default(), DMA_BASE);
            let rev = firmware(&s, commands);
            let m = s.mmio();
            let mut c = Controller::new(&m, CFG).unwrap();
            let mask = m.read(INT_CTRL) & !(1 << 16);
            let start = s.trace().len();
            c.adopt(&s, rev).unwrap();
            assert_eq!(c.state(), State::Streaming);
            assert_eq!(c.adopt(&s, rev), Err(Error::Invalid(Invalid::State)));
            readonly(&s, start);
            assert!(s.irq_asserted());
            assert!(c.take_irq().unwrap().unwrap().video);
            assert_eq!(m.read(INT_CTRL), mask);
            assert_eq!(m.read(CTRL) & 4 != 0, commands);
            if stream_off {
                c.stream(&s, false).unwrap();
            } else {
                c.mode_set(&s, LINK.with_vfp_refresh(30).unwrap()).unwrap();
                s.with_device(|d, _| d.vblank());
                assert!(c.take_irq().unwrap().unwrap().video);
            }
            let mut level = [0; 2];
            s.run(CLIENT.read(&mut c, &s, 0x52, &mut level)).unwrap();
            assert_eq!(level, [0x12, 0x34]);
            assert_eq!(m.read(CTRL) & 7, if stream_off { 5 } else { 7 });
            s.run(c.stop(&s)).unwrap();
        }
    }
}

#[test]
fn firmware_reserved_bits_do_not_force_a_modeset() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let rev = firmware(&s, true);
    let m = s.mmio();
    for r in [CTRL, CLK_CTRL, CLKOUT_TIMING_CTRL, EOT_PACKET_CTRL] {
        m.write(r, m.read(r) | (1 << 31));
    }
    // Disabled split-link selectors have no effect.
    m.write(SPLIT_LINK, 0x50_3000);
    let mut c = Controller::new(&m, CFG).unwrap();
    let start = s.trace().len();
    c.adopt(&s, rev).unwrap();
    readonly(&s, start);
    assert!(c.take_irq().unwrap().unwrap().video);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn firmware_without_receive_checks_is_adopted_if_expected() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let rev = firmware(&s, true);
    let m = s.mmio();
    m.write(CTRL, m.read(CTRL) & !0x110_0000);
    let mut c = Controller::new(&m, CFG).unwrap();
    assert!(matches!(
        c.adopt(&s, rev),
        Err(Error::Device(Fault::Engines(0x1f7)))
    ));
    let cfg = Config {
        check_rx: false,
        ..CFG
    };
    let mut c = Controller::new(&m, cfg).unwrap();
    let start = s.trace().len();
    c.adopt(&s, rev).unwrap();
    readonly(&s, start);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn inherit_leaves_other_choices_of_firmware_alone() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let rev = firmware(&s, true);
    let m = s.mmio();
    // OnePlus DE2117 (SM4350), as its bootloader leaves them.
    let other = [
        (LANE_SWAP_CTRL, 0),
        (LANE_CTRL, m.read(LANE_CTRL) | 1 << 24),
        (HS_TIMER_CTRL, 0x4_ea60),
        (MISR_VIDEO_CTRL, 0),
        (ERR_INT_MASK0, 0x7fff_fbff),
    ];
    for (r, value) in other {
        let old = m.read(r);
        m.write(r, value);
        let mut c = Controller::new(&m, CFG).unwrap();
        let refused = Error::Device(Fault::Handoff(r.offset as u32));
        assert_eq!(c.adopt(&s, rev), Err(refused));
        m.write(r, old);
    }
    for (r, value) in other {
        m.write(r, value);
    }
    let mut c = Controller::new(&m, CFG).unwrap();
    let start = s.trace().len();
    c.inherit(&s, rev).unwrap();
    readonly(&s, start);
    let mut level = [0; 2];
    s.run(CLIENT.read(&mut c, &s, 0x52, &mut level)).unwrap();
    assert_eq!(level, [0x12, 0x34]);
    for (r, value) in other {
        assert_eq!(m.read(r), value);
    }

    // The picture still has to be the expected one.
    for r in [VIDEO_MODE_CTRL, VIDEO_MODE_TOTAL, SPLIT_LINK] {
        let old = m.read(r);
        m.write(r, old ^ 1);
        let mut c = Controller::new(&m, CFG).unwrap();
        let refused = Error::Device(Fault::Handoff(r.offset as u32));
        assert_eq!(c.inherit(&s, rev), Err(refused));
        m.write(r, old);
    }
}

#[test]
fn reject_mismatch_busy_or_pending_program_before_reset() {
    for (r, bit) in [
        (LANE_SWAP_CTRL, 1),
        (CLK_CTRL, 1),
        (VIDEO_MODE_TOTAL, 1 << 16),
        (VIDEO_MODE_CTRL, 1 << 29),
        (VIDEO_MODE_CTRL, 1 << 25),
        (VIDEO_MODE_CTRL, 1 << 28),
        (SPLIT_LINK, 1),
        (CLKOUT_TIMING_CTRL, 1 << 8),
        (EOT_PACKET_CTRL, 1 << 4),
        (TIMING_DB_MODE, 1),
        (CTRL, 2),
        (INT_CTRL, 2),
    ] {
        let s = Sim::new(Host::default(), DMA_BASE);
        let rev = firmware(&s, true);
        let m = s.mmio();
        m.write(r, m.read(r) ^ bit);
        let mut c = Controller::new(&m, CFG).unwrap();
        let start = s.trace().len();
        assert!(matches!(c.adopt(&s, rev), Err(Error::Device(_))));
        assert_eq!(c.state(), State::Attached);
        readonly(&s, start);
        s.run(c.stop(&s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
    }

    let s = Sim::new(Host::default(), DMA_BASE);
    let rev = firmware(&s, true);
    let mut c = Controller::new(s.mmio(), CFG).unwrap();
    let start = s.trace().len();
    let wrong = Revision {
        hardware: rev.hardware ^ 1,
        ..rev
    };
    assert_eq!(c.adopt(&s, wrong), Err(Error::Invalid(Invalid::Link)));
    s.with_device(|d, _| d.error(STATUS, 2));
    assert_eq!(c.adopt(&s, rev), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(c.state(), State::Attached);
    readonly(&s, start);
    s.mmio().write(STATUS, 2);
    let start = s.trace().len();
    assert!(matches!(
        c.adopt(&s, rev),
        Err(Error::Device(Fault::Interrupts(_)))
    ));
    readonly(&s, start);
    assert!(s.irq_asserted());
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn audit_and_removal() {
    let s = Sim::new(Host::default(), DMA_BASE);
    let rev = firmware(&s, true);
    let begin = s.trace().len();
    let run = |plan: &Removal| {
        let mut c = Controller::new(Faulty::new(s.mmio(), plan), CFG).unwrap();
        let r = c.adopt(&s, rev);
        assert_eq!(
            c.state(),
            if r.is_ok() {
                State::Streaming
            } else {
                State::Attached
            }
        );
        r
    };
    let plan = Removal::after(u64::MAX);
    run(&plan).unwrap();
    assert_eq!(audit::fences(&s.records(), DSI).count(), 0);
    assert_eq!(audit::sync(&s.records(), DSI).count(), 0);
    println!("{} takeover reads", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(run(&Removal::after(k)), Err(Error::Gone), "k={k}");
    }
    readonly(&s, begin);
}

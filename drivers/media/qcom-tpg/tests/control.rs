//! Routed frame generation, mux ownership and failed commits.
use csi2::{Lanes, Phy, Raw};
use hw::Window;
use qcom_tpg::{Config, Pattern, Slot};
use qcom_tpg_model::{ModelConfig, TOP_BASE, TpgModel};
use sim::DMA_BASE;
const SLOT: Slot = Slot {
    width: 8,
    height: 2,
    raw: Raw::Bits10,
    pattern: Pattern::Incrementing,
};
fn cfg() -> Config {
    Config::new(1, Lanes::new(Phy::Cphy, &[2, 0, 1]).unwrap(), 2, SLOT)
}
fn world() -> Sim<TpgModel> {
    Sim::new(
        TpgModel::new(ModelConfig {
            mux: 0x10,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}

use csi2::Bayer;
use hw::{Bound, Mmio, time::us};
use qcom_tpg::{Bars, Controller, Error, Fault, Invalid, State, Unsupported, Wait, regs};
use qcom_tpg_model::Fault as Injection;
use sim::Sim;

#[test]
fn four_data_types_share_the_channel_and_do_not_alias() {
    let s = world();
    let mut cfg = cfg();
    cfg.bayer = Bayer::Bggr;
    cfg.bars = Bars::Split;
    cfg.slots[1] = Some(Slot {
        raw: Raw::Bits6,
        width: 4,
        pattern: Pattern::Ones,
        ..SLOT
    });
    cfg.slots[2] = Some(Slot {
        raw: Raw::Bits8,
        height: 1,
        pattern: Pattern::User(0x5a),
        ..SLOT
    });
    cfg.slots[3] = Some(Slot {
        raw: Raw::Bits16,
        width: 6,
        height: 7,
        pattern: Pattern::Bars,
    });
    let top = Window::new(s.mmio(), TOP_BASE);
    let mut c = Controller::new(s.mmio(), &top, cfg).unwrap();
    assert_eq!(s.records().len(), 0);
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.version(), Some(regs::V101));
    assert_eq!(c.state(), State::Running);
    s.with_device(|m, _| {
        assert_eq!(m.mux(), 0x12);
        assert_eq!(m.word(regs::VC_CFG0), 0x202);
        assert_eq!(m.word(regs::VC_CFG1), 0x0025_81f4);
        assert_eq!(m.word(regs::VBI_CFG), 0xafff);
        assert_eq!(m.word(regs::COLOR_BAR_CFG), 32);
        assert_eq!(m.word(regs::COMMON_GEN_CFG), 2);
        assert_eq!(m.word(regs::GEOMETRY.at(3, 4)), 0x60007);
        assert_eq!(m.word(regs::DT.at(1, 4)), 0x28);
        assert_eq!(m.word(regs::PAYLOAD.at(2, 4)), 0x105a5);
        assert_eq!(m.source(0, 0), None);
        assert_eq!(m.source(1, 4), None);
        for (n, slot) in cfg.slots.iter().copied().enumerate() {
            let expected = slot.unwrap();
            let src = m.source(1, n).unwrap();
            assert_eq!((src.width, src.height), (expected.width, expected.height));
            assert_eq!((src.phy, src.lanes), (Phy::Cphy, 3));
            assert_eq!((src.packet.vc(), src.packet.dt()), (2, expected.raw.dt()));
            assert_eq!(src.phase, Bayer::Bggr);
            let mut out = vec![0; src.bytes()];
            assert!(src.generate(&mut out));
            if n == 1 {
                assert_eq!(out, [0xff; 6]);
            }
            if n == 2 {
                assert_eq!(out, [0x5a; 8]);
            }
            assert!(!src.generate(&mut out[1..]));
        }
    });
    assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
    top.write(regs::MUX, 0x32);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(top.read(regs::MUX), 0x30);
    assert_eq!(s.with_device(|m, _| m.source(1, 0)), None);
    top.write(regs::MUX, 0x32);
    s.run(c.start(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(top.read(regs::MUX), 0x32);
}

#[test]
fn generator_to_decoder_roundtrip() {
    use qcom_csid::{Config as Rx, Controller as Decoder, Output, Path, Route};
    use qcom_csid_model::{CsidModel, ModelConfig as RxModel};
    let s = world();
    let mut c = Controller::new(s.mmio(), Window::new(s.mmio(), TOP_BASE), cfg()).unwrap();
    let rx = Sim::new(CsidModel::new(RxModel::default()), DMA_BASE);
    let packet = csi2::PacketId::new(2, Raw::Bits10.dt()).unwrap();
    let config = Rx::new(1, cfg().lanes).route(Path::Rdi2, Route::new(packet, Output::Plain));
    let mut decoder = Decoder::new(rx.mmio(), config).unwrap();
    rx.run(decoder.start(&rx)).unwrap();
    s.run(c.start(&s)).unwrap();
    let src = s.with_device(|m, _| m.source(1, 0)).unwrap();
    let mut raw = vec![0; src.bytes()];
    assert!(src.generate(&mut raw));
    let layout = csi2::frame::Layout {
        id: src.packet,
        lanes: cfg().lanes,
        word_count: src.word_count,
        rows: src.height,
        markers: true,
    };
    let mut wire = vec![0; layout.encoded_bytes().unwrap()];
    layout.write(1, &raw, &mut wire).unwrap();
    let [None, None, None, Some(image)] = rx
        .with_device(|m, _| m.receive(1, layout.lanes, src.packet, &wire, [50, 250]))
        .unwrap()
    else {
        panic!("dropped generator output")
    };
    assert_eq!((image.width, image.height), (8, 2));
    assert_eq!(
        image.bytes,
        (0u16..16).flat_map(u16::to_le_bytes).collect::<Vec<_>>()
    );
    s.run(c.stop(&s)).unwrap();
    rx.run(decoder.stop(&rx)).unwrap();
}

#[test]
fn invalid_slots_and_fields_rejected_before_access() {
    let s = world();
    let mut config = cfg();
    config.slots[2] = Some(SLOT);
    assert_eq!(config.plan(), Err(Invalid::Slots.into()));
    config.slots[1] = Some(SLOT);
    assert_eq!(config.plan(), Err(Invalid::Slots.into()));
    config = cfg();
    config.slots[0] = Some(Slot {
        raw: Raw::Bits7,
        ..SLOT
    });
    assert_eq!(config.plan(), Err(Unsupported::Format(7).into()));
    config = cfg();
    config.timeouts.enable = Bound::new(us(10), us(0));
    assert_eq!(config.plan(), Err(Invalid::Interval.into()));
    config = cfg();
    config.seed = 0;
    assert!(Controller::new(s.mmio(), Window::new(s.mmio(), TOP_BASE), config).is_err());
    assert_eq!(s.records().len(), 0);
}

#[test]
fn version_busy_and_removal() {
    let s = world();
    let mut config = cfg();
    config.expected = Some(2);
    let top = Window::new(s.mmio(), TOP_BASE);
    let mut c = Controller::new(s.mmio(), &top, config).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(regs::V101).into())
    );
    s.mmio().write(regs::CTRL, 0x37);
    let mut c = Controller::new(s.mmio(), &top, cfg()).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Invalid::Busy.into()));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.mmio().read(regs::CTRL), 0x37);
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.start(&s)), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn failed_start_restores_mux_and_stuck_stop_can_be_retried() {
    let s = world();
    let top = Window::new(s.mmio(), TOP_BASE);
    let mut c = Controller::new(s.mmio(), &top, cfg()).unwrap();
    for (fault, e) in [
        (Injection::Mux, Fault::Mux(0x10)),
        (Injection::Lanes, Fault::Control(7)),
    ] {
        s.with_device(|m, _| m.inject(fault));
        assert_eq!(s.run(c.start(&s)), Err(e.into()));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(top.read(regs::MUX), 0x10);
        assert_eq!(s.mmio().read(regs::CTRL), 0);
        s.run(c.stop(&s)).unwrap();
    }
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Control));
    assert!(matches!(
        s.run(c.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Enable,
            ..
        })
    ));
    assert_eq!(top.read(regs::MUX), 0x12);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(top.read(regs::MUX), 0x10);
}

#[test]
fn cancelled_start_still_owns_mux() {
    let s = world();
    let top = Window::new(s.mmio(), TOP_BASE);
    let mut config = cfg();
    config.timeouts.enable = Bound::new(us(100), us(10));
    let mut c = Controller::new(s.mmio(), &top, config).unwrap();
    s.with_device(|m, _| m.inject(Injection::Control));
    assert!(s.run_within(us(1), c.start(&s)).is_none());
    assert_eq!(c.state(), State::Configured);
    assert_eq!(top.read(regs::MUX), 0x12);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(top.read(regs::MUX), 0x10);
}

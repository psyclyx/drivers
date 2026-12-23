//! Share one digital microphone clock across the voice and TX macros.
use bolero::{
    Bank, Capture, Config, Controller, Corner, Decimator, Divider, Input, Mode, Root, Timeouts,
    regs as r,
};
use bolero_model::{Model, ModelConfig, Supply, windows};
use hw::time::ms;
use lpass_clock::{Clocks, Manager, Mask};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let mut manager = Manager::<1>::new();
    let mut supply = Supply::new(&s, lpass_clock_model::ModelConfig::default());
    let mut slot = manager.port(&mut supply, 0).unwrap();
    let cfg = Config {
        hardware: Mask::AUDIO | Mask::MACRO,
        npl: Mask::TX_NPL | Mask::VA_NPL,
        rx_root: Root::Transmit,
        va_root: Root::Dedicated,
        capture_bus: Bank::Va,
        reset_links: true,
        frame_sync: true,
        tx_dmic: Divider::Div3,
        va_dmic: Divider::Div16,
        bcl: None,
        timeouts: Timeouts::LINUX,
    };
    let mut codec = Controller::new(windows(s.mmio()), cfg).unwrap();
    let id = s.run(codec.start(&mut slot, &s)).unwrap();
    let voice = Capture {
        path: Decimator {
            bank: Bank::Va,
            index: 0,
        },
        input: Input::Dmic(0),
        rate: 16_000,
        gain: 4,
        mode: Mode::LowPower,
        corner: Corner::Hz75,
        hold: false,
        bcs: None,
    };
    let stream = Capture {
        path: Decimator {
            bank: Bank::Tx,
            index: 1,
        },
        input: Input::Dmic(1),
        rate: 48_000,
        ..voice
    };
    let value = || s.with_device(|m, _| m.value(r::VA_TOP_CSR_DMIC0_CTL));
    s.run(codec.record(&mut slot, &s, voice)).unwrap();
    assert_eq!(value(), 11);
    assert!(slot.requested().contains(Mask::VA));
    println!("{:?} voice {:?}", id.version, slot.requested());
    s.run(codec.record(&mut slot, &s, stream)).unwrap();
    assert_eq!(value(), 3);
    assert!(slot.requested().contains(Mask::TX));
    println!("Simultaneous capture {:?}", slot.requested());
    s.advance(ms(310));
    let work = codec.advance(&s).unwrap();
    s.advance_to(work.deadline.unwrap());
    assert!(codec.advance(&s).unwrap().settled());
    s.run(codec.stop_recording(&mut slot, &s, stream.path))
        .unwrap();
    assert_eq!(value(), 11);
    s.run(codec.stop_recording(&mut slot, &s, voice.path))
        .unwrap();
    s.run(codec.stop(&mut slot, &s)).unwrap();
    assert!(slot.requested().is_empty());
}

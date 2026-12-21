//! A PD PHY and the SMB5 CC / charger pages sharing one peripheral bus.
use charger::{
    Mode, Point, Source,
    pd::{Arbitration, Interrupt, Lines, Phy as _, Port, Pps, State, Tx},
};
use charger_model::{Partner, config};
use hw::{Kind, time::s};
use qcom_pdphy::{Controller, Error, Fault, Filter, policy::Link, regs::RX_SIZE};
use qcom_pdphy_model::{CONFIG, PAGE, Phy, SINK, packet};
use qcom_smb5::{Controller as Charger, policy::Port as Cc, regs::*};
use qcom_smb5_model::{BANK, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
use usb_pd::{Completion, Reset};

fn phy(b: &mut TargetBus) -> &mut Phy {
    b.target::<Phy>(PAGE).unwrap()
}
fn cc(b: &mut TargetBus) -> &mut [u8; 256] {
    &mut b.target::<Page>(BANK.typec).unwrap().regs
}
fn usb(b: &mut TargetBus) -> &mut [u8; 256] {
    &mut b.target::<Page>(BANK.usb).unwrap().regs
}
fn setup(peer: bool) -> (Sim<FlatRegs>, TargetBus, Controller, Charger) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Phy::default();
    if peer {
        let mut p = Partner::default();
        p.advertise();
        d.partner = Some(p);
    }
    let mut b = qcom_smb5_model::bus().with(PAGE, d);
    cc(&mut b)[TYPE_C_MISC as usize] = 9;
    cc(&mut b)[TYPE_C_SNK as usize] = 2;
    let mut c = Charger::new(qcom_smb5_model::CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    let mut ctrl = Controller::new(CONFIG);
    h.run(ctrl.start(&mut b, &h, SINK, Filter::PORT)).unwrap();
    (h, b, ctrl, c)
}
#[test]
fn contract_handoff_current_limit_and_release() {
    let (h, mut b, mut c, mut main) = setup(true);
    let mut lines = Cc::new(&mut main, 1749, true).unwrap();
    let mut link = Link {
        controller: &mut c,
        lines: &mut lines,
        cable: false,
        take: |b: &mut TargetBus| Ok(phy(b).take_irq()),
    };
    let mut p = Port::new(config()).unwrap();
    h.run(p.worker(&mut link, &mut b, &h).attach(false, false, false))
        .unwrap();
    assert_eq!(usb(&mut b)[ADAPTER_ALLOW as usize], 1);
    assert_eq!(usb(&mut b)[USB_LIMIT as usize], 2);
    let mut worker = p.worker(&mut link, &mut b, &h);
    h.run(worker.discover(false)).unwrap();
    let fixed = worker.port().best_fixed(0).unwrap();
    let agreed = h.run(worker.request(fixed)).unwrap();
    assert_eq!(usb(&mut b)[ADAPTER_ALLOW as usize], 2);
    assert_eq!(usb(&mut b)[USB_LIMIT as usize], 34);
    h.run(link.lines.budget(&mut b, &h, agreed, 750)).unwrap();
    assert_eq!(usb(&mut b)[USB_LIMIT as usize], 15);
    h.run(link.lines.budget(&mut b, &h, agreed, 1749)).unwrap();
    assert_eq!(usb(&mut b)[USB_LIMIT as usize], 34);
    let mut source = Pps::new(&mut p, &mut link, 3, fixed).unwrap();
    let point = Point {
        uv: 8_860_000,
        ua: 1_500_000,
    };
    assert_eq!(
        h.run(source.set(&mut b, &h, Mode::Programmable(point))),
        Ok(point)
    );
    assert_eq!(usb(&mut b)[ADAPTER_ALLOW as usize], 8);
    assert_eq!(usb(&mut b)[AICL_CONT as usize], 10);
    assert_eq!(usb(&mut b)[USB_LIMIT as usize], 30);
    assert_eq!(usb(&mut b)[CMD_IL as usize] & 1, 0);
    b.log.clear();
    h.advance(s(9));
    assert_eq!(h.run(source.check(&mut b, &h)), Ok(point));
    assert_eq!(phy(&mut b).tx.len(), 3);
    assert!(
        !b.log
            .iter()
            .any(|(page, _, write, _)| *page == BANK.usb && *write)
    );
    h.run(p.worker(&mut link, &mut b, &h).reset(Reset::Hard))
        .unwrap();
    assert_eq!(p.state(), State::Reset);
    assert_eq!(usb(&mut b)[CMD_IL as usize] & 1, 1);
    assert_eq!(usb(&mut b)[ADAPTER_ALLOW as usize], 0);
    assert!(h.run(lines.budget(&mut b, &h, agreed, 100)).is_err());
    h.run(lines.release(&mut b, &h)).unwrap();
    assert_eq!(usb(&mut b)[CMD_IL as usize] & 1, 1);
    assert_eq!(usb(&mut b)[ADAPTER_ALLOW as usize], 0);
    assert_eq!(usb(&mut b)[USB_OPTIONS_1 as usize] & 0x6c, 8);
}
#[test]
fn pending_and_corrupt_packets_and_latched_events() {
    let (h, mut b, mut c, mut main) = setup(false);
    let mut lines = Cc::new(&mut main, 0, false).unwrap();
    let mut link = Link {
        controller: &mut c,
        lines: &mut lines,
        cable: false,
        take: |b: &mut TargetBus| Ok(phy(b).take_irq()),
    };
    phy(&mut b).race = Some(packet());
    let r = h
        .run(link.transmit(&mut b, &h, Tx::Message(packet())))
        .unwrap();
    assert_eq!(r.tx, Some(Completion::Discarded));
    assert_eq!(r.rx, Some(packet()));
    assert_eq!(phy(&mut b).tx.len(), 0);
    assert!(phy(&mut b).receive(packet()));
    phy(&mut b).regs[RX_SIZE as usize] = 0xff;
    let r = h.run(link.poll(&mut b, &h)).unwrap();
    assert_eq!(r.interrupt, Some(Interrupt::Loss));
    assert_eq!(r.rx, None);
    assert!(phy(&mut b).receive(packet()));
    assert!(!phy(&mut b).receive(packet()));
    assert_eq!(
        h.run(link.poll(&mut b, &h)).unwrap().interrupt,
        Some(Interrupt::Loss)
    );
    phy(&mut b).reset();
    assert_eq!(
        h.run(link.poll(&mut b, &h)).unwrap().interrupt,
        Some(Interrupt::Hard)
    );
    h.run(link.configure(&mut b, &h, SINK)).unwrap();
    assert!(phy(&mut b).receive(packet()));
    assert_eq!(h.run(link.poll(&mut b, &h)).unwrap().rx, Some(packet()));
}
#[test]
fn sink_tx_ok_and_source_cc_override() {
    let (h, mut b, mut c, mut main) = setup(false);
    assert!(Cc::new(&mut main, 2501, true).is_err());
    let mut lines = Cc::new(&mut main, 0, false).unwrap();
    let mut link = Link {
        controller: &mut c,
        lines: &mut lines,
        cable: false,
        take: |_: &mut TargetBus| Err(Kind::Gone),
    };
    cc(&mut b)[TYPE_C_SNK as usize] = 4;
    assert_eq!(
        h.run(link.arbitrate(&mut b, &h, Arbitration::Sink)),
        Ok(false)
    );
    cc(&mut b)[TYPE_C_MISC as usize] |= 0x80;
    assert_eq!(
        h.run(link.arbitrate(&mut b, &h, Arbitration::Sink)),
        Err(Error::Device(Fault::Lines(Kind::Device)))
    );
    cc(&mut b)[TYPE_C_MISC as usize] = 0x49;
    cc(&mut b)[TYPE_C_SRC as usize] = 8;
    cc(&mut b)[CURRSRC as usize] = 0x40;
    assert_eq!(
        h.run(link.arbitrate(&mut b, &h, Arbitration::Block)),
        Ok(true)
    );
    assert_eq!(cc(&mut b)[CURRSRC as usize], 0x41);
    assert_eq!(
        h.run(link.arbitrate(&mut b, &h, Arbitration::Release)),
        Ok(true)
    );
    assert_eq!(cc(&mut b)[CURRSRC as usize], 0x42);
    assert_eq!(h.run(link.poll(&mut b, &h)), Err(Error::Gone));
}
#[test]
fn fast_swap_preempts_transmission() {
    let (h, mut b, mut c, mut main) = setup(false);
    let mut lines = Cc::new(&mut main, 0, false).unwrap();
    phy(&mut b).outcome = None;
    usb(&mut b)[CMD_IL as usize] = 0;
    let mut link = Link {
        controller: &mut c,
        lines: &mut lines,
        cable: false,
        take: |_: &mut TargetBus| Ok(qcom_pdphy::Irq(0x80)),
    };
    let r = h
        .run(link.transmit(&mut b, &h, Tx::Message(packet())))
        .unwrap();
    assert_eq!(r.interrupt, Some(Interrupt::Fast));
    assert_eq!(usb(&mut b)[CMD_IL as usize] & 1, 1);
    assert_eq!(r.tx, None);
}

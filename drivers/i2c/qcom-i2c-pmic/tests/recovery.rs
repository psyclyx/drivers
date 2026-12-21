//! Every I²C completion can be the last one observed by a caller.
use hw::time::ms;
use i2c_model::{PauseAfter, SimI2c};
use qcom_i2c_pmic::{Controller, Fault, Interrupts, IrqConfig, State, Trigger, regs};
use qcom_i2c_pmic_model::{CONFIG, DOMAIN, Fault as Input, LINE, Pmic, bus};
use spmi::Peripheral;
type Hal = sim::Sim<sim::FlatRegs>;
type Bridge = Controller<SimI2c, 1>;
fn snapshot(b: &mut Bridge, h: &Hal, page: u8) -> ([u8; 3], u8) {
    let p = Peripheral::new(0, page).unwrap();
    let mut r = [0; 5];
    h.run(p.read(b, h, regs::SET_TYPE, &mut r)).unwrap();
    ([r[0], r[1], r[2]], r[4])
}
fn training() -> Interrupts<2> {
    Interrupts::new(IrqConfig {
        toggle_stat: true,
        ..DOMAIN
    })
    .unwrap()
}
fn assert_idle(b: &mut Bridge, h: &Hal) {
    let p = Peripheral::new(0, DOMAIN.pages[0]).unwrap();
    for reg in [regs::INT_TEST, regs::INT_TEST_VAL, regs::EN_SET] {
        assert_eq!(h.run(p.byte(b, h, reg)), Ok(0));
    }
}

#[test]
fn stat_mask_is_verified_before_and_after_training() {
    for reg in [regs::EN_SET, regs::EN_CLR] {
        let h = Hal::new(sim::FlatRegs::new(0), sim::DMA_BASE);
        let mut b = Bridge::new(SimI2c::new(bus()), CONFIG).unwrap();
        let mut irq = training();
        let page = DOMAIN.pages[0];
        let before = h.now();
        let chip = b
            .bus_mut()
            .bus
            .target_mut::<Pmic>(CONFIG.addresses[0])
            .unwrap();
        chip.inject(Input::Ignore(u16::from_be_bytes([page, reg])));
        assert_eq!(h.run(irq.start(&mut b, &h)), Err(Fault::IrqConfig.into()));
        assert_eq!(irq.state(), State::Updating);
        assert_eq!(
            h.now().since(before),
            ms(if reg == regs::EN_SET { 0 } else { 50 })
        );
        h.run(irq.restore(&mut b, &h)).unwrap();
        assert_idle(&mut b, &h);
    }
}
#[derive(Debug, Copy, Clone)]
enum Op {
    Train,
    Configure,
    Mask,
    Suspend,
    Resume,
    Restore,
    Stop,
}

#[test]
fn lost_replies_do_not_commit_partial_configuration() {
    use Op::*;
    let mut total = 0;
    for op in [Train, Configure, Mask, Suspend, Resume, Restore, Stop] {
        for nth in 1.. {
            assert!(nth < 64);
            let h = Hal::new(sim::FlatRegs::new(0), sim::DMA_BASE);
            let mut b = Bridge::new(SimI2c::new(bus()), CONFIG).unwrap();
            let mut irq = training();
            let p = Peripheral::new(0, LINE.page).unwrap();
            h.run(p.write(&mut b, &h, regs::EN_SET, &[0x40])).unwrap();
            if !matches!(op, Train) {
                h.run(irq.start(&mut b, &h)).unwrap();
                h.run(irq.configure(&mut b, &h, LINE, Trigger::Rising, true))
                    .unwrap();
                if matches!(op, Resume) {
                    h.run(irq.suspend(&mut b, &h)).unwrap();
                }
            }
            let done = {
                let mut slow = Controller::new(PauseAfter::new(b.bus_mut(), nth), CONFIG).unwrap();
                h.run_within(ms(60), async {
                    match op {
                        Train => irq.start(&mut slow, &h).await,
                        Configure => {
                            irq.configure(&mut slow, &h, LINE, Trigger::Low, false)
                                .await
                        }
                        Mask => irq.mask(&mut slow, &h, LINE, true).await,
                        Suspend => irq.suspend(&mut slow, &h).await,
                        Resume => irq.resume(&mut slow, &h).await,
                        Restore => irq.restore(&mut slow, &h).await,
                        Stop => irq.stop(&mut slow, &h).await,
                    }
                })
            };
            if let Some(result) = done {
                result.unwrap();
                assert!(nth > 1);
                total += nth - 1;
                break;
            }
            if irq.state() == State::New {
                // Only reading the handoff settings. No writes to undo.
                h.run(irq.start(&mut b, &h)).unwrap();
            } else {
                assert_eq!(irq.state(), State::Updating);
                h.run(irq.restore(&mut b, &h)).unwrap();
            }
            assert_idle(&mut b, &h);
            let live = if matches!(op, Train) {
                ([0; 3], 0x40)
            } else {
                ([4, 4, 0], 0x44)
            };
            assert_eq!(snapshot(&mut b, &h, LINE.page), live, "{op:?} after {nth}");
            h.run(irq.suspend(&mut b, &h)).unwrap();
            assert_eq!(snapshot(&mut b, &h, LINE.page), (live.0, live.1 & 4));
            h.run(irq.stop(&mut b, &h)).unwrap();
            assert_eq!(snapshot(&mut b, &h, LINE.page), ([0; 3], 0x40));
        }
    }
    println!("{total} lost replies");
}

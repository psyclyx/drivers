//! Non-consuming suspend diagnostics across independent controller models.
use exynos_pinctrl::{
    Controller, Group,
    suspend::{Image, Retention},
};
use exynos_pinctrl_model::PinModel;
use exynos_pmu::{WakeMask, WakeStatus, regs};
use exynos_pmu_model::{CONFIG, Firmware, PmuModel};
use gpio::Trigger;
use gs_mailbox::{Config, Mailbox};
use gs_mailbox_model::Model;
use sim::{DMA_BASE, Sim};

#[test]
fn status_before_interrupt_dispatch() {
    let power = Sim::new(PmuModel::default(), DMA_BASE);
    let mut pm = exynos_pmu::Controller::new(power.mmio(), Firmware(&power), CONFIG);
    let mut mask = WakeMask::MASKED;
    let group = Group::Alive;
    let gpio = Sim::new(PinModel::new(group), DMA_BASE);
    let mut pins = Controller::new(gpio.mmio(), group);
    let p = group.named("gpa7", 5).unwrap();
    let q = group.named("gpa7", 6).unwrap();
    for pin in [p, q] {
        pins.interrupt(pin, Trigger::Rising, Some(5)).unwrap();
        mask.enable(pin.wake().unwrap(), true).unwrap();
    }
    let aoc = Sim::new(Model::new(Config::AOC), DMA_BASE);
    let mut mailbox = Mailbox::new(aoc.mmio(), Config::AOC).unwrap();
    mailbox.enable(7).unwrap();
    let old = mailbox.suspend(4).unwrap();
    let mut storage = [Image::default(); 12];
    {
        let mut sleep = Retention::new(&mut pins, &mut storage).unwrap();
        sleep.suspend(&gpio).unwrap();
        pm.prepare(mask).unwrap();
        assert_eq!(pm.wake_mask(), Ok(mask));
        // The monitor masks EINT31 after handoff.
        power.with_device(|d, _| d.set(regs::EINT_WAKEUP_MASK, u32::MAX));
        gpio.with_device(|d, _| {
            d.input(p, true);
            d.input(q, true);
        });
        aoc.with_device(|d, _| {
            d.data[0] = u32::MAX;
            d.raise(4);
        });
        power.with_device(|d, _| d.wake([1 << 4, 1 << 5]));
        let cause = pm.wake_status().unwrap();
        assert!(cause.external() && cause.aoca3());
        assert!(!cause.rtc() && !cause.aocf1());
        assert_eq!(cause.system(), [0, 1 << 5]);
        assert_eq!(sleep.pending(pm.wake_mask().unwrap().0), Ok([0, 1, 0]));
        assert_eq!(mailbox.shared_word(&aoc, 0), Ok(u32::MAX));
        sleep.resume(&gpio).unwrap();
    }
    mailbox.enable(old).unwrap();
    assert!(gpio.irq_asserted() && aoc.irq_asserted());
    assert!(pins.take_irq(p).unwrap());
    assert!(pins.take_irq(q).unwrap());
    assert_eq!(mailbox.take(&aoc, 4).unwrap().unwrap().data()[0], u32::MAX);
    assert!(!gpio.irq_asserted() && !aoc.irq_asserted());
}

#[test]
fn distinct_aoc_sources() {
    let cause = WakeStatus([0xb1, (1 << 6) | (1 << 18)]);
    assert!(cause.rtc() && cause.external() && cause.aocf1());
    assert!(!cause.aoca3());
    assert_eq!(cause.system(), [0x81, 1 << 6]);
}

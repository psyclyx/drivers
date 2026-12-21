//! Closed-loop LDO programming, lost replies and delayed timers.
use core::pin::pin;
use hw::{Bound, Diag, Instant, Sleep, error::Kind, exec::step, time::ms};
use qpnp::{Error, Fault, Invalid, Timeouts, Vibrator};
use qpnp_model::{Fault as Event, MOTOR, Page, bus};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::{Data, Peripheral, Spmi};
use spmi_model::{Injection, PauseAfter, TargetBus};

fn setup() -> (Sim<FlatRegs>, TargetBus, Vibrator) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    page(&mut b).set(0x46, 0x15);
    (h, b, Vibrator::new(MOTOR, 3_000_000, Timeouts::LINUX))
}
fn page(b: &mut TargetBus) -> &mut Page {
    b.target::<Page>(MOTOR).unwrap()
}

#[test]
fn lost_setpoint_and_enable() {
    for offset in [0x40, 0x46] {
        let (h, mut b, mut v) = setup();
        h.run(v.start(&mut b, &h, 3_000_000, 50)).unwrap();
        h.run(v.stop(&mut b, &h)).unwrap();
        page(&mut b).inject(Event::Register(Injection::Ignore(offset)));
        let mut b = Slow {
            bus: b,
            delay_at: 0xff,
            enables: 0,
        };
        assert_eq!(
            h.run(v.start(&mut b, &h, 1_504_000, 50)),
            Err(Error::Device(Fault::Motor(offset)))
        );
        assert_eq!(b.enables, usize::from(offset == 0x46));
        assert_eq!(page(&mut b.bus).reg(0x46), 0x15);
        assert_eq!(v.deadline(), None);
        // A lost voltage write fails before we try to set EN_CTL.
        if offset == 0x40 {
            assert_eq!(page(&mut b.bus).reg(0x41), 3000u16.to_le_bytes()[1]);
        }
    }
}

#[test]
fn old_timer_and_lost_disable() {
    let (h, mut b, mut v) = setup();
    let first = h.run(v.start(&mut b, &h, 2_400_000, 50)).unwrap();
    let last = h.run(v.start(&mut b, &h, 2_600_000, 250)).unwrap();
    page(&mut b).inject(Event::Register(Injection::Ignore(0x46)));
    h.advance_to(first);
    assert_eq!(h.run(v.service(&mut b, &h)), Ok(false));
    assert_eq!(page(&mut b).reg(0x46), 0x95);
    h.advance_to(last);
    assert_eq!(
        h.run(v.service(&mut b, &h)),
        Err(Error::Device(Fault::Motor(0x46)))
    );
    assert_eq!(v.deadline(), Some(last));
    assert_eq!(page(&mut b).reg(0x46), 0x95);
    assert_eq!(h.run(v.service(&mut b, &h)), Ok(true));
    assert_eq!(page(&mut b).reg(0x46), 0x15);
    assert_eq!(v.deadline(), None);
    assert_eq!(h.run(v.service(&mut b, &h)), Ok(false));
}

#[test]
fn interrupted_start_retrigger_and_stop() {
    for (active, stop, count) in [(false, false, 6), (true, false, 4), (true, true, 3)] {
        for n in 1..=count {
            let (h, mut b, mut v) = setup();
            if active {
                h.run(v.start(&mut b, &h, 2_400_000, 50)).unwrap();
            }
            let mut b = PauseAfter::new(b, n);
            if stop {
                assert!(step(pin!(v.stop(&mut b, &h))).is_pending());
            } else {
                assert!(step(pin!(v.start(&mut b, &h, 1_600_000, 250))).is_pending());
            }
            // A delayed reply may conceal a live LDO. Always recover by
            // the earlier deadline, even on a retrigger.
            let due = Instant::ZERO + ms(if active { 50 } else { 250 });
            assert_eq!(v.deadline(), Some(due));
            let mut b = b.into_inner();
            h.advance_to(due);
            assert_eq!(h.run(v.service(&mut b, &h)), Ok(true));
            assert_eq!(page(&mut b).reg(0x46), 0x15);
            assert_eq!(v.deadline(), None);
        }
    }
}

struct Slow {
    bus: TargetBus,
    delay_at: u8,
    enables: usize,
}
impl Spmi for Slow {
    type Error = Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Peripheral,
        offset: u8,
        data: Data<'_>,
    ) -> Result<(), Kind> {
        if offset == 0x46 && matches!(data, Data::Write(d) if d[0] & 128 != 0) {
            self.enables += 1;
        }
        self.bus.transfer(h, p, offset, data).await?;
        if offset == self.delay_at {
            h.sleep(ms(50)).await;
        }
        Ok(())
    }
}

#[test]
fn expired_during_bus_transfer() {
    for delay_at in [0x40, 0x46, 8] {
        let (h, b, mut v) = setup();
        let mut b = Slow {
            bus: b,
            delay_at,
            enables: 0,
        };
        assert_eq!(
            h.run(v.start(&mut b, &h, 1_800_000, 50)),
            Err(Error::Device(Fault::Expired))
        );
        assert_eq!(b.enables, usize::from(delay_at == 8));
        assert_eq!(page(&mut b.bus).reg(0x46), 0x15);
        assert_eq!(v.deadline(), None);
    }
}

#[test]
fn timing_failure_before_io() {
    let (h, b, mut v) = setup();
    let mut b = PauseAfter::new(b, 1);
    let mut bad = Vibrator::new(
        MOTOR,
        3_000_000,
        Timeouts {
            vreg: Bound::new(ms(1), ms(0)),
        },
    );
    let expected = core::task::Poll::Ready(Err(Error::Invalid(Invalid::Drive)));
    assert_eq!(step(pin!(bad.start(&mut b, &h, 2_000_000, 50))), expected);
    h.advance_to(Instant::from_nanos(u64::MAX - 1));
    assert_eq!(step(pin!(v.start(&mut b, &h, 2_000_000, 50))), expected);
    assert_eq!(v.deadline(), None);
}

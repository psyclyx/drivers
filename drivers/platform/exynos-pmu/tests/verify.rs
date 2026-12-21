//! Failed PMU acknowledgements before and after the register changes.
use cpuidle::exynos::{Route, Wake};
use exynos_pmu::{Call, Controller, Fault, Gate, Invalid, Monitor, WakeMask, regs};
use exynos_pmu_model::{CONFIG, Firmware, PmuModel};
use hw::Kind;
use sim::{DMA_BASE, Sim};
use smccc::Registers;

struct Intercept<'a> {
    peer: Firmware<'a>,
    offset: usize,
    skip: usize,
    drop_reply: bool,
}
impl Monitor for Intercept<'_> {
    type Error = Kind;
    fn invoke(&mut self, frame: Registers) -> Result<Registers, Kind> {
        let offset = Call::decode(frame).unwrap().args()[1] as usize & 0x3fff;
        if self.offset == offset {
            if self.skip == 0 {
                self.offset = usize::MAX;
                if self.drop_reply {
                    self.peer.invoke(frame)?;
                    return Err(Kind::Timeout);
                }
                return Ok([0; 8]);
            }
            self.skip -= 1;
        }
        self.peer.invoke(frame)
    }
}
#[test]
fn unconfirmed_first_and_last_writes_never_transfer_ownership() {
    for gate in [
        Gate::Nfc,
        Gate::Display,
        Gate::Camera,
        Gate::Usb2,
        Gate::Usb3,
        Gate::Pcie0,
        Gate::Pcie1,
        Gate::Ufs,
    ] {
        for skip in [0, 1] {
            for drop_reply in [false, true] {
                for retry in [false, true] {
                    let s = Sim::new(PmuModel::default(), DMA_BASE);
                    let r = gate.field().0;
                    s.with_device(|d, _| d.set(r, 0x40));
                    let conduit = Intercept {
                        peer: Firmware(&s),
                        offset: r.offset,
                        skip,
                        drop_reply,
                    };
                    let mut c = Controller::new(s.mmio(), conduit, CONFIG);
                    let error = if drop_reply {
                        Fault::Transport(Kind::Timeout)
                    } else {
                        Fault::Readback(r.offset)
                    };
                    if skip == 0 {
                        assert_eq!(c.acquire(gate), Err(error.into()));
                        assert_eq!(c.enabled(gate), Ok(drop_reply));
                        assert_eq!(c.release(gate), Err(Invalid::Vote.into()));
                    } else {
                        c.acquire(gate).unwrap();
                        assert_eq!(c.release(gate), Err(error.into()));
                        assert_eq!(c.enabled(gate), Ok(!drop_reply));
                    }
                    assert!(c.gate_pending(gate));
                    if !retry {
                        c.recover_gate(gate).unwrap();
                        assert_eq!(c.enabled(gate), Ok(skip == 1));
                    }
                    c.acquire(gate).unwrap();
                    assert!(!c.gate_pending(gate));
                    assert_eq!(c.enabled(gate), Ok(true));
                    c.release(gate).unwrap();
                    if skip == 1 {
                        assert_eq!(c.enabled(gate), Ok(true));
                        c.release(gate).unwrap();
                    }
                    assert_eq!(s.with_device(|d, _| d.reg(r)), 0x40);
                }
            }
        }
    }
}

#[test]
fn both_wake_orders_check_all_five_words_and_allow_retry() {
    let cfg = exynos_pmu::Config {
        enables: [0x1d0bf, 0x1f0],
        ..CONFIG
    };
    let requested = WakeMask([!1, !(1 << 25), !(1 << 31)]);
    for reg in [
        regs::EINT_WAKEUP_MASK,
        regs::EINT_WAKEUP_MASK.at(1, 4),
        regs::EINT_WAKEUP_MASK.at(2, 4),
        regs::WAKEUP_INT_EN,
        regs::WAKEUP_INT_EN.at(1, 32),
    ] {
        for route in [Route::Suspend, Route::Sicd([0x123, 0x148])] {
            let s = Sim::new(PmuModel::default(), DMA_BASE);
            // A reset-default all-masked word must not hide a lost
            // enable on the last line in any mask word.
            if reg.offset >= regs::EINT_WAKEUP_MASK.offset {
                s.with_device(|d, _| d.set(reg, u32::MAX));
            }
            let monitor = Intercept {
                peer: Firmware(&s),
                offset: reg.offset,
                skip: 0,
                drop_reply: false,
            };
            let mut c = Controller::new(s.mmio(), monitor, cfg);
            assert_eq!(
                c.arm(requested, route),
                Err(Fault::Readback(reg.offset).into())
            );
            c.arm(requested, route).unwrap();
            assert_eq!(c.wake_mask(), Ok(requested));
            s.with_device(|d, _| d.wake([u32::MAX; 2]));
            let expected = match route {
                Route::Suspend => cfg.enables,
                Route::Sicd(bits) => bits,
            };
            assert_eq!(c.wake_reason().unwrap().0, expected);
        }
    }
}

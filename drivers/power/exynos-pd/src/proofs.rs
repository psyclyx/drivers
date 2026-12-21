use crate::{Cpu, Domain, wire::tzpc};
#[kani::proof]
#[kani::unwind(11)]
fn slots() {
    let core: u8 = kani::any();
    let slot: u8 = kani::any();
    let Some(cpu) = Cpu::new(core, slot) else {
        assert!(slot > 8 || core > 8);
        return;
    };
    assert!(cpu.valid());
    assert_eq!(cpu.inform.offset, 0x860 + slot as usize * 4);
    assert!(cpu.status.offset >= 0x1004 && cpu.status.offset <= 0x1604);
    assert_eq!(cpu.status.offset % 128, 4);
}
#[kani::proof]
fn domain_id() {
    let id: u32 = kani::any();
    if let Some(d) = Domain::from_cal_id(id) {
        assert_eq!(id, d.cal_id());
        assert_eq!(d.status().offset, d.config().offset + 4);
        assert_eq!(d.config().offset % 128, 0);
        assert!(d.status().offset < 0x3000);
    } else {
        assert!(id >> 16 != 0xb138 || id & 0xffff >= 26);
    }
}
#[kani::proof]
fn service() {
    let id: u32 = kani::any();
    let on: bool = kani::any();
    let frame = tzpc(id, on);
    assert_eq!(frame[0], 0x8200_0410);
    assert_eq!(frame[1], u64::from(on));
    assert_eq!(frame[2], u64::from(id));
    assert_eq!(frame[3], 2);
}

#[kani::proof]
fn selection() {
    use crate::{Mode, suspend::Modes};
    let normal: u8 = kani::any();
    let pcie_on: Option<u8> = kani::any();
    let connected: Option<bool> = kani::any();
    let modes = Modes { normal, pcie_on };
    let code = if connected.unwrap_or(false) {
        pcie_on.unwrap_or(normal)
    } else {
        normal
    };
    let result = modes.select(connected);
    assert_eq!(result.is_ok(), matches!(code, 0 | 3 | 8 | 14));
    if let Ok(m) = result {
        assert_eq!(m as u8, code);
        assert_eq!(m == Mode::Sicd, code == 0);
    }
}

/// Idle publication must still leave enough time for the *earliest*
/// voter, even when the publishing core has plenty of time left.
#[kani::proof]
#[kani::unwind(4)]
fn publish_idle() {
    use cpuidle::{Limits, Timing, Tracker, Vote};
    use hw::Instant;
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let elapsed: u64 = kani::any();
    let now = Instant::from_nanos(elapsed);
    let vote = |deadline| Vote {
        level: 1,
        limits: Limits {
            wake: Some(Instant::from_nanos(deadline)),
            ..Limits::ANY
        },
    };
    let mut votes = Tracker::<2>::new(3).unwrap();
    assert!(votes.enter(0, vote(a)));
    assert!(votes.enter(1, vote(b)));
    // Also check zero transition cost with an already due timer.
    let us = if kani::any() { 1 } else { 0 };
    let timing = Timing {
        entry_us: us,
        exit_us: us,
        minimum_us: 3 * us,
    };
    let budget = a.min(b).saturating_sub(elapsed);
    assert_eq!(
        crate::idle::timely(&votes, now, 3, timing),
        budget > 0 && budget >= 3000 * u64::from(us)
    );
    votes.exit(0).unwrap();
    assert!(!crate::idle::timely(&votes, now, 3, timing));
}

/// A protected write can succeed at the monitor without reaching
/// hardware. No such mismatch can publish an idle hint.
#[kani::proof]
#[kani::unwind(11)]
fn publish_idle_hint() {
    use crate::{Fault, Hint, regs::CPU_INFORM};
    use hw::{Kind, Reg};

    struct Pmu {
        hint: u32,
        ignore: bool,
    }
    impl syscon::Syscon for Pmu {
        type Error = Kind;
        fn write(&mut self, r: Reg<u32>, value: u32) -> Result<(), Kind> {
            assert_eq!(r, CPU_INFORM);
            if !self.ignore {
                self.hint = value;
            }
            Ok(())
        }
        fn read(&self, r: Reg<u32>) -> Result<u32, Kind> {
            if r == crate::regs::SYSTEM_CTRL {
                return Ok(0);
            }
            assert_eq!(r, CPU_INFORM);
            Ok(self.hint)
        }
        fn update(&mut self, _: Reg<u32>, _: u32, _: u32) -> Result<(), Kind> {
            unreachable!()
        }
    }

    let old: u32 = kani::any();
    let mut p = Pmu {
        hint: old,
        ignore: kani::any(),
    };
    let i: u8 = kani::any();
    let hint = [
        Hint::C1,
        Hint::C2,
        Hint::Cluster,
        Hint::Sicd,
        Hint::Sleep,
        Hint::SlcMonitor,
        Hint::Hsi1,
        Hint::Stop,
    ][usize::from(i & 7)];
    let cpu = Cpu::new(0, 0).unwrap();
    let result = cpu.set(&mut p, hint);
    if result.is_ok() {
        assert_eq!(cpu.hint(&p).unwrap(), hint);
        assert!(!p.ignore || old == hint as u32);
    } else {
        assert!(p.ignore && old != hint as u32);
        assert_eq!(result, Err(Fault::Readback(CPU_INFORM.offset).into()));
    }
}

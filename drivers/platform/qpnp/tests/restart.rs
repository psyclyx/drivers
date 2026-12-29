//! The restart reason: table, neighbours, faults, drops and removal.
use core::{future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use qpnp::{
    Error, Fault, Invalid, Unsupported,
    restart::{OFFSET, Reason, RestartReason},
};
use qpnp_model::{SDAM2, pmk8850};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{Injection, Page, PauseAfter, TargetBus};

const RECORD: RestartReason = RestartReason::new(SDAM2);
/// `reasons` in qcom-reboot-reason.c.
const TABLE: [(&str, u8); 20] = [
    ("recovery", 0x01),
    ("bootloader", 0x02),
    ("rtc", 0x03),
    ("dm-verity device corrupted", 0x04),
    ("dm-verity enforcing", 0x05),
    ("keys clear", 0x06),
    ("silence", 0x21),
    ("sau", 0x22),
    ("rf", 0x23),
    ("wlan", 0x24),
    ("mos", 0x25),
    ("ftm", 0x26),
    ("kernel", 0x27),
    ("modem", 0x28),
    ("android", 0x29),
    ("safe", 0x2a),
    ("sbllowmemtest", 0x2b),
    ("sblmemtest", 0x2c),
    ("usermemaging", 0x2d),
    ("other", 0x3e),
];
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(100), f).expect("hung")
}
fn page(b: &mut TargetBus) -> &mut Page {
    b.target(SDAM2).unwrap()
}

/// Every command, with both values of the foreign bit. No other byte of the
/// page changes.
#[test]
fn table() {
    let s = sim();
    assert_eq!(Reason::ALL.len(), TABLE.len());
    for (command, code) in TABLE {
        let reason = Reason::from_command(command).unwrap();
        assert_eq!((reason.command(), reason.code()), (command, code));
        for old in [0x00, 0x01, 0xfe, 0xff] {
            let mut b = pmk8850();
            for at in 0..=255 {
                page(&mut b)[at] = at ^ 0xa5;
            }
            page(&mut b)[OFFSET] = old;
            run(&s, RECORD.write(&mut b, &s, reason)).unwrap();
            for at in 0..=255 {
                let want = if at == 0x48 {
                    code << 1 | old & 1
                } else {
                    at ^ 0xa5
                };
                assert_eq!(page(&mut b)[at], want, "{command} {at:#x}");
            }
            assert_eq!(run(&s, RECORD.read(&mut b, &s)), Ok(Some(reason)));
        }
    }
}
#[test]
fn unknown() {
    let s = sim();
    for command in ["", "edl", "Recovery", "recovery ", "recover", "fastboot"] {
        let r = Reason::from_command(command);
        assert_eq!(r, Err(Invalid::RestartCommand.into()), "{command}");
    }
    let mut b = pmk8850();
    for raw in 0..=255 {
        page(&mut b)[OFFSET] = raw;
        let code = raw >> 1;
        let known = TABLE.iter().any(|&(_, c)| c == code);
        match run(&s, RECORD.read(&mut b, &s)) {
            Ok(None) => assert_eq!(code, 0),
            Ok(Some(reason)) => assert_eq!(reason.code(), code),
            Err(e) => {
                assert!(!known && code != 0);
                assert_eq!(e, Unsupported::RestartReason(code).into());
            }
        }
    }
}
#[test]
fn faults() {
    let s = sim();
    let device = || Error::from(Fault::Bus(Kind::Device));
    for (fault, want) in [
        (Injection::Read(OFFSET, Kind::Device), device()),
        (Injection::Write(OFFSET, Kind::Device), device()),
        (Injection::Ignore(OFFSET), Fault::RestartReason.into()),
    ] {
        let mut b = pmk8850();
        page(&mut b)[OFFSET] = 0x05;
        page(&mut b).inject(fault);
        let r = run(&s, RECORD.write(&mut b, &s, Reason::Recovery));
        assert_eq!(r, Err(want));
        assert_eq!(page(&mut b)[OFFSET], 0x05);
        run(&s, RECORD.write(&mut b, &s, Reason::Recovery)).unwrap();
        assert_eq!(page(&mut b)[OFFSET], 0x03);
    }
}
/// A dropped call leaves the old or the new byte, and one that returned
/// has reached the PMIC, so that the reset can follow.
#[test]
fn cancellation() {
    let s = sim();
    for (nth, want) in [(1, 0x05), (2, 0x03), (3, 0x03)] {
        let mut b = pmk8850();
        page(&mut b)[OFFSET] = 0x05;
        let mut paused = PauseAfter::new(b, nth);
        {
            let f = pin!(RECORD.write(&mut paused, &s, Reason::Recovery));
            assert_eq!(step(f), Poll::Pending);
        }
        let mut b = paused.into_inner();
        assert_eq!(page(&mut b)[OFFSET], want);
        run(&s, RECORD.write(&mut b, &s, Reason::Bootloader)).unwrap();
        assert_eq!(page(&mut b)[OFFSET], 0x05);
    }
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    dev.assign(0, SDAM2, 0, true);
    dev.bus = pmk8850();
    page(&mut dev.bus)[OFFSET] = 1;
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(ms(1000), async {
            let mut arb = Arb::<_, 16>::with_capacity(bus_windows(&regs, 0), ArbConfig::canoe(0));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            assert_eq!(RECORD.read(&mut arb, &s).await?, None);
            RECORD.write(&mut arb, &s, Reason::Bootloader).await
        })
        .expect("hung");
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = walk(&plan);
    r.unwrap();
    s.with_device(|d, _| assert_eq!(page(&mut d.bus)[OFFSET], 0x05));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map_v8()).count(), 0);
    assert_eq!(audit::sync(&trace, map_v8()).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match walk(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn send() {
    let mut b = Arb::new(windows(&ZeroMmio), ArbConfig::HOLI);
    let f = RECORD.write(&mut b, &NopHal, Reason::Recovery);
    hw::testing::assert_send(&f);
    println!("write {}", size_of_val(&f));
    drop(f);
    let f = RECORD.read(&mut b, &NopHal);
    hw::testing::assert_send(&f);
    println!("read {}", size_of_val(&f));
}

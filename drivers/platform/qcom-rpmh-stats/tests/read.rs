//! Records, modes, votes and the violator log.
use hw::time::s;
use proptest::prelude::*;
use qcom_rpmh_stats::{
    Changes, Depth, Error, Fault, Invalid, Kind, Mode, Residency, Unsupported, Vote, Watch,
    regs::{DDR_MAGIC, DDR_MODES},
};
use qcom_rpmh_stats_model::{Mailbox, Model, stats, violators};
use sim::{DMA_BASE, Sim};

fn world() -> Sim<Model> {
    Sim::new(Model::new(), DMA_BASE)
}
fn run<T>(sim: &Sim<Model>, f: impl Future<Output = T>) -> T {
    let r = sim.run_within(s(1), f).expect("stalled");
    sim.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
    r
}
fn residency(sim: &Sim<Model>) -> Result<Vec<Residency>, Error> {
    let mut out = [Residency::default(); 20];
    stats(sim.mmio()).residency(&mut out).map(<[_]>::to_vec)
}

#[test]
fn sleep_records() {
    let sim = world();
    let me = stats(sim.mmio());
    for (depth, name, k) in [
        (Depth::Aosd, b"aosd", 1),
        (Depth::Cxsd, b"cxsd", 2),
        (Depth::Ddr, b"ddr ", 3),
    ] {
        let r = me.sleep(depth).unwrap();
        assert_eq!(r.version.to_le_bytes(), *name);
        assert_eq!((r.count, r.last_entered), (4, 9 * k));
        assert_eq!((r.last_exited, r.accumulated), (1 << 33 | k, k << 32));
        assert!(!r.asleep());
    }
}
#[test]
fn a_changing_record_is_read_again() {
    let sim = world();
    let me = stats(sim.mmio());
    sim.with_device(|d, _| d.busy = 3);
    assert_eq!(me.sleep(Depth::Aosd).unwrap().count, 7);
    sim.with_device(|d, _| d.busy = 100);
    assert_eq!(me.sleep(Depth::Aosd), Err(Error::Device(Fault::Changing)));
    assert!(me.sleep(Depth::Cxsd).is_ok());
}
#[test]
fn ddr_modes() {
    let sim = world();
    let slow = Kind::Frequency { mhz: 547, plan: 3 };
    let before = residency(&sim).unwrap();
    assert_eq!(before.len(), 4);
    assert_eq!(before[1].kind, Kind::Sleep(1));
    assert_eq!(before[1].ticks, 0x1_0000_0002);
    assert_eq!((before[2].kind, before[2].count), (slow, 0));
    let mut aoss = Mailbox::new(&sim);
    run(&sim, stats(sim.mmio()).sync(&sim, &mut aoss)).unwrap();
    let after = residency(&sim).unwrap();
    let want = Residency {
        kind: slow,
        count: 5,
        ticks: 900,
    };
    assert_eq!(after[2], want);
}
#[test]
fn unknown_formats() {
    let with = |o, v| {
        let sim = world();
        sim.with_device(|d, _| d.poke(o, v));
        residency(&sim)
    };
    let no = |e| Err(Error::Unsupported(e));
    assert_eq!(with(DDR_MAGIC.offset, 1), no(Unsupported::Magic(1)));
    assert_eq!(with(DDR_MODES.offset, 21), no(Unsupported::Modes(21)));
    assert_eq!(with(DDR_MODES.offset, 0), Ok(vec![]));
}
#[test]
fn votes_and_history() {
    let sim = world();
    let mut aoss = Mailbox::new(&sim);
    let mut me = stats(sim.mmio());
    sim.with_device(|d, _| {
        let mut ddr = vec![0xdead_dead; 28];
        ddr[1] = 0xffff_dead;
        ddr[27] = 5 << 14 | 9;
        // 28 clients, 14 inside with two bytes of padding, the result.
        let mut cx: Vec<u32> = (0..7).map(|i| 0x0302_0100 + i * 0x0404_0404).collect();
        cx.extend([0x4342_4140, 0x4746_4544, 0x4b4a_4948, 0xffff_4d4c, 0xabc0]);
        d.answers = [ddr, cx, (1..=10).collect()];
    });
    let v = run(&sim, me.ddr_votes(&sim, &mut aoss)).unwrap();
    assert_eq!((v[0], v[1]), (Vote::Absent, Vote::Unknown));
    let last = Vote::Bandwidth {
        average: 5,
        peak: 9,
    };
    assert_eq!(v[27], last);
    let v = run(&sim, me.cx_votes(&sim, &mut aoss)).unwrap();
    assert_eq!(v.clients, core::array::from_fn(|i| i as u8));
    assert_eq!(v.internal, core::array::from_fn(|i| 0x40 + i as u8));
    assert_eq!(v.result, 0xc0);
    let v = run(&sim, me.ddr_changes(&sim, &mut aoss)).unwrap();
    let want = |history, at| Changes { history, at };
    assert_eq!(v[0], want(1, [3 << 32 | 5, 4 << 32 | 6]));
    assert_eq!(v[1], want(2, [7 << 32 | 9, 8 << 32 | 0xa]));
    // The DDR modes in front of the answers are untouched.
    assert_eq!(residency(&sim).unwrap().len(), 4);
}
#[test]
fn a_failing_mailbox() {
    let sim = world();
    let mut aoss = Mailbox::new(&sim);
    let mut me = stats(sim.mmio());
    aoss.fail = Some(hw::Kind::Timeout);
    let r = run(&sim, me.ddr_votes(&sim, &mut aoss));
    assert_eq!(r, Err(Error::Device(Fault::Aoss(hw::Kind::Timeout))));
    aoss.fail = Some(hw::Kind::Gone);
    let r = run(
        &sim,
        violators(sim.mmio()).watch(&sim, &mut aoss, Watch::Off),
    );
    assert_eq!(r, Err(Error::Gone));
}
#[test]
fn who_kept_the_system_awake() {
    let sim = world();
    let mut me = violators(sim.mmio());
    assert_eq!(me.log(), Ok(None));
    let mut aoss = Mailbox::new(&sim);
    for w in [Watch::Cxpc, Watch::Aoss, Watch::Off] {
        run(&sim, me.watch(&sim, &mut aoss, w)).unwrap();
    }
    sim.with_device(|d, _| {
        let kinds: Vec<&str> = d.messages.iter().map(|m| &m[23..27]).collect();
        assert_eq!(kinds, ["cxpc", "rbsc", "cxpc"]);
        assert!(d.messages[2].contains("log_once: 1"));
    });
    let line = |set: &[usize], n: usize| {
        let mut v = vec![0; n];
        for i in set {
            v[*i] = 0x80;
        }
        v
    };
    sim.with_device(|d, _| {
        let lines = [
            (0x10, line(&[0, 9, 27], 28)),
            (0x20, line(&[9, 27], 28)),
            (0x30, line(&[9, 3, 27], 28)),
        ];
        d.log([0x08cc, 0x0504_03e8], &lines);
    });
    let log = me.log().unwrap().unwrap();
    assert_eq!((log.mode, log.lines, log.shift), (Mode::Cxpc, 8, 4));
    assert_eq!((log.interval, log.flush), (1000, 5));
    assert_eq!(me.line(&log, 1).unwrap().unwrap().at, 0x200);
    assert_eq!(me.line(&log, 3), Ok(None));
    assert_eq!(me.line(&log, 8), Err(Error::Invalid(Invalid::Line)));
    assert_eq!(me.blockers(&log), Ok(1 << 9 | 1 << 27));
    assert_eq!(
        (log.mode.names()[9], log.mode.names()[27]),
        ("GPU", "ARC CPRF")
    );
    // The other kind has shorter lines, and a sleep in between.
    sim.with_device(|d, _| {
        let lines = [(1, line(&[15], 16)), (2, line(&[], 16))];
        d.log([0x02aa, 1], &lines);
    });
    let log = me.log().unwrap().unwrap();
    assert_eq!(me.line(&log, 0).unwrap().unwrap().votes[15], 0x80);
    assert_eq!(me.blockers(&log), Ok(0));
    assert_eq!(Mode::Aoss.names()[15], "SOCCP");
    sim.with_device(|d, _| d.log([0x0211, 1], &[]));
    assert_eq!(me.log(), Err(Error::Unsupported(Unsupported::Mode(0x11))));
    sim.with_device(|d, _| d.log([0x02cc, 0x0021_0001], &[]));
    assert_eq!(me.log(), Err(Error::Unsupported(Unsupported::Shift(33))));
}
#[test]
fn a_log_longer_than_the_window() {
    let sim = world();
    let me = violators(sim.mmio());
    sim.with_device(|d, _| {
        let lines: Vec<_> = (0..31).map(|i| (i + 1, vec![1; 28])).collect();
        d.log([0xffcc, 1], &lines);
    });
    let log = me.log().unwrap().unwrap();
    assert_eq!(me.line(&log, 30).unwrap().unwrap().at, 31);
    assert_eq!(me.line(&log, 31), Ok(None));
    assert_eq!(me.blockers(&log), Ok(0x0fff_ffff));
}
proptest! {
    /// Any table comes back as written.
    #[test]
    fn any_modes(table in prop::collection::vec((any::<u32>(), any::<u32>(), any::<u64>()), 0..=20)) {
        let sim = world();
        sim.with_device(|d, _| d.publish(table.clone()));
        let got = residency(&sim).unwrap();
        prop_assert_eq!(got.len(), table.len());
        for (r, (name, count, ticks)) in got.iter().zip(table) {
            prop_assert_eq!((r.count, r.ticks), (count, ticks));
            let want = match name >> 8 & 0xff {
                0 => Kind::Sleep((name & 0xff) as u8),
                1 => Kind::Frequency { mhz: (name >> 16) as u16, plan: (name & 0x1f) as u8 },
                _ => Kind::Other,
            };
            prop_assert_eq!(r.kind, want);
        }
    }
}

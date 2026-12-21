//! Direct shared supplies, boot handoff, interrupted hardware writes.
use hw::{Diag, Kind, NopHal, Sleep, time::ms, wait::delay};
use proptest::prelude::*;
use regulator::demand::{Consumer, Demand, Manager, Provider};
use sim::{DMA_BASE, FlatRegs, Sim};

const A: Demand = Demand {
    enabled: true,
    voltage: Some((800_000, 1_000_000)),
    load_ua: Some(27_000),
};
const B: Demand = Demand {
    enabled: false,
    voltage: Some((900_000, 1_100_000)),
    load_ua: Some(3_000),
};
const BOTH: Demand = Demand {
    enabled: true,
    voltage: Some((900_000, 1_000_000)),
    load_ua: Some(30_000),
};

#[derive(Default)]
struct Chip {
    fail: Option<Kind>,
    slow: bool,
}
type Log = Vec<(u8, Demand)>;
impl Provider<Log> for Chip {
    type Id = u8;
    type Error = Kind;
    fn check(&self, id: u8, request: Demand) -> Result<(), Kind> {
        if id >= 3
            || request
                .voltage
                .is_some_and(|(a, b)| a.div_ceil(8_000) > b / 8_000)
        {
            return Err(Kind::Unsupported);
        }
        Ok(())
    }
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        log: &mut Log,
        h: &H,
        id: u8,
        request: Demand,
    ) -> Result<(), Kind> {
        self.check(id, request)?;
        log.push((id, request));
        if self.slow {
            delay(h, ms(3)).await;
        }
        self.fail.take().map_or(Ok(()), Err)
    }
}

#[test]
fn handoff_preserves_shared_limits_and_drops_redundant_writes() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Manager::adopt([(0, A), (2, Demand::OFF), (0, Demand::OFF)]).unwrap();
    let [mut firmware, mut aux, mut user] = m.consumers([0, 1, 2]).unwrap();
    let mut chip = Chip::default();
    let mut log = Log::new();
    assert_eq!(user.id(), 0);
    assert_eq!(m.preview(&user, B), Ok(BOTH));
    {
        let mut bank = m.bind(&mut chip, &mut log);
        let f = user.demand(&mut bank, &NopHal, B);
        hw::testing::assert_send(&f);
        println!("physical {}", size_of_val(&f));
        s.run(f).unwrap();
        s.run(user.demand(&mut bank, &s, B)).unwrap();
        s.run(aux.demand(&mut bank, &s, A)).unwrap();
        s.run(firmware.demand(&mut bank, &s, Demand::OFF)).unwrap();
        s.run(user.demand(&mut bank, &s, Demand::OFF)).unwrap();
    }
    assert_eq!(log, [(0, BOTH), (2, A), (0, B), (0, Demand::OFF)]);
    assert_eq!(m.aggregate(0), Demand::OFF);
    assert_eq!(m.aggregate(2), A);
    assert_eq!(m.aggregate(1), Demand::OFF);
    assert_eq!(m.requested(3), None);
}

#[test]
fn reject_bad_tables_slots_limits_and_load_overflow_before_applying() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let conflict = Demand {
        voltage: Some((1_001_000, 1_100_000)),
        ..B
    };
    let huge = Demand {
        load_ua: Some(u32::MAX),
        ..B
    };
    let hole = Demand {
        voltage: Some((888_001, 895_999)),
        ..B
    };
    assert!(Manager::adopt([(0, A), (0, conflict)]).is_err());
    assert!(Manager::adopt([(1, B), (1, huge)]).is_err());
    let mut m = Manager::adopt([(0, A), (0, Demand::OFF)]).unwrap();
    assert!(m.consumers([0, 0]).is_err());
    assert!(m.consumers([0, 2]).is_err());
    let [mut foreign] = Manager::new([0, 1]).consumers([1]).unwrap();
    let [mut user] = m.consumers([1]).unwrap();
    let mut chip = Chip::default();
    let mut log = Log::new();
    {
        let mut bank = m.bind(&mut chip, &mut log);
        assert_eq!(s.run(foreign.demand(&mut bank, &s, B)), Err(Kind::Invalid));
        for bad in [conflict, huge] {
            assert_eq!(s.run(user.demand(&mut bank, &s, bad)), Err(Kind::Invalid));
        }
        assert_eq!(
            s.run(user.demand(&mut bank, &s, hole)),
            Err(Kind::Unsupported)
        );
    }
    assert_eq!(log.len(), 0);
    assert_eq!(m.pending(), None);
    assert_eq!(m.aggregate(0), A);
}

#[test]
fn transport_error_and_cancellation_gate_all_slots_until_restored() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Manager::adopt([(0, A), (0, Demand::OFF), (1, Demand::OFF)]).unwrap();
    let [mut user, mut aux] = m.consumers([1, 2]).unwrap();
    let mut chip = Chip {
        fail: Some(Kind::Device),
        slow: false,
    };
    let mut log = Log::new();
    {
        let mut bank = m.bind(&mut chip, &mut log);
        assert_eq!(s.run(user.demand(&mut bank, &s, B)), Err(Kind::Device));
        assert_eq!(s.run(aux.demand(&mut bank, &s, A)), Err(Kind::Invalid));
    }
    assert_eq!(m.pending(), Some(0));
    assert_eq!(m.aggregate(0), A);
    chip.slow = true;
    assert_eq!(
        s.run_within(ms(1), m.bind(&mut chip, &mut log).recover(&s)),
        None
    );
    assert_eq!(m.pending(), Some(0));
    {
        let mut bank = m.bind(&mut chip, &mut log);
        s.run(bank.recover(&s)).unwrap();
        let f = bank.recover(&NopHal);
        hw::testing::assert_send(&f);
        println!("recovery {}", size_of_val(&f));
        s.run(f).unwrap();
        assert_eq!(s.run_within(ms(1), user.demand(&mut bank, &s, B)), None);
    }
    assert_eq!(m.pending(), Some(0));
    assert_eq!(m.requested(1), Some((0, Demand::OFF)));
    let mut bank = m.bind(&mut chip, &mut log);
    s.run(bank.recover(&s)).unwrap();
    s.run(aux.demand(&mut bank, &s, A)).unwrap();
    assert_eq!(log, [(0, BOTH), (0, A), (0, A), (0, BOTH), (0, A), (1, A)]);
}

fn demand() -> impl Strategy<Value = Demand> {
    (
        any::<bool>(),
        any::<Option<(u32, u32)>>(),
        any::<Option<u32>>(),
    )
        .prop_map(|(enabled, voltage, load_ua)| Demand {
            enabled,
            voltage,
            load_ua,
        })
}
proptest! {
    #[test]
    fn aggregate_is_order_independent(a in demand(), b in demand(), c in demand()) {
        prop_assert_eq!(a.merge(b), b.merge(a));
        prop_assert_eq!(a.merge(Demand::OFF), a.valid().then_some(a));
        let left=a.merge(b).and_then(|d|d.merge(c));
        let right=b.merge(c).and_then(|d|a.merge(d));
        prop_assert_eq!(left, right);
    }
}

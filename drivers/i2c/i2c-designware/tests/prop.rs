//! Property tests: random transactions (write, write-then-read, read-only,
//! to the EEPROM or to an empty address, 7- or 10-bit) through the driver
//! and the controller model with random FIFO depths agree with the same
//! messages executed by an ideal controller (`TargetBus::execute`): the
//! same result class, the same bytes read, the same EEPROM contents, and
//! the same sequence of bus events (START/address/ACK, every byte, STOP).

mod common;

use common::*;
use i2c::{Addr, BusError, ErrorKind, I2c, Msg};
use i2c_designware_model::{DesignWareModel, ModelConfig};
use i2c_model::{Eeprom, TargetBus};
use proptest::prelude::*;

const TEN: u16 = 0x1a3;

#[derive(Debug, Clone)]
enum Txn {
    Write { to: u8, data: Vec<u8> },
    WriteRead { to: u8, off: u8, len: usize },
    Read { to: u8, len: usize },
}

fn addr(to: u8) -> Addr {
    match to {
        0 => EEPROM,
        1 => Addr::ten(TEN).unwrap(),
        _ => Addr::new(0x51), // nothing there
    }
}

fn txn() -> impl Strategy<Value = Txn> {
    let to = prop_oneof![6 => Just(0u8), 2 => Just(1u8), 1 => Just(2u8)];
    prop_oneof![
        (to.clone(), proptest::collection::vec(any::<u8>(), 1..48))
            .prop_map(|(to, data)| Txn::Write { to, data }),
        (to.clone(), any::<u8>(), 1usize..70).prop_map(|(to, off, len)| Txn::WriteRead {
            to,
            off,
            len
        }),
        (to, 1usize..40).prop_map(|(to, len)| Txn::Read { to, len }),
    ]
}

/// Run one transaction against an `I2c` adapter, returning the result
/// class and the bytes read.
fn run_on(
    t: &Txn,
    f: &mut dyn FnMut(&mut [Msg<'_>]) -> Result<(), ErrorKind>,
) -> (Result<(), ErrorKind>, Vec<u8>) {
    match t {
        Txn::Write { to, data } => (f(&mut [Msg::write(addr(*to), data)]), vec![]),
        Txn::WriteRead { to, off, len } => {
            let mut b = vec![0u8; *len];
            let r = f(&mut [Msg::write(addr(*to), &[*off]), Msg::read(addr(*to), &mut b)]);
            (r, b)
        }
        Txn::Read { to, len } => {
            let mut b = vec![0u8; *len];
            let r = f(&mut [Msg::read(addr(*to), &mut b)]);
            (r, b)
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(96))]

    #[test]
    fn agrees_with_an_ideal_controller(
        txns in proptest::collection::vec(txn(), 1..6),
        depth in 2u32..=16,
        seed: u8,
    ) {
        let init = Eeprom::from_fn(|i| i.wrapping_mul(13) ^ seed);
        let m = ModelConfig { tx_fifo_depth: depth, rx_fifo_depth: depth, ..ModelConfig::default() };
        let model = DesignWareModel::new(m)
            .with(EEPROM, init.clone())
            .with(Addr::ten(TEN).unwrap(), init.clone());
        let (sim, mut dw) = world_with(model, cfg());
        bring_up(&sim, &mut dw);
        let mut ideal = TargetBus::new()
            .with(EEPROM, init.clone())
            .with(Addr::ten(TEN).unwrap(), init);

        for t in &txns {
            let (want_r, want_b) = run_on(t, &mut |msgs| ideal.execute(msgs));
            let (got_r, got_b) = run_on(t, &mut |msgs| {
                sim.run(dw.transfer(&sim, msgs)).map_err(|e| e.bus_kind())
            });
            prop_assert_eq!(got_r, want_r, "{:?}", t);
            if got_r.is_ok() {
                prop_assert_eq!(&got_b, &want_b, "{:?}", t);
            }
        }
        sim.with_device(|d, _| -> Result<(), TestCaseError> {
            for a in [EEPROM, Addr::ten(TEN).unwrap()] {
                prop_assert_eq!(
                    d.bus().target::<Eeprom>(a).unwrap().data,
                    ideal.target::<Eeprom>(a).unwrap().data
                );
            }
            prop_assert_eq!(d.bus().events(), ideal.events());
            let s = d.stats();
            prop_assert_eq!((s.tx_overflows, s.rx_overflows, s.rx_underflows, s.ignored_writes), (0, 0, 0, 0));
            prop_assert!(s.max_tx_level <= depth);
            prop_assert!(!d.is_enabled() && !d.is_master_active());
            Ok(())
        })?;
    }

    /// The interrupt line never stays asserted after a transfer, and every
    /// failed transfer is a NOACK (the only fault the random lists make).
    #[test]
    fn errors_are_noack_and_irq_quiet(txns in proptest::collection::vec(txn(), 1..4)) {
        let model = DesignWareModel::new(small_fifo()).with(EEPROM, eeprom());
        let (sim, mut dw) = world_with(model, cfg());
        bring_up(&sim, &mut dw);
        for t in &txns {
            let (r, _) = run_on(t, &mut |msgs| sim.run(dw.transfer(&sim, msgs)).map_err(|e| e.bus_kind()));
            if let Err(k) = r {
                prop_assert_eq!(k, ErrorKind::NoAck);
            }
            prop_assert!(!sim.irq_asserted());
        }
        let _ = i2c_designware::Error::from(i2c_designware::Fault::Incomplete).bus_kind();
    }
}

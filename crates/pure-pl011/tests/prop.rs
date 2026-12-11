//! Property tests of the driver against the model: every reachable baud
//! rate is reproduced by the model's bit timing to within the divisor's
//! resolution, and arbitrary byte strings round-trip through transmit and
//! receive.

mod common;

use common::*;
use proptest::prelude::*;
use pure_hw::Mmio;
use pure_pl011::wire::baud::max_baud;
use pure_pl011::{Error, LineControl};
use pure_pl011_model::Variant;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    #[test]
    fn baud_is_reproduced_by_the_divisors(baud in 1_200u32..1_500_000) {
        let (sim, mut port) = world(Variant::Arm { rev: 1 });
        port.startup();
        match port.set_line(baud, LineControl::N8_1, false) {
            Ok(actual) => {
                let bit_ns = sim.with_device(|m, _| m.bit_ns());
                // The model derives its bit time from the same registers:
                // 1e9 / bit_ns is the rate it runs at.
                let model_baud = 1e9 / f64::from(u32::try_from(bit_ns).unwrap());
                let err = (model_baud - f64::from(actual)).abs() / f64::from(actual);
                prop_assert!(err < 0.001, "driver {actual} vs model {model_baud}");
                // And the request was honoured to the divisor's resolution.
                let q = f64::from(port.regs().read32(0x24) * 64 + port.regs().read32(0x28));
                let req_err = (f64::from(actual) - f64::from(baud)).abs() / f64::from(baud);
                // Half a quotient step, plus the rounding of the reported rate to an integer.
                prop_assert!(req_err <= 1.0 / (2.0 * q - 1.0) + 0.5 / f64::from(baud) + 1e-9, "{baud} -> {actual}");
            }
            Err(Error::Invalid(_)) => prop_assert!(baud > max_baud(UARTCLK, false)),
            Err(e) => prop_assert!(false, "{e}"),
        }
    }

    #[test]
    fn bytes_roundtrip(tx in prop::collection::vec(any::<u8>(), 0..64), rx in prop::collection::vec(any::<u8>(), 0..64)) {
        let (sim, mut port) = world(Variant::Arm { rev: 1 });
        bring_up(&mut port);
        for &b in &tx {
            while !port.put(b) {
                sim.advance(us(100));
            }
        }
        sim.run(port.flush(&sim)).unwrap();
        prop_assert_eq!(sim.with_device(|m, _| m.take_transmitted()), tx);
        let mut got = Vec::new();
        for chunk in rx.chunks(8) {
            sim.with_device(|m, _| m.inject_rx(chunk));
            while let Some(b) = port.get() {
                prop_assert!(!b.has_error());
                got.push(b.data);
            }
        }
        prop_assert_eq!(got, rx);
    }
}

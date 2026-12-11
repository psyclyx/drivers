//! Property tests over the model: any byte sequence survives the loopback
//! in order; any line setting and rate the port can produce is what the
//! model ends up running at.

mod common;

use common::*;
use proptest::prelude::*;
use pure_uart8250::wire::{DataBits, LineSettings, Parity, StopBits};
use pure_uart8250_model::ModelConfig;

fn any_line() -> impl Strategy<Value = LineSettings> {
    (0u8..4, any::<bool>(), 0u8..5).prop_map(|(w, s, p)| LineSettings {
        data_bits: DataBits::from_wlen(w),
        stop_bits: if s { StopBits::Two } else { StopBits::One },
        parity: match p {
            0 => Parity::None,
            1 => Parity::Odd,
            2 => Parity::Even,
            3 => Parity::Mark,
            _ => Parity::Space,
        },
    })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn loopback_preserves_order(data in prop::collection::vec(any::<u8>(), 1..64)) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        bring_up(&sim, &mut ctrl);
        loopback(&mut ctrl, true);
        let mut sent = 0;
        let mut got = Vec::new();
        while got.len() < data.len() {
            if sent < data.len() {
                sent += ctrl.write_fifo(&data[sent..]);
            }
            while let Some((b, st)) = ctrl.read_byte() {
                prop_assert!(!st.is_error());
                got.push(b);
            }
            sim.advance(us(100));
            prop_assert!(sim.now().since(pure_sim::Instant::ZERO) < ms(100), "stuck");
        }
        prop_assert_eq!(got, data);
        let dropped = sim.with_device(|m, _| m.stats().tx_dropped);
        prop_assert_eq!(dropped, 0);
    }

    #[test]
    fn configure_matches_the_model(line in any_line(), baud in prop::sample::select(vec![50u32, 300, 1200, 2400, 9600, 19_200, 38_400, 57_600, 115_200])) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        bring_up(&sim, &mut ctrl);
        let div = ctrl.configure(line, baud, false).unwrap();
        sim.with_device(|m, _| {
            prop_assert_eq!(m.divisor(), div.quot);
            prop_assert_eq!(m.baud(), div.actual);
            prop_assert_eq!(m.line(), line);
            prop_assert!(m.fifo_enabled());
            Ok(())
        })?;
        prop_assert_eq!(div.actual, 1_843_200 / (16 * u32::from(div.quot)));
        // One frame in loopback arrives after exactly one frame time.
        loopback(&mut ctrl, true);
        ctrl.write_fifo(&[0xa5]);
        let got = drain_rx(&sim, &mut ctrl, 1, ms(400));
        prop_assert_eq!(got.len(), 1);
        prop_assert_eq!(got[0].0 & line.data_bits_mask(), 0xa5 & line.data_bits_mask());
    }
}

trait Mask {
    fn data_bits_mask(&self) -> u8;
}
impl Mask for LineSettings {
    fn data_bits_mask(&self) -> u8 {
        0xffu8 >> (8 - self.data_bits.bits())
    }
}

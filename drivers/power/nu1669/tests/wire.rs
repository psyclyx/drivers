//! Independent check of limits and decoding.
use nu1669::{Limits, Sample};
use proptest::prelude::*;

proptest! {
    #[test]
    fn limits_agree_with_a_plain_comparison(
        raw in any::<[u16; 6]>(), max in any::<[u16; 4]>(), powered in any::<bool>()
    ) {
        let mut b = [0; 12];
        for (d, v) in b.as_chunks_mut::<2>().0.iter_mut().zip(raw) {
            *d = v.to_le_bytes();
        }
        let s = Sample::decode(b);
        prop_assert_eq!([s.output_mv, s.output_ma, s.rectifier_mv, s.drop_mv, s.direct_mv, s.junction], raw);
        let l = Limits { output_mv: max[0], rectifier_mv: max[1], output_ma: max[2], junction: max[3] };
        let pairs = [(raw[0], max[0]), (raw[2], max[1]), (raw[1], max[2]), (raw[5], max[3])];
        let inside = pairs.iter().all(|(v, m)| v <= m && *v != u16::MAX)
            && !(powered && (raw[0] == 0 || raw[2] == 0));
        prop_assert_eq!(l.check(s, powered).is_ok(), inside);
        prop_assert_eq!(l.validate().is_ok(), max.iter().all(|m| *m != 0 && *m != u16::MAX));
    }
}

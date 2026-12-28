//! Codecs against an independent bit writer, and the clock correction
//! against real arithmetic.
use proptest::prelude::*;
use tof8806::{Algorithm, Calibration, ClockRatio, Frame, Measure, Spads, Thresholds, wire};

fn bits(fields: &[(u32, u32)]) -> Vec<u8> {
    let mut out: Vec<bool> = Vec::new();
    for &(v, n) in fields {
        out.extend((0..n).map(|i| v >> i & 1 != 0));
    }
    out.chunks(8)
        .map(|c| {
            c.iter()
                .enumerate()
                .fold(0, |b, (i, s)| b | (u8::from(*s) << i))
        })
        .collect()
}

proptest! {
    #[test]
    fn the_command_follows_the_bit_field_layout(
        flags in any::<[bool; 5]>(), dead in 0..8u8, snr in 0..64u8, jitter in 0..4u8,
        spad in 0..64u8, laser in 0..128u8, gpio in any::<u8>(), dax in any::<u8>(),
        period in 5..=201u8, n in any::<u16>(), cells in 0..4u32,
    ) {
        let spads = [Spads::All, Spads::Best40, Spads::Best20, Spads::Attenuated];
        let m = Measure {
            algorithm: Algorithm {
                distance: flags[0], half_clock: flags[1], far: flags[2], keep_ready: flags[3],
            },
            spads: spads[cells as usize], dead_time: dead, threshold: snr, clock_jitter: jitter,
            spad_pump: spad, laser_pump: laser, gpio, sync_delay: dax, period_ms: period,
            kilo_iterations: n,
        };
        prop_assert!(m.check().is_ok());
        let load = u32::from(flags[4]);
        let want = bits(&[
            (spad.into(), 8), (laser.into(), 8),
            (load, 1), (load, 1), (0, 1), (dead.into(), 3), (cells, 2),
            (0, 1), (flags[0].into(), 1), (flags[1].into(), 1), (flags[2].into(), 1),
            (0, 3), (flags[3].into(), 1),
            (gpio.into(), 8), (dax.into(), 8), (snr.into(), 6), (jitter.into(), 2),
            (period.into(), 8), (n.into(), 16), (2, 8),
        ]);
        prop_assert_eq!(m.encode(wire::CMD_MEASURE, n, flags[4]).to_vec(), want);
    }

    #[test]
    fn frames_follow_the_packed_layout(
        head in any::<[u8; 2]>(), mm in any::<u16>(), ticks in any::<u32>(),
        state in any::<[u8; 11]>(), temp in any::<i8>(), hits in any::<[u32; 2]>(),
        xtalk in any::<u16>(), other in any::<u8>(),
    ) {
        let mut raw = vec![1, 0, 0x55, 9, head[0], head[1]];
        raw.extend(mm.to_le_bytes());
        raw.extend(ticks.to_le_bytes());
        raw.extend(state);
        raw.extend(temp.to_le_bytes());
        raw.extend(hits[0].to_le_bytes());
        raw.extend(hits[1].to_le_bytes());
        raw.extend(xtalk.to_le_bytes());
        let mut raw: [u8; wire::FRAME_BYTES] = raw.try_into().unwrap();
        prop_assert_eq!(Frame::parse(&raw), Ok(Frame {
            number: head[0], reliability: head[1] % 64, status: head[1] / 64, distance_mm: mm,
            ticks, state, temperature: temp, reference_hits: hits[0], object_hits: hits[1],
            crosstalk: xtalk,
        }));
        raw[2] = other;
        prop_assert_eq!(Frame::parse(&raw).is_ok(), other == 0x55);
    }

    #[test]
    fn the_correction_matches_the_oscillator(
        start in any::<u32>(), chip in any::<u32>(), host in 1000..2_000_000u32,
        ppm in -100_000..100_000i64, mm in any::<u16>(),
    ) {
        let ticks = i64::from(host) * 47 * (1_000_000 + ppm) / 10_000_000;
        let mut c = ClockRatio::new();
        c.add(start, chip | 1);
        c.add(start.wrapping_add(host), chip.wrapping_add(u32::try_from(ticks).unwrap()) | 1);
        #[allow(clippy::cast_precision_loss)]
        let want = f64::from(mm) / (1.0 + ppm as f64 / 1e6);
        let got = f64::from(c.correct(mm));
        // One tick in the interval and one unit of the ratio.
        let slack = f64::from(mm) * (2.0 / (f64::from(host) * 4.7) + 1.0 / 32768.0) + 1.0;
        prop_assert!((got - want.min(65535.0)).abs() <= slack, "{got} {want} {slack}");
    }

    #[test]
    fn implausible_pairs_keep_the_ratio(
        t0 in any::<u32>(), h0 in any::<u32>(), host in 0..10_000_000u32, chip in any::<u32>(),
    ) {
        let mut c = ClockRatio::new();
        c.add(h0, t0 | 1);
        c.add(h0.wrapping_add(host), (t0 | 1).wrapping_add(chip));
        prop_assert!((0x4000..=0xc000).contains(&c.q15()));
    }

    #[test]
    fn records_and_thresholds(raw in any::<[u8; 14]>(), p in any::<u8>(), l in any::<[u16; 2]>()) {
        let c = Calibration::from_bytes(raw);
        prop_assert_eq!(c.is_ok(), raw[0] % 16 == 2);
        if let Ok(c) = c {
            let v = u32::from(raw[0]) / 16 + u32::from(raw[1]) * 16 + u32::from(raw[2]) * 4096;
            prop_assert_eq!(c.crosstalk(), v);
        }
        let t = Thresholds { persistence: p, low_mm: l[0], high_mm: l[1] };
        let e = t.encode();
        prop_assert_eq!(e[5], 8);
        prop_assert_eq!(Thresholds::decode([e[0], e[1], e[2], e[3], e[4]]), t);
    }
}

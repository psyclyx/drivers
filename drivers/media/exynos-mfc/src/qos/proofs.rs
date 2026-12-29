//! Boundary properties of the stream and transition models.
use super::{
    Calibration, Clock, Compression, Policy, Row, Step, Tools, Vote, Weights, Workload, adjust,
    cadence, vote::steps,
};
use crate::{Pixel, wire};
use clock::Demand;
use video::{Codec, Size};

#[kani::proof]
fn interval_buckets_are_monotone() {
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    assert_eq!(cadence(a) == 0, !(1..=2_000_000).contains(&a));
    if 0 < a && a <= b && b <= 2_000_000 {
        assert!(cadence(a) >= cadence(b));
        assert!(cadence(a) <= 480_000);
        assert!(cadence(b) >= 24_000);
    }
}

#[kani::proof]
fn bts_family_preserves_direction_and_compression() {
    if let Some(mode) = wire::mode(kani::any()) {
        let sbwc: bool = kani::any();
        let refs: bool = kani::any();
        let ten: bool = kani::any();
        let mut tools = Tools::NONE;
        if refs {
            tools = tools.with(Tools::COMPRESSED_REFS);
        }
        if ten {
            tools = tools.with(Tools::TEN_BIT);
        }
        let work = Workload {
            mode,
            pixel: if sbwc { Pixel::Sbwc8 } else { Pixel::Nv12 },
            size: Size {
                width: 16,
                height: 16,
            },
            milli_fps: 30_000,
            kibps: 0,
            measured: false,
            tools,
        };
        let key = work.key();
        assert_eq!(mode.direction, key.mode.direction);
        assert_eq!(key.compression == Compression::Sbwc, sbwc);
        if key.compression == Compression::References {
            assert!(!mode.decoding() && refs && !sbwc);
        }
        assert_eq!(
            key.ten_bit,
            ten && matches!(
                mode.codec,
                Codec::Hevc | Codec::Bpg | Codec::Vp9 | Codec::Av1
            )
        );
    }
}

#[kani::proof]
fn software_overhead_exhausts_the_budget() {
    let fps: u64 = kani::any();
    kani::assume(fps >= 2000);
    let maximum: u32 = kani::any();
    let weighted: u64 = kani::any();
    assert_eq!(
        adjust(weighted, fps, 0, u64::from(maximum)),
        Ok((u64::from(maximum), true))
    );
}

#[kani::proof]
#[kani::unwind(4)]
fn bitrate_thresholds_use_truncated_percentages() {
    const ROWS: &[Row] = &[Row {
        threshold: 0,
        mfc: 100_000,
        internal: 0,
        memory: 0,
        firmware_us: 0,
        scenario: None,
    }];
    let policy = Policy(Calibration {
        maximum: 1_000_000,
        weights: Weights::UNIT,
        mixed: ROWS,
        encoding: ROWS,
        frequencies: &[100_000, 200_000, 300_000],
        kibps: [200_000, 100_000],
        references: None,
    });
    let rate: u64 = kani::any();
    assert_eq!(
        policy.bitrate_floor(rate),
        match rate {
            0..=66_000 => 100_000,
            66_001..=132_000 => 200_000,
            _ => 300_000,
        }
    );
}

#[kani::proof]
#[kani::solver(kissat)]
fn one_rate_change_per_clock_with_fabric_before_core_on_increase() {
    let vote = || Vote {
        mfc: kani::any(),
        memory: kani::any(),
        internal: kani::any(),
        ..Vote::OFF
    };
    let a = vote();
    let b = vote();
    let replay: bool = kani::any();
    let [
        lower,
        mem_up,
        int_up,
        bus,
        scenario,
        int_down,
        mem_down,
        raise,
    ] = steps(a, b, replay);
    let pair = |id, old, new, down: Option<Step>, up: Option<Step>| {
        let expected = (replay || old != new).then_some(Step::Clock(id, Demand::from_khz(new)));
        assert_eq!(down.or(up), expected);
        assert_eq!(down.is_some(), new < old);
        assert_eq!(up.is_some(), new > old || (replay && old == new));
    };
    pair(Clock::Mfc, a.mfc, b.mfc, lower, raise);
    pair(Clock::Memory, a.memory, b.memory, mem_down, mem_up);
    pair(Clock::Internal, a.internal, b.internal, int_down, int_up);
    assert_eq!(bus.is_some(), replay);
    assert_eq!(scenario.is_some(), replay);
}

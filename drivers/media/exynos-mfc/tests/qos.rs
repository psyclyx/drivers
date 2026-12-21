//! Throughput calibration, cadence history and resource failures.
use clock::Demand as RateVote;
use exynos_mfc::{
    Coding, Encoder, Error, Fault, Format, Invalid, Pixel,
    encoder::{Avc, Hevc},
    qos::{
        Calibration, Clock, Compression, Demand, Governor, History, Measurement, Plan, Policy,
        Reference, Row, Step, Tools, Vote, Weights, Workload, cadence,
    },
};
use exynos_mfc_model::Performance;
use hw::{Kind, time::us};
use interconnect::Traffic;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use video::{Codec, Mode, Rate, Size};

const SMALL: Row = Row {
    threshold: 0,
    mfc: 100_000,
    internal: 50_000,
    memory: 150_000,
    firmware_us: 1500,
    scenario: None,
};
const MEDIUM: Row = Row {
    threshold: 20_000,
    mfc: 200_000,
    internal: 150_000,
    memory: 300_000,
    firmware_us: 500,
    scenario: Some(1),
};
const LARGE: Row = Row {
    threshold: 1_000_000,
    mfc: 500_000,
    internal: 250_000,
    memory: 600_000,
    firmware_us: 200,
    scenario: Some(2),
};
const DATA: Calibration<'static> = Calibration {
    maximum: 3_000_000,
    weights: Weights::UNIT,
    mixed: &[SMALL, MEDIUM, LARGE],
    encoding: &[
        SMALL,
        Row {
            mfc: 300_000,
            ..MEDIUM
        },
        LARGE,
    ],
    kibps: [200_000, 50_000],
    frequencies: &[100_000, 200_000, 333_000, 500_000],
    references: None,
};
fn size(width: u16, height: u16) -> Size {
    Size { width, height }
}
fn rate(fps: u32) -> Rate {
    Rate::new(fps, 1).unwrap()
}
fn decoder(codec: Codec, pixel: Pixel) -> Workload {
    Workload::decoder(codec, size(320, 240), pixel, rate(30)).unwrap()
}
fn encoder() -> Encoder {
    Encoder::new(
        Coding::Hevc(Hevc::default()),
        size(640, 480),
        Format::new(Pixel::Nv12, 16),
        rate(30),
    )
}
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(8), DMA_BASE)
}

#[test]
fn cadence_buckets_and_window_rollover() {
    for (threshold, at, above) in [
        (0, 0, 480_000),
        (3125, 480_000, 240_000),
        (4860, 240_000, 180_000),
        (6940, 180_000, 120_000),
        (12500, 120_000, 60000),
        (25000, 60000, 30000),
        (40000, 30000, 24000),
        (2_000_000, 24000, 0),
    ] {
        assert_eq!(cadence(threshold), at);
        assert_eq!(cadence(threshold + 1), above);
    }
    let mut hist = History::new(rate(30), None, 100, true).unwrap();
    hist.timestamp(0);
    assert_eq!(hist.estimated(), 0);
    assert_eq!(
        hist.packet(256),
        Measurement {
            milli_fps: 30_000,
            kibps: 0
        }
    );
    for i in 1..14 {
        let time = i * 16_667_000;
        hist.timestamp(time);
        hist.timestamp(time);
        assert_eq!(hist.samples(), i as usize + 1);
        assert_eq!(hist.estimated(), 30_000);
        assert_eq!(hist.packet(256).kibps, 60);
    }
    hist.timestamp(14 * 16_667_000);
    assert_eq!(hist.samples(), 15);
    assert_eq!(
        hist.packet(256),
        Measurement {
            milli_fps: 60_000,
            kibps: 120
        }
    );
    for i in 0..15 {
        hist.timestamp(1_000_000_000 + i * 8_000_000);
        let measurement = hist.packet(513);
        assert!(measurement.kibps <= 480);
    }
    assert_eq!(
        hist.packet(512),
        Measurement {
            milli_fps: 120_000,
            kibps: 480
        }
    );
}
#[test]
fn operating_rate_overrides_after_warmup() {
    let mut hist = History::new(rate(60), Some(rate(24)), 100, true).unwrap();
    for i in 0..15 {
        hist.timestamp((16 - i) * 8_000_000);
        let m = hist.packet(384);
        assert_eq!(m.milli_fps, if i < 14 { 60_000 } else { 24_000 });
    }
    assert_eq!(hist.estimated(), 120_000);
    let mut hist = History::new(rate(30), Some(rate(90)), 100, true).unwrap();
    assert_eq!(hist.packet(0).milli_fps, 90_000);
    let mut hist = History::new(rate(30), None, 100, false).unwrap();
    assert_eq!(hist.packet(0).milli_fps, 240_000);
    assert_eq!(
        History::new(rate(30), None, 19, true).err(),
        Some(Invalid::Frequency.into())
    );
    assert_eq!(
        History::new(rate(481), None, 100, true).err(),
        Some(Invalid::Frequency.into())
    );
    let mut hist = History::new(rate(480), None, i32::MAX as u32, true).unwrap();
    for i in [0, u64::MAX, 1, 2] {
        hist.timestamp(i);
        let m = hist.packet(u32::MAX);
        assert!(m.kibps < u64::MAX);
    }
}
#[test]
fn weighted_decoder_precedence_and_truncation() {
    let weights = Weights {
        h26x: 80,
        vpx: 90,
        other: 25,
        planar: 80,
        ten_bit: 75,
        yuv422: 70,
        tiles: 75,
        super64: 60,
        mbaff: 60,
        ..Weights::UNIT
    };
    let mut stream = decoder(Codec::Hevc, Pixel::S10b420);
    assert_eq!(weights.weighted(stream, 1000), Ok(1666));
    stream.tools = stream.tools.with(Tools::SUPER64);
    assert_eq!(weights.weighted(stream, 1000), Ok(2083));
    stream.pixel = Pixel::P010;
    assert_eq!(weights.weighted(stream, 1000), Ok(1666));
    stream.tools = stream.tools.with(Tools::YUV422);
    assert_eq!(weights.weighted(stream, 1000), Ok(1785));
    stream.pixel = Pixel::Yuv420;
    assert_eq!(weights.weighted(stream, 1000), Ok(1562));
    stream.tools = stream.tools.with(Tools::TILES).with(Tools::MBAFF);
    assert_eq!(weights.weighted(stream, 1000), Ok(3470));
    let av1 = decoder(Codec::Av1, Pixel::Sbwc10);
    assert_eq!(weights.weighted(av1, 1000), Ok(1481));
    let legacy = decoder(Codec::Mpeg2, Pixel::Yuv420);
    assert_eq!(weights.weighted(legacy, 1000), Ok(4000));
    assert_eq!(legacy.key().mode, Mode::decoder(Codec::Mpeg4));
    assert_eq!(
        decoder(Codec::H264Mvc, Pixel::Nv12).key().mode,
        Mode::decoder(Codec::H264)
    );
    assert_eq!(
        decoder(Codec::Bpg, Pixel::P010).key().mode,
        Mode::decoder(Codec::Hevc)
    );
}
#[test]
fn persistent_encoder_timing_and_b_layers_follow_picture_controls() {
    use exynos_mfc::{Changes, encoder::Control};
    let mut enc = encoder();
    enc.layers.count = 1;
    enc.layers.maximum = Some(3);
    enc.layers.predictive = false;
    let mut raw = Workload::encoder(&enc).unwrap();
    raw.update(Measurement {
        milli_fps: 30000,
        kibps: 12,
    });
    let mut changes = Changes {
        rate: Some(rate(60)),
        bitrate: Some(2049),
        layers: Some((3, [0; 7])),
        ..Changes::default()
    };
    assert_eq!(raw.changed(&enc, &changes), Err(Invalid::Parameters.into()));
    enc.target.control = Control::Constant;
    let next = raw.changed(&enc, &changes).unwrap();
    assert_eq!(next.milli_fps, 60000);
    assert_eq!(next.kibps, 2);
    assert!(!next.measured);
    assert!(next.tools.contains(Tools::B_FRAMES));
    changes = Changes {
        layers: Some((1, [0; 7])),
        ..Changes::default()
    };
    let reverted = next.changed(&enc, &changes).unwrap();
    assert_eq!(reverted.tools, raw.tools);
    assert_eq!(reverted.milli_fps, next.milli_fps);
    enc.gop.b = 1;
    assert_eq!(next.changed(&enc, &changes).unwrap().tools, next.tools);
    changes.layers = Some((4, [0; 7]));
    assert_eq!(
        next.changed(&enc, &changes),
        Err(Invalid::Parameters.into())
    );
    let dec = decoder(Codec::Hevc, Pixel::Nv12);
    assert_eq!(dec.changed(&enc, &changes), Err(Invalid::Operation.into()));
}
#[test]
fn hierarchical_b_frames_multiple_references_and_compressed_recon() {
    let weights = Weights {
        b_frames: 40,
        references: 50,
        gpb: 80,
        ..Weights::UNIT
    };
    let mut enc = encoder();
    enc.coding = Coding::Hevc(Hevc {
        general_pb: true,
        ..Hevc::default()
    });
    let weighted = |e: &Encoder| {
        weights
            .weighted(Workload::encoder(e).unwrap(), 1000)
            .unwrap()
    };
    assert_eq!(weighted(&enc), 1250);
    enc.two_references = true;
    assert_eq!(weighted(&enc), 2000);
    enc.gop.b = 1;
    assert_eq!(weighted(&enc), 2500);
    enc.gop.b = 0;
    enc.layers.predictive = false;
    enc.layers.count = 2;
    assert_eq!(weighted(&enc), 2500);
    enc.compressed = true;
    assert_eq!(
        Workload::encoder(&enc).unwrap().key().compression,
        Compression::References
    );
    enc.format = Format::new(Pixel::Sbwc8, 16);
    assert_eq!(
        Workload::encoder(&enc).unwrap().key().compression,
        Compression::Sbwc
    );
    enc.coding = Coding::Avc(Avc::default());
    enc.layers.predictive = true;
    assert_eq!(weighted(&enc), 2000);
}
#[test]
fn bts_profile_uhd_ceiling_rgb_and_minimum() {
    let mut stream = decoder(Codec::Hevc, Pixel::P010);
    stream.size = size(3840, 2160);
    let row = Reference {
        key: stream.key(),
        peak: 11000,
        read: 6000,
        write: 7000,
    };
    assert_eq!(
        row.traffic(stream),
        Ok(Traffic::kbps(180_000, 210_000, 330_000, 0))
    );
    stream.milli_fps = 480_000;
    assert_eq!(
        row.traffic(stream),
        Ok(Traffic::kbps(720_000, 840_000, 1_320_000, 0))
    );
    stream.size = size(1, 1);
    stream.milli_fps = 1000;
    assert_eq!(row.traffic(stream), Ok(Traffic::kbps(1, 1, 1, 0)));
    let mut enc = encoder();
    enc.format = Format::new(Pixel::Argb32, 16);
    let work = Workload::encoder(&enc).unwrap();
    assert_eq!(row.traffic(work), Err(Invalid::Qos.into()));
    let rgb = Reference {
        key: work.key(),
        peak: 32400,
        read: 32400,
        write: 32400,
    };
    let value = 36_000 + 18_000;
    assert_eq!(rgb.traffic(work), Ok(Traffic::kbps(value, value, value, 0)));
}
#[test]
fn mixed_table_bitrate_floor_and_overhead_thresholds() {
    let policy = Policy::new(DATA).unwrap();
    assert_eq!(policy.bitrate_floor(0), 100_000);
    assert_eq!(policy.bitrate_floor(40_000), 100_000);
    assert_eq!(policy.bitrate_floor(40_001), 200_000);
    assert_eq!(policy.bitrate_floor(132_000), 333_000);
    assert_eq!(policy.bitrate_floor(132_001), 500_000);
    assert_eq!(policy.bitrate_floor(u64::MAX), 500_000);
    assert_eq!(policy.plan([]), Ok(Plan::default()));
    let enc = Workload::encoder(&encoder()).unwrap();
    let dec = decoder(Codec::Vp9, Pixel::Nv12);
    let single = policy.plan([enc]).unwrap();
    assert_eq!(single.vote.mfc, 300_000);
    assert_eq!(single.blocks, 36_000_000_000u64 / 970_000);
    let mixed = policy.plan([dec, enc]).unwrap();
    assert_eq!(mixed.vote.mfc, 200_000);
    assert_eq!(mixed.blocks, 45_000_000_000u64 / 940_000);
    let mut limited = dec;
    limited.update(Measurement {
        milli_fps: 30_000,
        kibps: 25_000,
    });
    let measured = policy.plan([limited]).unwrap();
    assert_eq!(measured.demand.kibps, 100_000);
    assert_eq!(measured.vote.mfc, 333_000);
    limited.mode = Mode::decoder(Codec::H264);
    assert_eq!(policy.demand(limited).unwrap().kibps, 25_000);
    limited.milli_fps = 480_000;
    let saturated = policy.plan([limited; 3]).unwrap();
    assert!(saturated.overloaded);
    assert_eq!(saturated.row, Some(2));
    assert_eq!(saturated.blocks, u64::from(DATA.maximum));
}
#[test]
fn threshold_equality_stays_on_lower_step() {
    let work = decoder(Codec::H264, Pixel::Nv12);
    let threshold = (9_000_000_000u64 / 970_000) as u32;
    for (cut, selected) in [(threshold, 0), (threshold - 1, 1)] {
        let table = [
            SMALL,
            Row {
                threshold: cut,
                ..MEDIUM
            },
        ];
        let policy = Policy::new(Calibration {
            mixed: &table,
            ..DATA
        })
        .unwrap();
        assert_eq!(policy.plan([work]).unwrap().row, Some(selected));
    }
}
#[test]
fn reject_invalid_calibration_and_overflow() {
    for data in [
        Calibration { maximum: 0, ..DATA },
        Calibration {
            kibps: [10, 0],
            ..DATA
        },
        Calibration {
            kibps: [1, 10],
            ..DATA
        },
        Calibration { mixed: &[], ..DATA },
        Calibration {
            encoding: &[MEDIUM],
            ..DATA
        },
        Calibration {
            mixed: &[SMALL, SMALL],
            ..DATA
        },
        Calibration {
            frequencies: &[1, 1],
            ..DATA
        },
        Calibration {
            weights: Weights {
                vpx: 0,
                ..Weights::UNIT
            },
            ..DATA
        },
    ] {
        assert_eq!(Policy::new(data).err(), Some(Invalid::Qos.into()));
    }
    let stream = decoder(Codec::Av1, Pixel::P010);
    let entry = Reference {
        key: stream.key(),
        peak: 3,
        read: 2,
        write: 1,
    };
    let rows = [entry, entry];
    assert_eq!(
        Policy::new(Calibration {
            references: Some(&rows),
            ..DATA
        })
        .err(),
        Some(Invalid::Qos.into())
    );
    let policy = Policy::new(Calibration {
        references: Some(&[]),
        ..DATA
    })
    .unwrap();
    assert_eq!(policy.plan([stream]), Err(Invalid::Qos.into()));
    let large = Demand {
        raw: u64::MAX,
        ..Demand::default()
    };
    assert_eq!(large.combine(large), Err(Invalid::Overflow.into()));
    let mut excess = stream;
    excess.size = size(u16::MAX, u16::MAX);
    excess.milli_fps = u64::MAX;
    assert_eq!(excess.blocks(), Err(Invalid::Overflow.into()));
    assert_eq!(
        Weights {
            vpx: 1,
            ..Weights::UNIT
        }
        .weighted(stream, u64::MAX),
        Err(Invalid::Overflow.into())
    );
}
const HIGH: Vote = Vote {
    mfc: 400_000,
    internal: 350_000,
    memory: 600_000,
    scenario: Some(3),
    traffic: Traffic::kbps(3000, 2000, 4000, 0),
};
fn up() -> [Step; 5] {
    [
        Step::Clock(Clock::Memory, RateVote::from_khz(HIGH.memory)),
        Step::Clock(Clock::Internal, RateVote::from_khz(HIGH.internal)),
        Step::Bandwidth(HIGH.traffic),
        Step::Scenario(HIGH.scenario),
        Step::Clock(Clock::Mfc, RateVote::from_khz(HIGH.mfc)),
    ]
}
#[test]
fn vote_order_cancellation_and_failed_recovery() {
    let host = sim();
    let mut state = Governor::new();
    let mut p = Performance::default();
    p.ceiling = Some(370_000);
    assert_eq!(host.run(state.apply(&mut p, &host, HIGH)), Ok(370_000));
    assert_eq!(p.changes, up());
    host.run(state.apply(&mut p, &host, HIGH)).unwrap();
    assert_eq!(p.changes, up());
    p.traffic.delay = us(40);
    assert!(host.run_within(us(5), state.stop(&mut p, &host)).is_none());
    assert_eq!(state.vote(), HIGH);
    assert_eq!(state.pending(), Some(Vote::OFF));
    assert_eq!(
        host.run(state.apply(&mut p, &host, HIGH)),
        Err(Invalid::Busy.into())
    );
    p.traffic.delay = us(0);
    p.failure = Some((up()[0], Kind::Device));
    assert_eq!(
        host.run(state.restore(&mut p, &host)),
        Err(Fault::Resource(Kind::Device).into())
    );
    assert_eq!(state.pending(), Some(Vote::OFF));
    assert_eq!(host.run(state.restore(&mut p, &host)), Ok(370_000));
    assert!(p.changes.ends_with(&up()));
    host.run(state.stop(&mut p, &host)).unwrap();
    assert_eq!(state.vote(), Vote::OFF);
    assert_eq!(state.running_khz(), 0);
    assert_eq!(p.scenario, None);
    assert!(p.changes.ends_with(&[
        Step::Clock(Clock::Mfc, RateVote::Off),
        Step::Bandwidth(Traffic::OFF),
        Step::Scenario(None),
        Step::Clock(Clock::Internal, RateVote::Off),
        Step::Clock(Clock::Memory, RateVote::Off)
    ]));
}
#[test]
fn every_partial_vote_restores_the_committed_plan() {
    let host = sim();
    for step in up() {
        let mut state = Governor::new();
        let mut p = Performance::default();
        p.failure = Some((step, Kind::Timeout));
        assert_eq!(
            host.run(state.apply(&mut p, &host, HIGH)),
            Err(Fault::Resource(Kind::Timeout).into())
        );
        assert_eq!(state.vote(), Vote::OFF);
        assert_eq!(state.pending(), Some(HIGH));
        assert_eq!(host.run(state.restore(&mut p, &host)), Ok(0));
        assert_eq!(state.pending(), None);
        assert_eq!(p.scenario, None);
        assert_eq!(p.traffic.accepted.last(), Some(&Traffic::OFF));
    }
    let mut state = Governor::new();
    let mut p = Performance::default();
    p.readback = Some(Kind::Gone);
    assert_eq!(host.run(state.apply(&mut p, &host, HIGH)), Err(Error::Gone));
    p.readback = None;
    host.run(state.restore(&mut p, &host)).unwrap();
    assert_eq!(state.vote(), Vote::OFF);
}
proptest! {
    #[test]
    fn exact_fractional_block_rate(width in 1u16..=8192,height in 1u16..=8192,fps in 1u32..=480,frac in 0u64..1000){
        let mut load=decoder(Codec::H264,Pixel::Nv12);
        load.size=size(width,height);
        load.milli_fps=u64::from(fps)*1000+frac;
        let expected=u64::from(width.div_ceil(16))*u64::from(height.div_ceil(16))*u64::from(fps);
        prop_assert_eq!(load.blocks(),Ok(expected));
        let p=Policy::new(DATA).unwrap();
        let plan=p.plan([load]).unwrap();
        let index=plan.row.unwrap();
        let t=DATA.mixed[index];
        let expected=expected*1_000_000/(1_000_000-u64::from(fps)*(u64::from(t.firmware_us)+500));
        prop_assert_eq!(plan.blocks,expected);
        prop_assert_eq!(plan.overloaded,expected>u64::from(DATA.maximum));
    }
}

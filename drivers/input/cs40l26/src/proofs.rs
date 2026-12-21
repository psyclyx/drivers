//! Limits, addressing, event queue, fixed point and waveform proofs.
use crate::{
    Limits, Wave,
    effects::{Sine, normalize},
    irq::Queue,
    wire::{self, Brownout, Rail},
    wseq::Op,
};
#[kani::proof]
fn load_codes() {
    let limits = Limits {
        boost_uv: kani::any(),
        peak_ua: kani::any(),
        clip_uv: kani::any(),
        dcm: kani::any(),
        explicit: kani::any(),
    };
    if let Some(code) = limits.codes() {
        let boost = 2_500_000 + 50_000 * u32::from(code.boost);
        let peak = 800_000 + 50_000 * u32::from(code.peak);
        let clip = 250_000 * u32::from(code.clip);
        assert!(code.boost <= 170 && code.peak <= 80 && code.clip >= 1 && code.clip <= 44);
        assert!(boost <= limits.boost_uv && limits.boost_uv - boost < 50_000);
        assert!(peak <= limits.peak_ua && limits.peak_ua - peak < 50_000);
        assert!(clip <= limits.clip_uv && limits.clip_uv - clip < 250_000);
    }
}
#[kani::proof]
fn response() {
    let b = Brownout {
        threshold_uv: kani::any(),
        max_db: kani::any(),
        step: kani::any(),
        attack: kani::any(),
        wait: kani::any(),
        release: kani::any(),
    };
    let rail = if kani::any() { Rail::Vp } else { Rail::Vbst };
    if let Some(v) = b.encode(rail) {
        let threshold = v & 255;
        assert!(threshold >= 2 && threshold <= if rail == Rail::Vp { 31 } else { 63 });
        assert_eq!((v >> 8) & 15, u32::from(b.max_db));
        assert_eq!((v >> 12) & 7, u32::from(b.step));
        assert_eq!((v >> 16) & 7, u32::from(b.attack));
        assert_eq!((v >> 19) & 3, u32::from(b.wait));
        assert_eq!(v >> 21, u32::from(b.release));
    }
}
#[kani::proof]
fn waveform() {
    let i: u8 = kani::any();
    let v = match kani::any::<u8>() & 3 {
        0 => Wave::Open(i),
        1 => Wave::Rom(i),
        2 => Wave::Buzz(i),
        _ => Wave::Ram(i),
    };
    if let Some(cmd) = v.command() {
        let mapping = v.mapping().unwrap();
        assert_eq!(cmd >> 24, 1);
        assert_eq!(cmd & 255, mapping & 255);
        assert_eq!(mapping & 0x1_0000 != 0, matches!(v, Wave::Open(_)));
        assert_eq!(mapping & 0x100 == 0, matches!(v, Wave::Rom(_)));
    }
    let sine = Sine {
        duration_ms: kani::any(),
        period_ms: kani::any(),
        level: kani::any(),
    };
    if let Some([ticks, hz, level]) = sine.codes() {
        assert!(hz >= 100 && hz <= 250 && level <= 255);
        assert!(
            4 * ticks >= u32::from(sine.duration_ms) && 4 * ticks < u32::from(sine.duration_ms) + 4
        );
    }
}
#[kani::proof]
fn pm_and_fixed_point() {
    let standby: bool = kani::any();
    let ms: u16 = kani::any();
    if let Some(t) = wire::ticks(ms, standby) {
        assert!(t <= 327_680 && (!standby || t >= 3276));
        assert!(t * 1000 <= 32_768 * u32::from(ms) && 32_768 * u32::from(ms) - t * 1000 < 1000);
    }
    let raw: u32 = kani::any();
    let rate: u32 = kani::any();
    if let Some(v) = normalize(raw, rate) {
        assert_eq!(u64::from(v), u64::from(raw) * 512 / u64::from(rate));
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn event_ring() {
    let words: [u32; 4] = kani::any();
    if let Ok(Some(q)) = Queue::parse(words) {
        let [base, len, write, read] = words;
        let end = base + 4 * len;
        assert!(q.read == read && read != write);
        assert!(base <= write && write < end && base <= read && read < end);
        assert!(base <= q.next && q.next < end);
        assert!(q.next == read + 4 || (q.next == base && read + 4 == end));
        assert_eq!((q.next | read | write | base) & 3, 0);
        assert_eq!(q.more, q.next != write);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn sequencer() {
    let reg: u32 = kani::any();
    let value: u32 = kani::any();
    let op = match kani::any::<u8>() & 3 {
        0 => Op::Full(reg, value),
        1 => Op::Short(reg as u8, value),
        2 => Op::Low(reg, value as u16),
        _ => Op::High(reg, value as u16),
    };
    let mut dst = [255; 12];
    if let Ok(n) = op.encode(&mut dst) {
        assert!(n == 8 || n == 12);
        assert!(dst[0] == 0 && dst[4] == 0 && (n == 8 || dst[8] == 0));
        assert_eq!(Op::decode(&dst[..n]), Ok(op));
        assert!(Op::decode(&dst[..n - 1]).is_err());
    }
}

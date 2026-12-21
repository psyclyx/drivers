//! Public ULD readiness, output lengths and compact frame bounds.
use super::{Fields, Frame, Grid, Layout, Motion, TargetStatus, identity, ready};

#[kani::proof]
fn range_status_and_motion() {
    let code: u8 = kani::any();
    let status = TargetStatus::from_raw(code);
    assert_eq!(
        status.map(|s| s as u8),
        (code <= 13 || code == 255).then_some(code)
    );
    let raw: [u8; 140] = kani::any();
    let motion = Motion(&raw);
    assert_eq!(
        motion.global()[1].to_be_bytes(),
        [raw[4], raw[5], raw[6], raw[7]]
    );
    assert_eq!(
        (motion.status(), motion.detected(), motion.aggregates()),
        (raw[11], raw[10], raw[9])
    );
    let i: usize = kani::any();
    let level = motion.level(i);
    assert_eq!(level.is_some(), i < 32);
    if let Some(value) = level {
        let p = 12 + 4 * i;
        assert_eq!(
            value.to_be_bytes(),
            [raw[p], raw[p + 1], raw[p + 2], raw[p + 3]]
        );
    }
}

#[kani::proof]
fn range_identity_and_ready() {
    let id: u8 = kani::any();
    let revision: u8 = kani::any();
    assert_eq!(
        identity(u32::from(id), u32::from(revision)).is_ok(),
        id == 0xf0 && revision == 12
    );
    let word: u32 = kani::any();
    let previous: Option<u8> = kani::any();
    let result = ready(word, previous);
    if let Ok(Some(stream)) = result {
        assert!(stream != 255 && Some(stream) != previous);
        assert!(word >> 24 == u32::from(stream));
        assert!(word & 0x00ff_0590 == 0x0005_0510);
    }
    if word & 128 != 0 {
        assert!(result.is_err());
    }
}

#[kani::proof]
#[kani::unwind(13)]
fn range_result_bounds() {
    let grid = if kani::any() { Grid::Four } else { Grid::Eight };
    let n: u8 = kani::any();
    let fields = Fields(kani::any());
    let result = Layout::new(grid, n, fields);
    assert_eq!(result.is_ok(), n > 0 && n <= 4 && fields.0 & !0x0ad8 == 0);
    if let Ok(layout) = result {
        let bytes = layout.bytes();
        assert!(bytes >= 128 && bytes <= 3364 && bytes % 4 == 0);
        assert!(bytes >= 64 + layout.zones() * (1 + 3 * usize::from(n)));
    }
}

#[kani::proof]
#[kani::unwind(18)]
fn range_compact_decoder() {
    let layout = Layout::new(Grid::Four, 1, Fields::NONE).unwrap();
    let bytes: [u8; 128] = kani::any();
    let zone: usize = kani::any();
    let slot: usize = kani::any();
    if let Ok(frame) = Frame::parse(layout, &bytes) {
        assert_eq!(frame.stream_count(), bytes[0]);
        assert_eq!(frame.id().to_le_bytes(), [bytes[126], bytes[127]]);
        assert_eq!(frame.zone(zone).is_some(), zone < 16);
        if let Some(hit) = frame.hit(zone, slot) {
            assert!(zone < 16 && slot == 0);
            assert!(hit.signal_q11.is_none() && hit.sigma_q7.is_none());
            let offset = 64 + ((zone * 2) ^ 2);
            assert_eq!(
                hit.distance_q2.to_be_bytes(),
                [bytes[offset], bytes[offset + 1]]
            );
        }
    }
}

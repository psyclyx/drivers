//! Checked intervals and chip cell bounds.
use crate::wire::{holi, range};
#[kani::proof]
fn checked_range() {
    let span: u32 = kani::any();
    let offset: u32 = kani::any();
    let len: usize = kani::any();
    if let Some(r) = range(span, offset, len) {
        assert_eq!(r.end - r.start, len);
        assert!(r.end <= span as usize);
    } else {
        assert!(len > span as usize || offset as usize > span as usize - len);
    }
}
#[kani::proof]
#[kani::unwind(7)]
fn cells() {
    for cell in [
        holi::ADSP_VARIANT,
        holi::GPU_SPEED_BIN,
        holi::GPU_GAMING_BIN,
        holi::FEAT_CONF8,
        holi::FEAT_CONF9,
        holi::QUSB_HSTX,
    ] {
        assert!(range(holi::SPAN, cell.offset(), cell.size()).is_some());
    }
}

#[kani::proof]
fn oem_words() {
    use crate::oem::{Binding, Stage, Words};
    let span: u32 = kani::any();
    let config: u32 = kani::any();
    let anti: u32 = kani::any();
    let w = Words { config, anti };
    let end = u64::from(config.max(anti)) + 4;
    assert_eq!(
        w.valid(span),
        config != anti && (config | anti) & 3 == 0 && end <= u64::from(span)
    );
    let stage = Stage::decode(config, anti);
    assert_eq!(stage == Stage::Off, config == 0);
    assert_eq!(stage == Stage::Two, config != 0 && anti != 0);
    assert_eq!(stage.binding(None) == Binding::Unknown, stage != Stage::Two);
    let enabled: bool = kani::any();
    assert_eq!(
        stage.binding(Some(enabled)) == Binding::Off,
        stage == Stage::Two && !enabled
    );
}

//! Pure register packing, admission and geometry invariants.
use super::*;

#[kani::proof]
fn luma_and_tiles() {
    let width = kani::any::<u32>();
    let height = kani::any::<u32>();
    let result = Layout::new(width, height);
    assert_eq!(
        result.is_ok(),
        (16..=2047).contains(&width) && (16..=2047).contains(&height)
    );
    if let Ok(l) = result {
        assert!(l.luma.pitch >= width && l.luma.pitch < width + 16);
        assert_eq!(l.luma.pitch % 16, 0);
        assert_eq!(l.luma.rows, height);
        assert_eq!(l.vectors.rows, l.sad.rows);
        assert_eq!(l.vectors.pitch, 2 * l.sad.pitch);
        assert!(l.vectors.pitch * 2 >= width && l.vectors.pitch * 2 < width + 8);
        assert!(l.vectors.rows * 4 >= height && l.vectors.rows * 4 < height + 4);
        assert!(8 * l.history.pitch >= width && 8 * l.history.pitch < width + 16);
        assert!(l.history.rows * 16 >= height && l.history.rows * 16 < height + 16);
        assert!(l.history.rows <= 128 && l.history.pitch <= 256 && l.history.bytes <= 32768);
        assert!(l.history.last() <= 256 * 127);
    }
}

#[kani::proof]
fn vector_index() {
    let pitch = kani::any();
    let rows = kani::any();
    let col = kani::any();
    let row = kani::any();
    let plane = Plane {
        pitch,
        rows,
        bytes: kani::any(),
    };
    let layout = Layout {
        luma: plane,
        vectors: plane,
        sad: plane,
        history: plane,
    };
    let actual = layout.vector_offset(col, row);
    if let Some(offset) = actual {
        assert!(col * 4 + 4 <= pitch);
        assert!(row < rows);
        assert_eq!(offset, row * pitch + col * 4);
        assert!(offset + 4 <= plane.bytes);
    } else if pitch <= 1024 && rows <= 512 && plane.bytes >= 1024 * 512 {
        assert!(col >= pitch / 4 || row >= rows);
    }
}

#[kani::proof]
fn vector_lanes() {
    let x = kani::any::<i16>();
    let y = kani::any::<i16>();
    let [a, b] = x.to_le_bytes();
    let [c, d] = y.to_le_bytes();
    assert_eq!(Vector::from_bytes([a, b, c, d]), Vector { x, y });
}

#[kani::proof]
fn aperture_and_faults() {
    let set = kani::any();
    let bank = Bank::from_raw(set);
    assert_eq!(bank.is_some(), set < 4);
    if let Some(b) = bank {
        assert_eq!(b as u32, set);
        let offset = kani::any::<usize>();
        kani::assume(offset < regs::BANK);
        let target = b.reg(hw::Reg::new(offset)).offset;
        assert_eq!(target / regs::BANK, set as usize);
        assert_eq!(target % regs::BANK, offset);
        assert!(target < regs::DIRECT);
    }
    let flags = Events(kani::any());
    assert_eq!(flags.intersects(Events::FATAL), flags.0 & 0xce18 != 0);
}

#[kani::proof]
#[kani::unwind(7)]
fn arbitration() {
    let mut ids = [0_u32; 6];
    for id in &mut ids {
        *id = kani::any::<u32>() & 31;
    }
    let slots = program::slots(ids);
    assert_eq!(slots >> 30, 0);
    for (i, id) in ids.into_iter().enumerate() {
        assert_eq!((slots >> (i * 5)) & 31, id);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn search_parameters() {
    let tuning = Tuning {
        search: kani::any(),
        weights: kani::any(),
        noise: kani::any(),
        metrics: Metrics(kani::any()),
        forward_only: kani::any(),
    };
    let [x, y] = tuning.search;
    let [ct, ad, sad, zsad] = tuning.weights;
    let flags = tuning.metrics.0;
    let enabled = ((flags & 4 != 0) && ct > 0)
        || ((flags & 1 != 0) && ad > 0)
        || ((flags & 2 != 0) && sad > 0)
        || ((flags & 8 != 0) && zsad > 0);
    assert_eq!(
        tuning.validate().is_ok(),
        enabled
            && flags <= 15
            && ct <= 15
            && ad <= 15
            && sad <= 15
            && zsad <= 15
            && tuning.noise <= 127
            && (16..=128).contains(&x)
            && (16..=128).contains(&y)
    );
    if tuning.validate().is_ok() {
        let value = tuning.weight();
        assert_eq!(value >> 16, u32::from(tuning.noise));
        for (i, v) in tuning.weights.into_iter().enumerate() {
            assert_eq!((value >> (4 * i)) & 15, u32::from(v));
        }
        assert_eq!(tuning.radius().to_le_bytes(), [x, y, 0, 0]);
    }
}

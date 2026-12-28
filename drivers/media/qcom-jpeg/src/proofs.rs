//! Register rows and program checks.
use crate::{Block, Program};

fn block() -> Block {
    if kani::any() {
        Block::Encoder
    } else {
        Block::Dma
    }
}
/// Every control register is reserved and the status bits are distinct.
#[kani::proof]
fn rows_are_consistent() {
    let b = block();
    let row = b.row();
    for r in [
        row.version,
        row.reset,
        row.command,
        row.mask,
        row.clear,
        row.status,
    ] {
        assert!(b.reserved(r.offset as u32));
    }
    let bits = [row.done, row.reset_done, row.stop_done];
    let (i, j): (usize, usize) = (kani::any(), kani::any());
    kani::assume(i < 3 && j < 3 && i != j);
    assert!(bits[i].is_power_of_two() && bits[i] & bits[j] == 0);
    assert_eq!(bits[i] & row.errors, 0);
    assert_eq!(bits[i] & row.running, bits[i]);
}
/// An accepted program stays in the window and off the control registers.
#[kani::proof]
fn programs_are_checked() {
    let b = block();
    let writes: [[u32; 2]; 2] = kani::any();
    if Program::new(b, &writes).is_ok() {
        for [offset, _] in writes {
            assert!(offset < 0x1000 && offset % 4 == 0 && !b.reserved(offset));
        }
    }
}
/// The command list of an accepted program always has its promised size.
#[kani::proof]
#[kani::unwind(6)]
fn commands_fit() {
    let writes: [[u32; 2]; 2] = kani::any();
    let base: u32 = kani::any();
    let mut out = [0; 6];
    if let Ok(p) = Program::new(block(), &writes)
        && base < 1 << 24
        && base % 4 == 0
    {
        assert_eq!(p.commands(base, &mut out).unwrap(), p.words());
        assert!(p.commands(base, &mut out[..5]).is_err());
    }
}

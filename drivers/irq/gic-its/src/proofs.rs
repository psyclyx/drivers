//! Kani proofs of the commands and the table layout.
use crate::wire::{Command, PageSize, layout};

fn command() -> Command {
    let (device, event, lpi): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    let collection: u16 = kani::any();
    let valid: bool = kani::any();
    let address: u64 = kani::any();
    let target = address & 0x000f_ffff_ffff_0000;
    match kani::any::<u8>() % 10 {
        0 => {
            let bits: u8 = kani::any();
            kani::assume(bits >= 1 && bits <= 32);
            Command::MapDevice {
                device,
                bits,
                itt: address & 0x000f_ffff_ffff_ff00,
                valid,
            }
        }
        1 => Command::MapCollection {
            collection,
            target,
            valid,
        },
        2 => Command::MapEvent {
            device,
            event,
            lpi,
            collection,
        },
        3 => Command::Move {
            device,
            event,
            collection,
        },
        4 => Command::Discard { device, event },
        5 => Command::Invalidate { device, event },
        6 => Command::InvalidateAll { collection },
        7 => Command::Trigger { device, event },
        8 => Command::Clear { device, event },
        _ => Command::Sync { target },
    }
}

/// Every command comes back from its words.
#[kani::proof]
fn commands_round_trip() {
    let c = command();
    assert!(Command::decode(c.encode()) == Some(c));
}

/// A table fits its register, and every number it claims has an entry.
#[kani::proof]
fn tables_hold_what_they_claim() {
    let bits: u32 = kani::any();
    kani::assume(bits >= 1 && bits <= 32);
    // The entry sizes of real parts are powers of two; Linux rounds others.
    let shift: u32 = kani::any();
    kani::assume(shift <= 5);
    let page = PageSize::ALL[kani::any::<usize>() % 3];
    let l = layout(bits, 1 << shift, page, kani::any());
    assert!(l.bytes >= page.bytes() && l.bytes <= 256 * page.bytes());
    assert!(l.bytes % page.bytes() == 0);
    assert!(l.ids >= 1 && l.ids <= 1 << bits);
    let last = l.ids - 1;
    let entry = if l.indirect { 8 } else { 1 << shift };
    assert!((last / l.covers + 1) * entry <= l.bytes);
    // Inside of a second level page.
    assert!(!l.indirect || (last % l.covers + 1) << shift <= page.bytes());
}

/// Adding as many commands as `free` allows never makes a full queue look
/// empty.
#[kani::proof]
fn a_queue_never_overruns() {
    const N: u32 = 2048;
    let (read, write, add): (u32, u32, u32) = (kani::any(), kani::any(), kani::any());
    kani::assume(read < N && write < N);
    let free = crate::ctrl::free(read, write);
    assert!(free < N);
    kani::assume(add <= free);
    let after = (write + add) % N;
    assert!(crate::ctrl::free(read, after) == free - add);
    assert!(add == 0 || after != read);
}

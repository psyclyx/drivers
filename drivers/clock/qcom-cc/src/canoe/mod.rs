//! Canoe (SM8850) clock controllers. The tables are extracted from the
//! vendor sources each file names. See the README for how they were
//! checked against them.
use crate::tree::{
    Branch, Descriptor, Divider, Frequency, Halt, Kind, Layout, Limits, Memory, Mode, Mux, Pll,
    Poke, Post, Profile, Root, Selector,
};
pub mod cambistmclkcc;
pub mod camcc;
pub mod dispcc;
pub mod dispcc_mx;
pub mod evacc;
pub mod gcc;
pub mod gpucc;
pub mod tcsrcc;
pub mod videocc;
macro_rules! clock {
    ($id:ident,$limits:expr,$kind:expr) => {
        crate::tree::Descriptor {
            id: $id,
            name: stringify!($id),
            limits: $limits,
            kind: $kind,
        }
    };
}
use clock;
/// A number the binding header skips.
const fn hole(id: u16) -> Descriptor {
    Descriptor {
        id,
        name: "",
        limits: Limits::NONE,
        kind: Kind::Unused,
    }
}
const fn pll(base: usize, vote: Option<u8>, layout: Layout, variable: bool, nominal: u32) -> Kind {
    Kind::Pll(Pll {
        base,
        vote,
        layout,
        variable,
        nominal,
        init: None,
    })
}
/// Even outputs divide by two in bits 13:10, odd ones by three in 17:14.
const fn post(parent: u16, div: u8) -> Kind {
    Kind::Post(Post {
        parent,
        div,
        shift: Some(if div == 2 { 10 } else { 14 }),
        width: 4,
    })
}
const fn divider(offset: usize, parent: u16, read_only: bool) -> Kind {
    Kind::Divider(Divider {
        offset,
        parent,
        width: 4,
        read_only,
    })
}
const fn selector(slot: u8, offset: usize, mux: &'static [Mux]) -> Kind {
    Kind::Mux(Selector { slot, offset, mux })
}
#[allow(clippy::too_many_arguments)]
const fn root(
    slot: u8,
    cmd: usize,
    mnd: u8,
    safe: bool,
    dfs: bool,
    mux: &'static [Mux],
    mode: Mode,
    rates: &'static [Frequency],
) -> Kind {
    Kind::Root(Root {
        slot,
        cmd,
        mnd,
        safe,
        dfs,
        propagate: true,
        mux,
        mode,
        rates,
    })
}
/// A gate in its own control word.
const fn gate(offset: usize, check: Halt, hwcg: bool, parent: Option<u16>) -> Kind {
    vote(offset, 0, offset, check, hwcg, parent)
}
/// A gate voted for in a shared word.
const fn vote(
    offset: usize,
    bit: u8,
    halt: usize,
    check: Halt,
    hwcg: bool,
    parent: Option<u16>,
) -> Kind {
    Kind::Branch(Branch {
        offset,
        bit,
        halt,
        check,
        hwcg,
        critical: false,
        parent,
    })
}

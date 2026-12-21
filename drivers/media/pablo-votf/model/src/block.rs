//! Independent aperture decoder. The absolute bases follow the five
//! per-module SFR tables in `pablo-votf-reg.h`.
use crate::{Faults, Model};
use hw::Instant;
use pablo_votf::{Module, regs::APERTURE};

fn bases(module: Module, tx: bool) -> &'static [usize] {
    match (module, tx) {
        (Module::Agent6x4, true) => &[0x200, 0x230, 0x260, 0x290, 0x2c0, 0x300],
        (Module::Agent6x4, false) => &[0x100, 0x138, 0x170, 0x1a8],
        (Module::Server0x4, true) => &[],
        (Module::Server0x4, false) => &[0x100, 0x12c, 0x158, 0x184],
        (Module::Server2x2, true) => &[0x100, 0x11c],
        (Module::Server2x2, false) => &[0x200, 0x22c],
        (Module::Server3x1, true) => &[0x100, 0x11c, 0x138],
        (Module::Server3x1, false) => &[0x200],
        (Module::Server16x16, true) => &[
            0x100, 0x11c, 0x138, 0x154, 0x170, 0x18c, 0x1a8, 0x1c4, 0x1e0, 0x200, 0x21c, 0x238,
            0x254, 0x270, 0x28c, 0x2a8,
        ],
        (Module::Server16x16, false) => &[
            0x300, 0x32c, 0x358, 0x384, 0x3b0, 0x400, 0x42c, 0x458, 0x484, 0x4b0, 0x500, 0x52c,
            0x558, 0x584, 0x5b0, 0x600,
        ],
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct Service {
    pub node: usize,
    pub id: u8,
    pub tx: bool,
    pub base: usize,
    pub bytes: bool,
}
impl Service {
    pub(super) fn busy(self) -> usize {
        self.base
            + match (self.tx, self.bytes) {
                (true, false) => 0x14,
                (false, false) => 0x24,
                (true, true) => 0x2c,
                (false, true) => 0x34,
            }
    }
    pub(super) fn fullness(self) -> Option<usize> {
        Some(
            self.base
                + match (self.tx, self.bytes) {
                    (true, false) => 0x18,
                    (false, false) => return None,
                    (true, true) => 0x28,
                    (false, true) => 0x30,
                },
        )
    }
    pub(super) fn debug(self) -> usize {
        usize::from(self.id) + if self.tx { 0 } else { 16 }
    }
    fn flush(self) -> Option<usize> {
        Some(
            self.base
                + match (self.tx, self.bytes) {
                    (true, false) => 0x10,
                    (false, false) => 0x20,
                    (true, true) => 0x14,
                    (false, true) => return None,
                },
        )
    }
}
#[derive(Clone, Copy)]
pub(super) struct Action {
    pub at: Instant,
    pub register: usize,
    pub port: Option<Service>,
}
pub(super) struct Block {
    kind: Module,
    words: Vec<u32>,
    pub flags: [u16; 32],
    pub actions: Vec<Action>,
}
impl Block {
    pub(super) fn new(kind: Module) -> Self {
        let mut b = Self {
            kind,
            words: vec![0; APERTURE / 4],
            flags: [0; 32],
            actions: Vec::new(),
        };
        b.restore();
        b
    }
    pub(super) fn restore(&mut self) {
        self.words.fill(0);
        self.flags.fill(0);
        for tx in [false, true] {
            for &p in bases(self.kind, tx) {
                self.put(p, 1);
                if !tx && self.kind != Module::Agent6x4 {
                    self.put(p + 4, 2);
                }
            }
        }
        self.actions.clear();
    }
    pub(super) fn enabled(&self) -> bool {
        self.get(0xc) == 1 && self.get(0x10) == 1 && self.get(0x24) == 1 && self.get(0x28) == 1
    }
    pub(super) fn service(&self, node: usize, id: u8, tx: bool) -> Option<Service> {
        let base = *bases(self.kind, tx).get(usize::from(id))?;
        Some(Service {
            node,
            id,
            tx,
            base,
            bytes: self.kind == Module::Agent6x4,
        })
    }
    pub(super) fn flush_port(&self, node: usize, off: usize) -> Option<Service> {
        for tx in [true, false] {
            for id in 0..bases(self.kind, tx).len() {
                let p = self.service(node, id as u8, tx)?;
                if p.flush() == Some(off) {
                    return Some(p);
                }
            }
        }
        None
    }
    pub(super) fn get(&self, off: usize) -> u32 {
        if off == 4 {
            let sel = self.words[0];
            return if sel & 1 == 0 {
                0
            } else {
                u32::from(self.flags[((sel >> 1) & 31) as usize])
            };
        }
        self.words.get(off / 4).copied().unwrap_or(u32::MAX)
    }
    pub(super) fn put(&mut self, off: usize, v: u32) {
        self.words[off / 4] = v;
    }
    pub(super) fn show(&mut self, p: Service, busy: bool, full: u32, state: u16) {
        self.put(p.busy(), u32::from(busy));
        if let Some(off) = p.fullness() {
            self.put(off, full);
        }
        self.flags[p.debug()] = state;
    }
    pub(super) fn take_due(
        &mut self,
        index: usize,
        now: Instant,
        faults: &Faults,
    ) -> Option<Action> {
        let pos = self
            .actions
            .iter()
            .position(|a| a.at <= now && !faults.blocked(index, a.register))?;
        Some(self.actions.swap_remove(pos))
    }
}

impl<const N: usize> Model<N> {
    pub(super) fn reset_core(&mut self, node: usize) {
        let block = &mut self.blocks[node];
        for tx in [false, true] {
            for id in 0..bases(block.kind, tx).len() {
                if let Some(p) = block.service(node, id as u8, tx) {
                    block.show(p, false, 0, 0);
                    if let Some(f) = p.flush() {
                        block.put(f, 0);
                    }
                    if !p.tx && !p.bytes {
                        block.put(p.base + 0x28, 0);
                    }
                }
            }
        }
        block.put(0x1c, 0);
        block.actions.retain(|a| a.port.is_none());
    }
}

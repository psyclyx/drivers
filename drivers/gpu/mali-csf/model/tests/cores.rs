//! What a test puts in the place of tiler and shader cores.
mod common;

use common::*;
use hw::DmaBuffer;
use mali_csf_model::{Cores, Memory, asm};
use std::sync::{Arc, Mutex};

const TILING: u64 = 6 << 56;
const FRAGMENT: u64 = 7 << 56;
/// `DATA_INVALID_FAULT`
const WRONG: u8 = 0x58;

type Seen = Arc<Mutex<Vec<(&'static str, u64)>>>;

/// Adds one to a number for each fragment job, and runs a shader for tiling.
struct Adder {
    seen: Seen,
    refuse: bool,
}
impl Cores for Adder {
    fn begin(&mut self) {
        self.seen.lock().unwrap().push(("begin", 0));
    }
    fn before(&mut self, i: u64, memory: &mut dyn Memory) -> Result<(), u8> {
        let mut word = [0; 4];
        if i >> 56 == 6 {
            let there = memory.fetch(DATA, &mut word);
            self.seen.lock().unwrap().push(("shader", there.into()));
            return Ok(());
        }
        if self.refuse {
            return Err(WRONG);
        }
        assert!(memory.read(DATA, &mut word));
        let new = u32::from_le_bytes(word) + 1;
        assert!(memory.write(DATA, &new.to_le_bytes()));
        self.seen.lock().unwrap().push(("work", new.into()));
        Ok(())
    }
    fn after(&mut self, i: u64) {
        self.seen.lock().unwrap().push(("after", i >> 56));
    }
}

fn run(refuse: bool, code: &[u64]) -> (World, Group, Vec<(&'static str, u64)>) {
    let mut w = booted();
    let mut g = w.group(1);
    w.start(0, &g, START);
    let seen = Seen::default();
    let adder = Adder {
        seen: seen.clone(),
        refuse,
    };
    w.model(|m| m.install(Box::new(adder)));
    g.data.write_u32_le(0, 41);
    g.data.sync_for_device(0, 4);
    let code = asm::bytes(code);
    g.stream.write_bytes(0, &code);
    g.stream.sync_for_device(0, code.len());
    w.submit(
        0,
        &mut g,
        &[
            asm::mov48(0, STREAM),
            asm::mov32(2, code.len() as u32),
            asm::call(0, 2),
        ],
    );
    w.sim.advance(hw::time::us(2000));
    let seen = core::mem::take(&mut *seen.lock().unwrap());
    (w, g, seen)
}

#[test]
fn work_goes_through_the_address_space() {
    let wait = asm::wait(asm::ALL_SCOREBOARDS);
    let (w, g, seen) = run(false, &[FRAGMENT, wait, FRAGMENT, wait]);
    w.drained(&g);
    let all = [
        ("begin", 0),
        ("work", 42),
        ("after", 3),
        ("work", 43),
        ("after", 3),
    ];
    assert_eq!(seen, all);
    w.flush(CLEAN_ALL);
    g.data.sync_for_cpu(0, 4);
    assert_eq!(g.data.read_u32_le(0), 43);
    w.clean();
}

#[test]
fn what_is_no_shader_does_not_run() {
    let (w, _, seen) = run(false, &[asm::mov32(0, 0), TILING, FRAGMENT]);
    assert_eq!(seen, [("begin", 0), ("after", 2), ("shader", 0)]);
    assert_eq!(w.r(MMU_IRQ_RAWSTAT) & 2, 2);
}

#[test]
fn refused_work_is_a_fault_of_the_stream() {
    let (w, g, _) = run(true, &[FRAGMENT]);
    assert_eq!(w.get(World::cs_out(0) + 0x80), u32::from(WRONG));
    assert_eq!(g.data.read_u32_le(0), 41);
}

//! Command database with the bus clock managers of canoe, and one QoS
//! window that is dead unless its clocks and its interconnect run.
#![forbid(unsafe_code)]
use qcom_icc_rpmh::canoe::BCMS;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Conversion factors of a manager, as `(unit, width, domain)`. Invented,
/// but with several managers in one domain and domains out of name order.
pub fn factors(name: &str) -> (u32, u16, u8) {
    match name {
        "ACV" => (1, 1, 4),
        "MC0" => (400_000_000, 4, 4),
        "SH0" | "SH1" => (600_000_000, 32, 2),
        "MM0" | "MM1" => (500_000_000, 32, 1),
        n if n.starts_with("QUP") => (1, 1, 6),
        n if n.starts_with("SN") => (300_000_000, 16, 0),
        _ => (200_000_000, 8, 5),
    }
}
/// Address of a manager.
pub fn address(name: &str) -> u32 {
    let i = BCMS.iter().position(|b| b.name == name).expect("manager");
    0x5_0000 + 4 * i as u32
}
/// A command database with all managers except `missing`. `domain`
/// replaces every clock domain.
pub fn database(missing: &[&str], domain: Option<u8>) -> Vec<u8> {
    let mut names: Vec<_> = BCMS.iter().map(|b| b.name).collect();
    names.sort_unstable();
    names.dedup();
    let aux: Vec<_> = names
        .iter()
        .map(|n| {
            let (unit, width, vcd) = factors(n);
            let mut b = [0; 8];
            b[..4].copy_from_slice(&unit.to_le_bytes());
            b[4..6].copy_from_slice(&width.to_le_bytes());
            b[6] = domain.unwrap_or(vcd);
            b
        })
        .collect();
    let rows: Vec<(&str, u32, &[u8])> = names
        .iter()
        .zip(&aux)
        .filter(|(n, _)| !missing.contains(n))
        .map(|(n, a)| (*n, address(n), &a[..]))
        .collect();
    rpmh_model::database(&rows)
}

/// Value of a register nobody wrote.
pub const RESET: u32 = 0x5a5a_5a5a;
/// QoS registers of one provider.
pub struct Window {
    /// The interconnect and its clocks run.
    pub powered: bool,
    /// This offset ignores writes.
    pub stuck: Option<usize>,
    presence: Presence,
    words: BTreeMap<usize, u32>,
}
impl Window {
    /// An untouched window of `size` bytes.
    pub fn new(size: usize, powered: bool) -> Self {
        Self {
            powered,
            stuck: None,
            presence: Presence::new(size),
            words: BTreeMap::new(),
        }
    }
    /// Register contents.
    pub fn get(&self, offset: usize) -> u32 {
        self.words.get(&offset).copied().unwrap_or(RESET)
    }
    /// Offsets written so far.
    pub fn written(&self) -> Vec<usize> {
        self.words.keys().copied().collect()
    }
}
impl DwordRegs for Window {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if self.powered { self.get(o) } else { u32::MAX }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.powered && self.stuck != Some(o) {
            self.words.insert(o, v);
        }
    }
}
impl Device for Window {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}

//! RPMh endpoint with PMIC regulators behind it. Commands apply one after
//! the other. An LDO that is enabled before its mode or voltage is set
//! can trip its current limit, so the model reports that order.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use qcom_rpmh_regulator::{
    Rail,
    rail::{ENABLE, Kind as RailKind, MODE, VOLTAGE},
    sm8850::RAILS,
};
use rpmh::{Command, Rpmh, Set};

/// Corners of every ARC rail in [`database`].
pub const CORNERS: [u16; 8] = [0, 16, 48, 56, 64, 128, 256, 384];
/// Address of a rail of the phone table.
pub fn address(name: &str) -> u32 {
    let i = RAILS.iter().position(|r| r.name == name).expect("rail");
    let slave = match RAILS[i].kind {
        RailKind::Arc { .. } => 0x3_0000,
        _ => 0x4_0000,
    };
    slave + 0x100 * i as u32
}
/// A command database with all rails of the phone.
pub fn database() -> Vec<u8> {
    let aux: Vec<u8> = CORNERS.into_iter().flat_map(u16::to_le_bytes).collect();
    let rows: Vec<(&str, u32, &[u8])> = RAILS
        .iter()
        .map(|r: &Rail| {
            let arc = matches!(r.kind, RailKind::Arc { .. });
            (r.name, address(r.name), if arc { &aux[..] } else { &[] })
        })
        .collect();
    rpmh_model::database(&rows)
}

/// Endpoint state.
#[derive(Default)]
pub struct Model {
    /// Records, state and failure injection.
    pub backend: rpmh_model::Model,
    /// Unsafe orders seen.
    pub violations: Vec<String>,
}
impl Model {
    /// Register `r` of a rail in a power set.
    pub fn register(&self, name: &str, r: usize, set: Set) -> Option<u32> {
        let addr = address(name) + 4 * r as u32;
        match set {
            Set::Active => self.backend.active(addr),
            _ => self.backend.kept(set, addr),
        }
    }
    fn check(&mut self, commands: &[Command]) {
        for (i, c) in commands.iter().enumerate() {
            let vrm = c.addr >> 16 == 4;
            let was = self.backend.active(c.addr).unwrap_or(0);
            if !vrm || (c.addr & 0xf) as usize != 4 * ENABLE || c.data == 0 || was != 0 {
                continue;
            }
            if commands[i + 1..]
                .iter()
                .any(|l| [VOLTAGE, MODE].contains(&((l.addr & 0xf) as usize / 4)))
            {
                self.violations
                    .push(format!("{:#x} enabled before it is set up", c.addr));
            }
        }
        if !commands.iter().all(|c| c.wait) {
            self.violations.push("commands overlap".into());
        }
    }
}
impl Rpmh for Model {
    type Error = Kind;
    fn autonomous(&self) -> bool {
        self.backend.autonomous()
    }
    async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        c: &[Command],
    ) -> Result<(), Kind> {
        self.check(c);
        self.backend.write(h, set, c).await
    }
    async fn post<H: Sleep + Diag + ?Sized>(&mut self, h: &H, c: &[Command]) -> Result<(), Kind> {
        self.check(c);
        self.backend.post(h, c).await
    }
    async fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        c: &[Command],
        sizes: &[u8],
    ) -> Result<(), Kind> {
        self.check(c);
        self.backend.batch(h, set, c, sizes).await
    }
    fn invalidate(&mut self) {
        self.backend.invalidate();
    }
    async fn read<H: Sleep + Diag + ?Sized>(&mut self, h: &H, addr: u32) -> Result<u32, Kind> {
        self.backend.read(h, addr).await
    }
}

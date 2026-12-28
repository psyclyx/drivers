//! RPMh endpoint with the clock resources of canoe behind it.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use qcom_rpmhcc::Clock;
use rpmh::{Command, Rpmh, Set, bcm::VALID};

/// Address of a resource in [`database`].
pub const fn address(c: Clock) -> u32 {
    match c {
        Clock::Xo => 0x3_0080,
        Clock::Ipa => 0x5_0000,
        _ => 0x4_0000 + 0x100 * c as u32,
    }
}
/// Hertz per step of the IP accelerator vote.
pub const IPA_UNIT: u64 = 19_200_000;
/// A command database with all clocks except `missing`.
pub fn database(missing: &[Clock]) -> Vec<u8> {
    let ipa = [0x00, 0x4b, 0, 0, 1, 0, 3, 0];
    let rows: Vec<(&str, u32, &[u8])> = Clock::ALL
        .into_iter()
        .filter(|c| !missing.contains(c))
        .map(|c| {
            (
                c.name(),
                address(c),
                if c.scales() { &ipa[..] } else { &[] },
            )
        })
        .collect();
    rpmh_model::database(&rows)
}

/// Endpoint that takes only valid clock votes.
#[derive(Default)]
pub struct Model {
    /// Records, state and failure injection.
    pub backend: rpmh_model::Model,
}
impl Model {
    /// A clock runs in a power set.
    pub fn on(&self, c: Clock, set: Set) -> bool {
        let addr = address(c) + c.offset();
        let v = match set {
            Set::Active => self.backend.active(addr),
            _ => self.backend.kept(set, addr),
        };
        v.is_some_and(|v| if c.scales() { v & VALID != 0 } else { v != 0 })
    }
    fn check(commands: &[Command]) -> Result<(), Kind> {
        for c in commands {
            let clock = Clock::ALL
                .into_iter()
                .find(|k| address(*k) + k.offset() == c.addr)
                .ok_or(Kind::Unsupported)?;
            if !clock.scales() && c.data != 0 && c.data != clock.on() {
                return Err(Kind::Invalid);
            }
        }
        Ok(())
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
        Self::check(c)?;
        self.backend.write(h, set, c).await
    }
    async fn post<H: Sleep + Diag + ?Sized>(&mut self, h: &H, c: &[Command]) -> Result<(), Kind> {
        Self::check(c)?;
        self.backend.post(h, c).await
    }
    async fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        c: &[Command],
        sizes: &[u8],
    ) -> Result<(), Kind> {
        Self::check(c)?;
        self.backend.batch(h, set, c, sizes).await
    }
    fn invalidate(&mut self) {
        self.backend.invalidate();
    }
    async fn read<H: Sleep + Diag + ?Sized>(&mut self, h: &H, addr: u32) -> Result<u32, Kind> {
        self.backend.read(h, addr).await
    }
}

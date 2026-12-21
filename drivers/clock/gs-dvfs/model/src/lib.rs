//! Synthetic frequency points, ACPM rate service and shared vote arrays.
#![forbid(unsafe_code)]
use gs_acpm_model::Service;
use hw::{Diag, Kind, Sleep};
use ipc::{Rpc, StateTable};
use std::collections::BTreeMap;
/// Two domain headers, two operating point tables, compressed member
/// addresses and one indirect PLL entry.
pub const VOLTAGES: [u32; 26] = [
    0x0102_0300,
    0x0001_0001,
    1,
    0x9110_9010,
    0x0058_9120,
    0x0000_0030,
    0x0000_0201,
    0,
    0,
    0,
    0,
    0x0000_0048,
    1_500_000,
    950_000,
    1_000_000,
    800_000,
    500_000,
    700_000,
    375_000,
    620_000,
    750_000,
    750_000,
    0x0201_005c,
    0x9024_0400,
    0x0001_00c0,
    0,
];
/// Firmware service and operating limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Use the frequency constraint protocol.
    pub constraints: bool,
    /// Per-domain maximum frequency in kHz.
    pub ceiling: [u32; 2],
}
/// Runtime fault controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject the next service request with the supplied status.
    Reject(u32),
    /// Reject one absolute request index with this status.
    RejectAt(usize, u32),
    /// Fail fast rate notifications until cleared.
    FailNotify(bool),
    /// Replace the applicable limits.
    Limits([u32; 2]),
}
/// ACPM simulator. Fields that vary independently are public for
/// injection, including a thermal cap on both request mechanisms.
pub struct Plugin {
    /// Active rates in kHz.
    pub running: [u32; 2],
    /// Firmware frequency caps.
    pub ceiling: [u32; 2],
    /// Staged local votes.
    pub requested: [u32; 2],
    /// Signed margin.
    pub margin: [i32; 2],
    /// Domain policy.
    pub policy: [u32; 2],
    /// Initial requested frequency.
    pub initial: [u32; 2],
    /// Current AP state by FVP release ID.
    pub active: BTreeMap<u32, bool>,
    /// Fail a request by zero-based index, including after successful writes.
    pub failure: Option<(usize, u32)>,
    /// Mailbox log.
    pub log: Vec<[u32; 4]>,
    /// Reject the next RPC with this status.
    pub reject: Option<u32>,
    /// Simulate channel loss.
    pub gone: bool,
    /// Reject doorbells after shared data was written.
    pub fail_notify: bool,
    /// Handle constraint table uploads in place of domain commands.
    pub constraints: bool,
}
impl Default for Plugin {
    fn default() -> Self {
        Self {
            running: [1_000_000, 375_000],
            ceiling: [u32::MAX; 2],
            requested: [0; 2],
            margin: [0; 2],
            policy: [0; 2],
            initial: [0; 2],
            active: BTreeMap::new(),
            failure: None,
            log: Vec::new(),
            reject: None,
            gone: false,
            fail_notify: false,
            constraints: false,
        }
    }
}
impl Plugin {
    /// Build an ACPM service with the specified caps.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut p = Self {
            ceiling: cfg.ceiling,
            constraints: cfg.constraints,
            ..Self::default()
        };
        p.inject(Injection::Limits(cfg.ceiling));
        p
    }
    /// Active service parameters.
    pub const fn config(&self) -> ModelConfig {
        ModelConfig {
            ceiling: self.ceiling,
            constraints: self.constraints,
        }
    }
    /// Change a firmware response or the thermal ceiling.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Reject(status) => self.reject = Some(status),
            Injection::RejectAt(i, status) => self.failure = Some((i, status)),
            Injection::FailNotify(fail) => self.fail_notify = fail,
            Injection::Limits(caps) => {
                self.ceiling = caps;
                for (rate, limit) in self.running.iter_mut().zip(caps) {
                    *rate = (*rate).min(limit);
                }
                self.update();
            }
        }
    }
    /// Drop the firmware endpoint. Use the ACPM MMIO model to remove the mailbox.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    fn reply(&mut self, cmd: [u32; 4]) -> [u32; 4] {
        self.log.push(cmd);
        let [id, value, op, arg] = cmd;
        let index = (id & 0xffff) as usize;
        if let Some(status) = self.reject.take() {
            return [id, 0, op, status];
        }
        if let Some((position, status)) = self.failure
            && position == self.log.len() - 1
        {
            self.failure = None;
            return [id, 0, op, status];
        }
        if op == 5 && arg == 2 && value <= 1 {
            self.active.insert(id, value != 0);
            return [id, 0, op, 0];
        }
        if self.constraints && op == 5 {
            return [id, 0, op, 0];
        }
        if index >= 2 {
            return [id, 0, op, 0xff];
        }
        match op {
            0 => self.running[index] = value.min(self.ceiling[index]),
            1 => return [id, self.running[index], op, 0],
            2 => self.margin[index] = value.cast_signed(),
            4 => self.policy[index] = value,
            5 if arg == 3 => self.initial[index] = value,
            _ => return [id, 0, op, 0xfe],
        }
        [id, value, op, 0]
    }
    fn check(&self) -> Result<(), Kind> {
        if self.gone { Err(Kind::Gone) } else { Ok(()) }
    }
    fn update(&mut self) {
        for i in 0..2 {
            if self.requested[i] != 0 {
                self.running[i] = self.requested[i].min(self.ceiling[i]);
            }
        }
    }
}
impl Service for Plugin {
    fn execute(&mut self, _: u8, words: &mut [u32]) -> bool {
        if self.gone || words.len() != 4 {
            return false;
        }
        let reply = self.reply(words[..].try_into().unwrap());
        words.copy_from_slice(&reply);
        true
    }
    fn publish(&mut self, _: u8, local: &[u32], remote: &mut [u32]) {
        self.requested.copy_from_slice(&local[..2]);
        self.update();
        remote[..2].copy_from_slice(&self.running);
    }
}
impl Rpc<4> for Plugin {
    type Error = Kind;
    fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        cmd: [u32; 4],
    ) -> impl core::future::Future<Output = Result<[u32; 4], Kind>> {
        core::future::ready(self.check().map(|()| self.reply(cmd)))
    }
}
impl StateTable for Plugin {
    type Error = Kind;
    fn words(&self) -> u32 {
        2
    }
    fn remote(&self, index: u32) -> Result<u32, Kind> {
        self.check()?;
        self.running
            .get(index as usize)
            .copied()
            .ok_or(Kind::Invalid)
    }
    fn local(&self, index: u32) -> Result<u32, Kind> {
        self.check()?;
        self.requested
            .get(index as usize)
            .copied()
            .ok_or(Kind::Invalid)
    }
    fn stage(&mut self, index: u32, value: u32) -> Result<(), Kind> {
        self.check()?;
        *self
            .requested
            .get_mut(index as usize)
            .ok_or(Kind::Invalid)? = value;
        Ok(())
    }
    fn publish(&mut self) -> Result<(), Kind> {
        self.check()?;
        if self.fail_notify {
            return Err(Kind::Device);
        }
        self.update();
        Ok(())
    }
}
/// Access a synthetic firmware domain by index.
pub fn domain(id: u8) -> gs_dvfs::Domain<'static> {
    gs_dvfs::Map::new(&VOLTAGES, 2).unwrap().domain(id).unwrap()
}

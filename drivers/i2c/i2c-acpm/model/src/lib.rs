//! ACPM PMIC service forwarding Speedy commands to reusable I²C targets.
#![forbid(unsafe_code)]
use gs_acpm_model::Service;
use hw::{Diag, Kind, Sleep};
use i2c::{Addr, ErrorKind, Msg};
use i2c_model::TargetBus;
use ipc::Rpc;
use std::collections::BTreeMap;
/// Firmware backend. Each Speedy channel owns an independent bank bus.
#[derive(Default)]
pub struct Speedy {
    /// PMIC banks by peripheral selector.
    pub buses: BTreeMap<u8, TargetBus>,
    /// Requests with sequence bits already stripped.
    pub commands: Vec<[u32; 4]>,
    /// Inject one status on the chosen zero-based request.
    pub failure: Option<(usize, u8)>,
    /// Return a transport error before recording more commands.
    pub error: Option<Kind>,
}
impl Speedy {
    /// Attach or replace a peripheral.
    pub fn attach(&mut self, channel: u8, bus: TargetBus) {
        self.buses.insert(channel, bus);
    }
    /// Set up an initial bus.
    #[must_use]
    pub fn with(mut self, channel: u8, bus: TargetBus) -> Self {
        self.attach(channel, bus);
        self
    }
    fn handle(&mut self, cmd: &mut [u32; 4]) -> Result<(), ErrorKind> {
        let reg = cmd[0] as u8;
        let addr = Addr::new(((cmd[0] >> 8) & 15) as u8);
        let channel = ((cmd[0] >> 12) & 15) as u8;
        let target = self.buses.get_mut(&channel).ok_or(ErrorKind::NoAck)?;
        let value = (cmd[1] >> 8) as u8;
        let mask = (cmd[1] >> 16) as u8;
        let index = [reg];
        match cmd[1] as u8 {
            op @ (0 | 2) => {
                let mut data = [0];
                target.execute(&mut [Msg::write(addr, &index), Msg::read(addr, &mut data)])?;
                if op == 2 {
                    target.execute(&mut [Msg::write(
                        addr,
                        &[reg, (data[0] & !mask) | (value & mask)],
                    )])?;
                } else {
                    cmd[1] = u32::from(data[0]) << 8;
                }
            }
            1 => target.execute(&mut [Msg::write(addr, &[reg, value])])?,
            op @ (3 | 4) => {
                let n = usize::from(value);
                if !(1..=i2c_acpm::wire::BULK).contains(&n) || usize::from(reg) + n > 256 {
                    return Err(ErrorKind::Invalid);
                }
                let mut bytes = [0; 9];
                bytes[0] = reg;
                if op == 3 {
                    target.execute(&mut [
                        Msg::write(addr, &index),
                        Msg::read(addr, &mut bytes[1..=n]),
                    ])?;
                    for (i, word) in bytes[1..].as_chunks::<4>().0.iter().enumerate() {
                        cmd[2 + i] = u32::from_le_bytes(*word);
                    }
                } else {
                    bytes[1..5].copy_from_slice(&cmd[2].to_le_bytes());
                    bytes[5..].copy_from_slice(&cmd[3].to_le_bytes());
                    target.execute(&mut [Msg::write(addr, &bytes[..=n])])?;
                }
            }
            _ => return Err(ErrorKind::Unsupported),
        }
        Ok(())
    }
    fn request(&mut self, mut cmd: [u32; 4]) -> [u32; 4] {
        let index = self.commands.len();
        self.commands.push(cmd);
        if let Some((i, status)) = self.failure
            && index == i
        {
            cmd[1] |= u32::from(status) << 24;
        } else if self.handle(&mut cmd).is_err() {
            cmd[1] |= 1 << 24;
        }
        cmd
    }
}
impl Service for Speedy {
    fn tick(&mut self, now: hw::Instant) -> Option<hw::Instant> {
        self.buses
            .values_mut()
            .filter_map(|bus| bus.tick(now))
            .min()
    }
    fn execute(&mut self, _: u8, words: &mut [u32]) -> bool {
        if self.error.is_some() {
            return false;
        }
        let Ok(cmd) = <[u32; 4]>::try_from(&*words) else {
            return false;
        };
        words.copy_from_slice(&self.request(cmd));
        true
    }
}
impl Rpc<4> for Speedy {
    type Error = Kind;
    fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cmd: [u32; 4],
    ) -> impl core::future::Future<Output = Result<[u32; 4], Kind>> {
        self.tick(h.now());
        core::future::ready(if let Some(e) = self.error {
            Err(e)
        } else {
            Ok(self.request(cmd))
        })
    }
}

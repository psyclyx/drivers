//! ACPM peer for cache partitions, resize events and PMON counters.
#![forbid(unsafe_code)]
use gs_acpm_model::Service;
use hw::{Diag, Kind, Sleep};
use ipc::Rpc;
use std::collections::VecDeque;
/// Synthetic allocation, deliberately independent of any client policy.
pub const CONFIG: gs_slc::Config = gs_slc::Config {
    virtual_id: 25,
    sizes: 0x101,
    priority: 7,
    pbha: 0xa42,
};
/// Controller firmware. Counter slots and event names are synthetic.
pub struct Plugin {
    /// Firmware version.
    pub version: u32,
    /// Return a synthetic value on the next RPC.
    pub inject: Option<u32>,
    /// Remove the channel.
    pub gone: bool,
    /// Command capture.
    pub log: Vec<[u32; 8]>,
    /// FIFO of pending size changes.
    pub notifications: VecDeque<u32>,
    /// Number of granted units for an enabled partition.
    pub grant: u32,
    /// Counter refresh commands received.
    pub polls: usize,
    partitions: [bool; 64],
    counters: [bool; 4],
}
impl Default for Plugin {
    fn default() -> Self {
        Self {
            version: 0x0001_0008,
            inject: None,
            gone: false,
            log: Vec::new(),
            notifications: VecDeque::new(),
            grant: 32,
            polls: 0,
            partitions: [false; 64],
            counters: [false; 4],
        }
    }
}
impl Plugin {
    /// Enqueue a firmware-initiated change.
    pub fn resize(&mut self, id: u8, units: u32) {
        self.notifications
            .push_back((u32::from(id) << 22) | (units & 0x003f_ffff));
    }
    fn reply(&mut self, cmd: [u32; 8]) -> [u32; 8] {
        self.log.push(cmd);
        let mut reply = [0; 8];
        let arg = cmd[1];
        reply[1] = if let Some(value) = self.inject.take() {
            value
        } else {
            match cmd[2] {
                0xd005 => self.version,
                0xd001 => {
                    match self
                        .partitions
                        .iter()
                        .enumerate()
                        .skip(1)
                        .find(|(_, v)| !**v)
                    {
                        Some((i, _)) if cmd[3] == 1 => {
                            self.partitions[i] = true;
                            (i as u32) << 22
                        }
                        _ => u32::MAX,
                    }
                }
                0xd002 if arg < 64 && self.partitions[arg as usize] => {
                    self.partitions[arg as usize] = false;
                    0
                }
                0xd003 => self.notifications.pop_front().unwrap_or(0),
                0xd004 => {
                    let id = (arg >> 8) as u8;
                    if id >= 64 || !self.partitions[usize::from(id)] {
                        u32::MAX
                    } else {
                        self.resize(id, if cmd[3] == 1 { 0 } else { self.grant });
                        0
                    }
                }
                0x6a | 0x6b => 0,
                0x20 => 2,
                0x27 => 4,
                0x21 if matches!(arg, 1 | 2) => {
                    reply[2] = if arg == 1 {
                        u32::from_be_bytes(*b"READ")
                    } else {
                        u32::from_be_bytes(*b"MISS")
                    };
                    reply[3] = u32::from_be_bytes(*b"_CNT");
                    arg | 0x0200_0000
                }
                0x22 => {
                    self.polls += 1;
                    0
                }
                0x23 if matches!(arg, 1 | 2) => match self.counters.iter().position(|v| !*v) {
                    Some(i) => {
                        self.counters[i] = true;
                        i as u32
                    }
                    None => u32::MAX,
                },
                0x24 if arg < 4 && self.counters[arg as usize] => {
                    self.counters[arg as usize] = false;
                    arg
                }
                _ => u32::MAX,
            }
        };
        reply
    }
}
impl Service for Plugin {
    fn execute(&mut self, _: u8, words: &mut [u32]) -> bool {
        if self.gone || words.len() != 8 {
            return false;
        }
        let reply = self.reply(words[..].try_into().unwrap());
        words.copy_from_slice(&reply);
        true
    }
}
impl Rpc<8> for Plugin {
    type Error = Kind;
    fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        cmd: [u32; 8],
    ) -> impl core::future::Future<Output = Result<[u32; 8], Kind>> {
        core::future::ready(if self.gone {
            Err(Kind::Gone)
        } else {
            Ok(self.reply(cmd))
        })
    }
}

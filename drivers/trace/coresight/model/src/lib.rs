//! Common CoreSight management registers for component models.
#![forbid(unsafe_code)]
use coresight::regs::{
    ACCESS, AUTHSTATUS, CLAIMCLR, CLAIMSET, DEVARCH, DEVID, DEVID1, DEVID2, DEVTYPE, LAR, LSR,
    PCELL_ID, PERIPH_ID,
};
use hw::amba::{AmbaId, CORESIGHT_CID};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Component identity and initial ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// ARM AMBA component ID.
    pub cid: u32,
    /// Peripheral ID.
    pub pid: AmbaId,
    /// DEVID, DEVID1 and DEVID2.
    pub devid: [u32; 3],
    /// Architecture register.
    pub arch: u32,
    /// Component type.
    pub kind: u32,
    /// Debug authorization status supplied by the platform.
    pub auth: u32,
    /// Claim tags already held.
    pub tags: u8,
    /// Software lock implemented.
    pub lock: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            cid: CORESIGHT_CID,
            pid: AmbaId(0x000b_b908),
            devid: [0; 3],
            arch: 0,
            kind: 0,
            auth: 0xf,
            tags: 0,
            lock: true,
        }
    }
}
/// Ownership fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Another master claims at the same instant.
    Race,
    /// Component ignores a request for access.
    StuckLock,
    /// Component ignores a claim release.
    StuckClaim,
    /// Replace claim tags immediately.
    Tags(u8),
}

/// State shared by trace source, link and sink models.
pub struct Management {
    cfg: ModelConfig,
    tags: u8,
    locked: bool,
    fault: Option<Fault>,
}
impl Management {
    /// Initialize with firmware's ID and claim tags.
    pub const fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            tags: cfg.tags,
            locked: cfg.lock,
            fault: None,
        }
    }
    /// Original identification words.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Current claim tags.
    pub const fn tags(&self) -> u8 {
        self.tags
    }
    /// True if the component rejects programming.
    pub const fn locked(&self) -> bool {
        self.locked
    }
    /// Alter the tags or disturb the next matching access.
    pub fn inject(&mut self, f: Fault) {
        if let Fault::Tags(v) = f {
            self.tags = v;
        } else {
            self.fault = Some(f);
        }
    }
    /// Power loss resets the lock and clears claims.
    pub fn reset(&mut self) {
        self.locked = self.cfg.lock;
        self.tags = 0;
        self.fault = None;
    }
    /// Return a management word, or delegate to component-specific registers.
    pub fn read(&self, off: usize) -> Option<u32> {
        let id = |value: u32, base: usize| u32::from(value.to_le_bytes()[(off - base) / 4]);
        Some(match off {
            o if o == CLAIMCLR.offset => u32::from(self.tags),
            o if o == CLAIMSET.offset => 0xf,
            o if o == LAR.offset => 0,
            o if o == LSR.offset => u32::from(self.cfg.lock) | (u32::from(self.locked) << 1),
            o if o == AUTHSTATUS.offset => self.cfg.auth,
            o if o == DEVARCH.offset => self.cfg.arch,
            o if o == DEVTYPE.offset => self.cfg.kind,
            o if o == DEVID.offset => self.cfg.devid[0],
            o if o == DEVID1.offset => self.cfg.devid[1],
            o if o == DEVID2.offset => self.cfg.devid[2],
            o if (PERIPH_ID.offset..PCELL_ID.offset).contains(&o) => {
                id(self.cfg.pid.0, PERIPH_ID.offset)
            }
            o if (PCELL_ID.offset..0x1000).contains(&o) => id(self.cfg.cid, PCELL_ID.offset),
            _ => return None,
        })
    }
    /// Handle a management write or reject a locked write. Return false
    /// for an unlocked register outside this block.
    pub fn write(&mut self, off: usize, v: u32) -> bool {
        if off == LAR.offset {
            if self.fault == Some(Fault::StuckLock) && v == ACCESS {
                self.fault = None;
            } else {
                self.locked = self.cfg.lock && v != ACCESS;
            }
        } else if !self.locked {
            if off == CLAIMSET.offset {
                if self.fault == Some(Fault::Race) {
                    self.tags |= 1;
                    self.fault = None;
                }
                self.tags |= v as u8 & 15;
            } else if off == CLAIMCLR.offset {
                if self.fault == Some(Fault::StuckClaim) {
                    self.fault = None;
                } else {
                    self.tags &= !(v as u8);
                }
            } else {
                return self.read(off).is_some();
            }
        }
        true
    }
}
/// Isolated management page.
pub struct Model {
    presence: Presence,
    /// Common registers.
    pub block: Management,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Construct a 4 KiB CoreSight component.
    pub const fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(4096),
            block: Management::new(cfg),
        }
    }
    /// Initial state.
    pub const fn config(&self) -> ModelConfig {
        self.block.config()
    }
    /// Inject a management failure.
    pub fn inject(&mut self, f: Fault) {
        self.block.inject(f);
    }
    /// Disconnect the component.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.block.read(o).unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        self.block.write(o, v);
    }
}
impl Device for Model {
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

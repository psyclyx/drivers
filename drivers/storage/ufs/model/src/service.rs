//! Device well-known LU services. The normal LUs retain independent
//! SCSI targets. Secure command decoding is intentionally separate
//! from the driver's plan and descriptor readers.

use super::{
    Bus, Header, ModelConfig, SenseKey, UfsModel, attr_idn, desc_idn, gather, scatter, upiu,
};
use rpmb::Geometry;
use rpmb_model::Target;
use scsi::opcode;

pub(super) struct Services {
    mode: u8,
    attention: [bool; 2],
    regions: [Option<Target>; 4],
}

impl Services {
    pub(super) fn new(c: &ModelConfig) -> Self {
        let regions = core::array::from_fn(|i| {
            let units = c.rpmb_units[i];
            (units != 0 && !c.advanced_rpmb && (c.spec_version > 0x220 || i == 0)).then(|| {
                Target::new(rpmb_model::ModelConfig {
                    geometry: Geometry::ufs(i as u8, u32::from(units) * 512, c.rpmb_io_size),
                    counter: 0,
                })
            })
        });
        Self {
            mode: 1,
            attention: [false; 2],
            regions,
        }
    }

    pub(super) fn reset(&mut self, attention: bool) {
        self.mode = 1;
        self.attention = [attention; 2];
        for target in self.regions.iter_mut().flatten() {
            target.reset();
        }
    }

    pub(super) fn sleeping(&self) -> bool {
        self.mode != 1
    }
}

impl UfsModel {
    /// Independent normal-LU sectors. Out-of-range LUNs return `None`.
    #[must_use]
    pub fn lu(&self, id: u8) -> Option<&[u8]> {
        (id < self.cfg.lus).then(|| self.lu.store(u64::from(id)))
    }

    /// Mutably borrow one normal LU's sectors.
    pub fn lu_mut(&mut self, id: u8) -> Option<&mut [u8]> {
        (id < self.cfg.lus).then(|| self.lu.store_mut(u64::from(id)))
    }

    /// A legacy RPMB region. Bind a test MAC provider to emulate a
    /// provisioned region. By default the target has no authentication key.
    pub fn rpmb(&mut self, region: u8) -> Option<&mut Target> {
        self.service.regions.get_mut(usize::from(region))?.as_mut()
    }

    /// Device-WLUN power condition.
    #[must_use]
    pub const fn power_mode(&self) -> u8 {
        self.service.mode
    }

    pub(super) fn rpmb_unit(&self) -> Vec<u8> {
        let c = &self.cfg;
        let mut d = vec![0u8; 0x23];
        d[0] = 0x23;
        d[1] = desc_idn::UNIT;
        d[2] = upiu::wlun::RPMB;
        d[6] = 1;
        d[9] = u8::from(c.advanced_rpmb) << 4;
        d[10] = 8;
        let mut blocks = 0u64;
        for (i, &size) in c.rpmb_units.iter().enumerate() {
            if c.spec_version > 0x220 {
                d[19 + i] = size;
                d[9] |= u8::from(size != 0) << i;
            } else if i != 0 {
                break;
            }
            blocks += u64::from(size) * 512;
        }
        d[3] = u8::from(blocks != 0);
        d[11..19].copy_from_slice(&blocks.to_be_bytes());
        d
    }

    pub(super) fn power(&mut self, h: &Header, cdb: &[u8; 16], exp: u32) -> Vec<u8> {
        if core::mem::take(&mut self.service.attention[0]) {
            return Self::check_condition(h, SenseKey::UnitAttention, 0x29, 0);
        }
        let mode = cdb[4] >> 4;
        if cdb[..6] != [opcode::START_STOP, 0, 0, 0, mode << 4, 0]
            || exp != 0
            || !(1..=4).contains(&mode)
        {
            return Self::check_condition(h, SenseKey::IllegalRequest, 0x24, 0);
        }
        if self.service.mode == 4 {
            return Self::check_condition(h, SenseKey::NotReady, 0x04, 0x02);
        }
        self.service.mode = mode;
        self.attrs[usize::from(attr_idn::POWER_MODE)] = u32::from(mode) << 4 | 1;
        Self::good(h, 0)
    }

    pub(super) fn security(
        &mut self,
        bus: &mut Bus,
        h: &Header,
        cdb: &[u8; 16],
        exp: u32,
        prdt: &[(u64, u32)],
    ) -> Vec<u8> {
        if core::mem::take(&mut self.service.attention[1]) {
            return Self::check_condition(h, SenseKey::UnitAttention, 0x29, 0);
        }
        let Some(target) = self.rpmb(cdb[2]) else {
            return Self::check_condition(h, SenseKey::IllegalRequest, 0x25, 0);
        };
        let direction = h.flags & (upiu::flags::READ | upiu::flags::WRITE);
        if cdb[1] != 0xec
            || cdb[3..6] != [1, 0, 0]
            || cdb[6..10] != exp.to_be_bytes()
            || exp == 0
            || !exp.is_multiple_of(512)
            || exp / 512 > u32::from(target.config().geometry.read)
        {
            return Self::check_condition(h, SenseKey::IllegalRequest, 0x24, 0);
        }
        let len = exp as usize;
        let ok = match (cdb[0], direction) {
            (opcode::SECURITY_PROTOCOL_OUT, upiu::flags::WRITE) => {
                let b = gather(bus, prdt, len);
                b.len() == len && target.send(&b, false)
            }
            (opcode::SECURITY_PROTOCOL_IN, upiu::flags::READ) => {
                let mut b = vec![0; len];
                target.receive(&mut b) && scatter(bus, prdt, &b) == len
            }
            _ => false,
        };
        if ok {
            Self::good(h, 0)
        } else {
            Self::check_condition(h, SenseKey::IllegalRequest, 0x26, 0)
        }
    }
}

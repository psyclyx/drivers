//! Synthetic CI-700 topology builder. No fixed SoC layout.
use arm_ci::{Kind, NodeInfo, SIZE};
use arm_cmn::{
    Config,
    regs::{
        CFGM_INFO_GLOBAL, CFGM_INFO_GLOBAL_1, CFGM_PERIPH_ID_01, CFGM_PERIPH_ID_23, CHILD_INFO,
        DTM_UNIT_INFO, MXP_CONNECT_INFO, MXP_CONNECT_INFO_P2, NODE_INFO,
    },
};
pub(crate) const FRAME: usize = SIZE as usize;
/// Child pointer array location in this model.
pub const TABLE: usize = 0x100;
/// One endpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DevicePort {
    /// Hardware node class.
    pub kind: Kind,
    /// XP device interface.
    pub port: u8,
    /// Endpoint number within the interface.
    pub device: u8,
}

impl DevicePort {
    /// Device zero on a numbered port.
    #[must_use]
    pub const fn new(kind: Kind, port: u8) -> Self {
        Self {
            kind,
            port,
            device: 0,
        }
    }
}
/// One simulated crosspoint.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Crosspoint {
    /// Zero-based DTC index.
    pub domain: u8,
    /// Internal attached devices.
    pub devices: Vec<DevicePort>,
}

/// Mesh construction options.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Per-port-pair DTM selection.
    pub multi: bool,
    /// Virtual channel counts for REQ, RSP, SNP and DAT.
    pub channels: [u8; 4],
    /// Global cycle counter frequency.
    pub hertz: u32,
    /// Crosspoints and devices.
    pub mesh: Vec<Crosspoint>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            multi: true,
            channels: [2, 2, 1, 1],
            hertz: 1_000_000,
            mesh: vec![
                Crosspoint {
                    domain: 0,
                    devices: vec![
                        DevicePort::new(Kind::Hnf, 0),
                        DevicePort::new(Kind::Dn, 1),
                        DevicePort::new(Kind::Hnp, 2),
                    ],
                },
                Crosspoint {
                    domain: 1,
                    devices: vec![
                        DevicePort::new(Kind::Hnf, 0),
                        DevicePort {
                            kind: Kind::Rnd,
                            port: 1,
                            device: 1,
                        },
                        DevicePort::new(Kind::Mtsx, 2),
                    ],
                },
            ],
        }
    }
}
impl ModelConfig {
    /// Single crosspoint and controller.
    #[must_use]
    pub fn single(devices: Vec<DevicePort>) -> Self {
        Self {
            mesh: vec![Crosspoint { domain: 0, devices }],
            ..Self::default()
        }
    }
    pub(crate) fn count(&self) -> usize {
        self.mesh
            .iter()
            .map(|xp| usize::from(xp.domain) + 1)
            .max()
            .unwrap_or(0)
    }
    /// Driver mapping for these registers.
    #[must_use]
    pub fn mapping(&self) -> Config {
        let n = self.mesh.iter().map(|x| 1 + x.devices.len()).sum::<usize>() + self.count() + 1;
        Config {
            root: 0,
            bytes: n as u32 * SIZE,
        }
    }
    /// Offset of an XP's registers.
    #[must_use]
    pub const fn xp(&self, i: usize) -> usize {
        (1 + i) * FRAME
    }
    /// Offset of a DTC.
    #[must_use]
    pub fn dtc(&self, d: usize) -> usize {
        (1 + self.mesh.len() + d) * FRAME
    }
    /// Offset of an endpoint by discovery order.
    #[must_use]
    pub fn node(&self, i: usize, k: usize) -> usize {
        (1 + self.mesh.len()
            + self.count()
            + self.mesh[..i]
                .iter()
                .map(|x| x.devices.len())
                .sum::<usize>()
            + k)
            * FRAME
    }
    pub(crate) fn populate(&self, r: &mut super::File) {
        assert!(self.mesh.len() <= 144 && self.count() <= 4);
        r.set(NODE_INFO.offset, 2);
        r.set(CFGM_PERIPH_ID_01.offset, 0x4_0000_003a);
        r.set(CFGM_PERIPH_ID_23.offset, 0x20);
        r.set(
            CFGM_INFO_GLOBAL.offset,
            (u64::from(self.multi) << 63)
                | (u64::from(self.channels[1]) << 52)
                | (u64::from(self.channels[3]) << 50),
        );
        r.set(
            CFGM_INFO_GLOBAL_1.offset,
            u64::from(self.channels[0]) | u64::from(self.channels[2]) << 2,
        );
        r.set(
            CHILD_INFO.offset,
            (TABLE as u64) << 16 | self.mesh.len() as u64,
        );
        for d in 0..self.count() {
            r.set(
                self.dtc(d),
                NodeInfo {
                    kind: Kind::Trace,
                    id: d as u16,
                    logical: d as u16,
                }
                .bits(),
            );
        }
        let mut logical = 0;
        for (i, xp) in self.mesh.iter().enumerate() {
            let base = self.xp(i);
            let id = (i as u16) << 3;
            r.set(TABLE + 8 * i, base as u64);
            r.set(
                base,
                NodeInfo {
                    kind: Kind::Xp,
                    id,
                    logical: i as u16,
                }
                .bits(),
            );
            r.set(base + DTM_UNIT_INFO.offset, u64::from(xp.domain));
            let high = xp.devices.iter().any(|p| p.port > 1);
            for (k, &p) in xp.devices.iter().enumerate() {
                assert!(p.port < 6 && p.device < 4);
                let connect = if p.port < 2 {
                    MXP_CONNECT_INFO.offset
                } else {
                    MXP_CONNECT_INFO_P2.offset - 16
                };
                r.set(base + connect + 8 * usize::from(p.port), 1);
                let step = if self.mesh.len() > 1 && high { 2 } else { 4 };
                let target = NodeInfo {
                    kind: p.kind,
                    id: id + u16::from(p.port * step + p.device),
                    logical,
                };
                r.set(self.node(i, k), target.bits());
                logical += 1;
                r.set(base + TABLE + 8 * k, self.node(i, k) as u64);
            }
            let mut count = xp.devices.len();
            if i == 0 {
                for d in (0..self.count()).rev() {
                    r.set(base + TABLE + 8 * count, self.dtc(d) as u64);
                    count += 1;
                }
            }
            // Exercise external and unpopulated entries.
            r.set(base + TABLE + 8 * count, 0x8100_0000);
            r.set(
                base + CHILD_INFO.offset,
                ((TABLE as u64) << 16) | (count + 2) as u64,
            );
        }
    }
}

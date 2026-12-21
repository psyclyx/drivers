//! Virtual interfaces, AP templates and quality of service.
//! linux: ath10k/wmi-tlv.c `ath10k_wmi_tlv_op_gen_vdev_*`,
//! `ath10k_wmi_tlv_op_gen_bcn_tmpl` and `ath10k_wmi_tlv_op_gen_prb_tmpl`.
use super::{
    Command, PARAM, address,
    channel::Channel,
    checked_vdev,
    ids::{cmd, tag},
    single,
};
use crate::Result;
use eth::MacAddr;
use qca_fw::wmi::tag::ARRAY_BYTE;
use wlan::{Elements, Id, frame::Frame};

/// Host-facing type and subtype for the virtual device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Infrastructure client.
    Station,
    /// Infrastructure AP.
    AccessPoint,
    /// Peer discovery interface.
    P2pDevice,
    /// Peer-to-peer client.
    P2pClient,
    /// Peer-to-peer group owner.
    GroupOwner,
    /// Wi-Fi Aware data interface. Use the interface address as the BSSID.
    NanData,
    /// Independent BSS.
    AdHoc,
    /// Passive monitor. Use [`Start::monitor`] and activate with
    /// association ID zero and the interface address.
    Monitor,
    /// IEEE 802.11s.
    Mesh,
}
impl Role {
    /// AP-class interfaces host a BSS.
    #[must_use]
    pub const fn ap(self) -> bool {
        matches!(
            self,
            Self::AccessPoint | Self::GroupOwner | Self::Mesh | Self::AdHoc
        )
    }
    const fn fields(self) -> [u32; 2] {
        match self {
            Self::Station => [2, 0],
            Self::AccessPoint => [1, 0],
            Self::P2pDevice => [2, 1],
            Self::P2pClient => [2, 2],
            Self::GroupOwner => [1, 3],
            Self::AdHoc => [3, 0],
            Self::Monitor => [4, 0],
            Self::Mesh => [1, 6],
            Self::NanData => [7, 0],
        }
    }
}

/// Virtual interface identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Interface {
    /// Host-assigned vdev index.
    pub id: u8,
    /// BSS operation.
    pub role: Role,
    /// Station address.
    pub mac: MacAddr,
}
impl Interface {
    /// Encode VDEV_CREATE.
    pub fn create(self, out: &mut [u8]) -> Result<usize> {
        if !self.mac.is_valid() {
            return Err(PARAM);
        }
        let [kind, subtype] = self.role.fields();
        let [lo, hi] = address(self.mac);
        single(
            out,
            cmd::VDEV_CREATE,
            tag::VDEV_CREATE_CMD,
            &[checked_vdev(self.id)?, kind, subtype, lo, hi],
        )
    }
}

/// Start a vdev or retune a previously started one.
#[derive(Debug, Clone, Copy)]
pub struct Start<'a> {
    /// Host-assigned vdev index.
    pub vdev: u8,
    /// Effective channel, width and power limits.
    pub channel: Channel,
    /// Beacon interval in time units.
    pub interval: u16,
    /// DTIM period.
    pub dtim: u8,
    /// Name for an AP, or empty for a client.
    pub ssid: &'a [u8],
    /// Suppress SSID in beacons.
    pub hidden: bool,
    /// Protected management frames.
    pub pmf: bool,
    /// Beacon transmit rate selector.
    pub rate: u32,
    /// Beacon transmit power.
    pub power: u32,
    /// Suppress hardware ACK while performing a DFS check.
    pub no_ack: bool,
}
impl Start<'_> {
    /// linux: ath10k_monitor_vdev_start. A passive interface sends no
    /// beacons and has no associated BSS.
    #[must_use]
    pub const fn monitor(vdev: u8, channel: Channel) -> Self {
        Self {
            vdev,
            channel,
            interval: 0,
            dtim: 0,
            ssid: &[],
            hidden: false,
            pmf: false,
            rate: 0,
            power: 0,
            no_ack: false,
        }
    }
    pub(super) fn passive(self) -> bool {
        self.interval == 0
            && self.dtim == 0
            && self.ssid.is_empty()
            && !self.hidden
            && !self.pmf
            && self.rate == 0
            && self.power == 0
            && !self.no_ack
    }
    /// Encode VDEV_START_REQUEST or VDEV_RESTART_REQUEST.
    pub fn encode(self, out: &mut [u8], restart: bool) -> Result<usize> {
        if self.ssid.len() > 32
            || self.hidden && self.ssid.is_empty()
            || (self.interval == 0 || self.dtim == 0) && !self.passive()
        {
            return Err(PARAM);
        }
        let id = if restart {
            cmd::VDEV_RESTART_REQUEST
        } else {
            cmd::VDEV_START_REQUEST
        };
        let mut w = Command::new(out, id)?;
        let b = w.reserve(tag::VDEV_START_REQUEST_CMD, 72)?;
        b[..4].copy_from_slice(&checked_vdev(self.vdev)?.to_le_bytes());
        b[8..12].copy_from_slice(&u32::from(self.interval).to_le_bytes());
        b[12] = self.dtim;
        b[16] = u8::from(self.hidden) | u8::from(self.pmf) << 1;
        b[20] = self.ssid.len() as u8;
        b[24..24 + self.ssid.len()].copy_from_slice(self.ssid);
        b[56..60].copy_from_slice(&self.rate.to_le_bytes());
        b[60..64].copy_from_slice(&self.power.to_le_bytes());
        b[68] = u8::from(self.no_ack);
        self.channel.put(&mut w)?;
        w.array(0)?;
        Ok(w.finish())
    }
}

/// Activate after association or AP configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Up {
    /// Host-assigned vdev.
    pub vdev: u8,
    /// Client association ID, zero for AP.
    pub aid: u16,
    /// BSS address.
    pub bssid: MacAddr,
}
impl Up {
    /// Encode VDEV_UP.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.aid > 2007 || !self.bssid.is_valid() {
            return Err(PARAM);
        }
        let [lo, hi] = address(self.bssid);
        single(
            out,
            cmd::VDEV_UP,
            tag::VDEV_UP_CMD,
            &[checked_vdev(self.vdev)?, self.aid.into(), lo, hi],
        )
    }
}

/// A beacon or probe response without FCS. The encoder derives the
/// beacon TIM offset from the actual IE list.
#[derive(Debug, Clone, Copy)]
pub struct Template<'a> {
    /// BSS interface.
    pub vdev: u8,
    /// MAC header, fixed fields and checked information elements.
    pub frame: &'a [u8],
    /// Optional separate probe response capabilities.
    pub caps: u16,
    /// Extended rate PHY field.
    pub erp: u8,
    /// Additional probe IEs when configuring the beacon.
    pub probe: &'a [u8],
}
impl Template<'_> {
    /// Encode BCN_TMPL or PRB_TMPL.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.frame.len() > crate::target::FRAME || self.probe.len() > crate::target::FRAME {
            return Err(PARAM);
        }
        let vdev = checked_vdev(self.vdev)?;
        let frame = Frame::parse(self.frame).map_err(|_| PARAM)?;
        let beacon = frame.beacon().map_err(|_| PARAM)?;
        Elements::new(self.probe).validate().map_err(|_| PARAM)?;
        let mut w = if frame.control().subtype() == 8 {
            let mut offset = self.frame.len() - beacon.ies.len();
            let mut tim = None;
            for item in Elements::new(beacon.ies) {
                let ie = item.map_err(|_| PARAM)?;
                if ie.id() == Id::TIM {
                    if ie.len() < 4 || tim.is_some() {
                        return Err(PARAM);
                    }
                    tim = Some(offset as u32);
                }
                offset += ie.raw().len();
            }
            let mut w = Command::new(out, cmd::BCN_TMPL)?;
            w.words(
                tag::BCN_TMPL_CMD,
                &[vdev, tim.unwrap_or(0), self.frame.len() as u32],
            )?;
            w
        } else {
            if !self.probe.is_empty() || self.caps != 0 || self.erp != 0 {
                return Err(PARAM);
            }
            let mut w = Command::new(out, cmd::PRB_TMPL)?;
            w.words(tag::PRB_TMPL_CMD, &[vdev, self.frame.len() as u32])?;
            w
        };
        let info = w.reserve(tag::BCN_PRB_INFO, 8 + self.probe.len())?;
        info[..2].copy_from_slice(&self.caps.to_le_bytes());
        info[4] = self.erp;
        info[8..].copy_from_slice(self.probe);
        w.bytes(ARRAY_BYTE, self.frame)?;
        Ok(w.finish())
    }
}

/// Enhanced distributed channel access for one WMM access category.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Access {
    /// Actual minimum and maximum contention windows.
    pub windows: [u16; 2],
    /// Arbitration interframe space number.
    pub aifs: u8,
    /// TXOP limit.
    pub txop: u16,
    /// Admission control mandatory.
    pub admission: bool,
    /// No ACK policy.
    pub no_ack: bool,
}
impl Access {
    /// Encode a vdev WMM profile in best effort, background, video,
    /// voice order. The first word of each parameter block is reserved.
    pub fn encode(profile: &[Self; 4], vdev: u8, out: &mut [u8]) -> Result<usize> {
        let mut words = [0u32; 29];
        words[0] = checked_vdev(vdev)?;
        for (chunk, a) in words[1..].as_chunks_mut::<7>().0.iter_mut().zip(profile) {
            let [min, max] = a.windows;
            if min > max
                || a.aifs > 15
                || !a
                    .windows
                    .iter()
                    .all(|&x| (u32::from(x) + 1).is_power_of_two())
            {
                return Err(PARAM);
            }
            *chunk = [
                0,
                min.into(),
                max.into(),
                a.aifs.into(),
                a.txop.into(),
                a.admission.into(),
                a.no_ack.into(),
            ];
        }
        single(
            out,
            cmd::VDEV_SET_WMM_PARAMS,
            tag::VDEV_SET_WMM_PARAMS_CMD,
            &words,
        )
    }
}

//! Peer allocation, association and hardware key slots.
//!
//! linux: ath10k/wmi-tlv.c `ath10k_wmi_tlv_op_gen_peer_*`,
//! `ath10k_wmi_tlv_op_gen_vdev_install_key`, ath10k/wmi.h,
//! ath10k/mac.c `ath10k_send_key` and `ath10k_peer_assoc_prepare`.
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

/// A peer identified within one virtual interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Peer {
    /// Host vdev.
    pub vdev: u8,
    /// Associated unicast address.
    pub mac: MacAddr,
}
impl Peer {
    pub(super) fn words(self) -> Result<[u32; 3]> {
        if !self.mac.is_valid() {
            return Err(PARAM);
        }
        let [lo, hi] = address(self.mac);
        Ok([checked_vdev(self.vdev)?, lo, hi])
    }
    /// Encode PEER_CREATE.
    pub fn create(self, out: &mut [u8], kind: Kind) -> Result<usize> {
        let [vdev, lo, hi] = self.words()?;
        single(
            out,
            cmd::PEER_CREATE,
            tag::PEER_CREATE_CMD,
            &[vdev, lo, hi, kind as u32],
        )
    }
    /// Encode PEER_DELETE.
    pub fn delete(self, out: &mut [u8]) -> Result<usize> {
        single(out, cmd::PEER_DELETE, tag::PEER_DELETE_CMD, &self.words()?)
    }
    /// Flush queued traffic for the selected TIDs.
    pub fn flush(self, out: &mut [u8], tids: u32) -> Result<usize> {
        let [vdev, lo, hi] = self.words()?;
        single(
            out,
            cmd::PEER_FLUSH_TIDS,
            tag::PEER_FLUSH_TIDS_CMD,
            &[vdev, lo, hi, tids],
        )
    }
}

/// WMI peer type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Kind {
    /// Ordinary peer.
    Default = 0,
    /// Basic service set.
    Bss = 1,
    /// Tunneled direct link.
    Tdls = 2,
    /// Negotiated remote NAN data peer.
    NanData = 4,
}
hw::flags! {
    /// enum wmi_tlv_peer_flags.
    pub struct Capabilities(u32){
        /// Controlled port is authorized.
        AUTH=0,"WMI_TLV_PEER_AUTH";
        /// QoS frames.
        QOS=1,"WMI_TLV_PEER_QOS";
        /// Wait for the pairwise exchange.
        PTK=2,"WMI_TLV_PEER_NEED_PTK_4_WAY";
        /// Wait for the group exchange.
        GTK=4,"WMI_TLV_PEER_NEED_GTK_2_WAY";
        /// Automatic power save delivery.
        APSD=11,"WMI_TLV_PEER_APSD";
        /// High throughput rates.
        HT=12,"WMI_TLV_PEER_HT";
        /// 40 MHz.
        BW40=13,"WMI_TLV_PEER_40MHZ";
        /// Space-time block codes.
        STBC=15,"WMI_TLV_PEER_STBC";
        /// Low-density parity check.
        LDPC=16,"WMI_TLV_PEER_LDPC";
        /// Dynamic MIMO power save.
        DYNAMIC=17,"WMI_TLV_PEER_DYN_MIMOPS";
        /// Static MIMO power save.
        STATIC=18,"WMI_TLV_PEER_STATIC_MIMOPS";
        /// Spatial multiplexing.
        MUX=21,"WMI_TLV_PEER_SPATIAL_MUX";
        /// Very high throughput rates.
        VHT=25,"WMI_TLV_PEER_VHT";
        /// 80 MHz.
        BW80=26,"WMI_TLV_PEER_80MHZ";
        /// Protected management frames.
        PMF=27,"WMI_TLV_PEER_PMF";
        /// 160 MHz.
        BW160=29,"WMI_TLV_PEER_160MHZ";
    }
}

/// Negotiated rates and association parameters derived by the host MLME.
#[derive(Debug, Clone, Copy)]
pub struct Association<'a> {
    /// Peer already allocated with PEER_CREATE.
    pub peer: Peer,
    /// Existing association is being updated.
    pub reassociate: bool,
    /// Association ID.
    pub aid: u16,
    /// Target behavior.
    pub flags: Capabilities,
    /// IEEE capability field.
    pub capabilities: u16,
    /// Listen interval.
    pub listen: u16,
    /// HT capabilities.
    pub ht: u32,
    /// Maximum aggregate bytes.
    pub maximum: u32,
    /// MPDU density as accepted by the target.
    pub density: u8,
    /// Rate-control capability flags.
    pub rate_caps: u32,
    /// Number of spatial streams.
    pub streams: u8,
    /// VHT capabilities.
    pub vht: u32,
    /// Negotiated PHY mode and channel geometry.
    pub channel: Channel,
    /// Legacy rate octets, basic rates marked in bit seven.
    pub legacy: &'a [u8],
    /// Supported HT MCS indices.
    pub mcs: &'a [u8],
    /// RX maximum, RX MCS map, TX maximum, TX MCS map.
    pub vht_rates: [u32; 4],
}
impl Association<'_> {
    /// Encode PEER_ASSOC including both padded byte arrays and VHT rates.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        if self.density > 16
            || self.legacy.len() > 128
            || self.mcs.len() > 128
            || self.aid > 2007
            || !(1..=4).contains(&self.streams)
            || self.flags.0 & !0x2e27_b817 != 0
            || self
                .flags
                .contains(Capabilities::DYNAMIC | Capabilities::STATIC)
        {
            return Err(PARAM);
        }
        let [vdev, lo, hi] = self.peer.words()?;
        let mode = self
            .channel
            .phy
            .mode(self.channel.definition)
            .ok_or(PARAM)?;
        let mut w = Command::new(out, cmd::PEER_ASSOC)?;
        #[rustfmt::skip]
        let fields=[
            lo,hi,vdev,u32::from(!self.reassociate),self.aid.into(),self.flags.0,self.capabilities.into(),
            self.listen.into(),self.ht,self.maximum,self.density.into(),self.rate_caps,self.streams.into(),
            self.vht,mode,0,0,self.legacy.len()as u32,self.mcs.len()as u32,
        ];
        w.words(tag::PEER_ASSOC_COMPLETE_CMD, &fields)?;
        w.bytes(ARRAY_BYTE, self.legacy)?;
        w.bytes(ARRAY_BYTE, self.mcs)?;
        w.words(tag::VHT_RATE_SET, &self.vht_rates)?;
        Ok(w.finish())
    }
}

/// WMI TLV hardware data ciphers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Cipher {
    /// Remove a pairwise key.
    Clear = 0,
    /// Temporal key and both MICs.
    Tkip = 2,
    /// 128- or 256-bit CCMP.
    Ccmp = 4,
    /// 128- or 256-bit GCMP.
    Gcmp = 9,
}

/// Install a host-negotiated key. The buffer remains the caller's
/// property. The driver retains no key material in the peer table.
/// For group-key removal use fresh replacement material as in Linux.
#[derive(Clone, Copy)]
pub struct Key<'a> {
    /// Address of the peer or the group key owner.
    pub peer: Peer,
    /// Hardware slot, zero through three.
    pub slot: u8,
    /// Group or pairwise slot.
    pub group: bool,
    /// Hardware encryption mode.
    pub cipher: Cipher,
    /// Key bytes, including both MICs for TKIP.
    pub material: &'a [u8],
}
impl Key<'_> {
    /// Build VDEV_INSTALL_KEY. Clear the command workspace after use.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        let len = self.material.len();
        let valid = match self.cipher {
            Cipher::Clear => len == 0 && !self.group,
            Cipher::Tkip => len == 32,
            Cipher::Ccmp | Cipher::Gcmp => matches!(len, 16 | 32),
        };
        if !valid || self.slot > 3 {
            return Err(PARAM);
        }
        let [vdev, lo, hi] = self.peer.words()?;
        let mut fields = [0u32; 23];
        fields[..6].copy_from_slice(&[
            vdev,
            lo,
            hi,
            self.slot.into(),
            self.group.into(),
            self.cipher as u32,
        ]);
        fields[20] = len as u32;
        if self.cipher == Cipher::Tkip {
            fields[21..].fill(8);
        }
        let mut w = Command::new(out, cmd::VDEV_INSTALL_KEY)?;
        w.words(tag::VDEV_INSTALL_KEY_CMD, &fields)?;
        w.bytes(ARRAY_BYTE, self.material)?;
        Ok(w.finish())
    }
}

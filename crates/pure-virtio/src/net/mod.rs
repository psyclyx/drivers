//! virtio-net (VIRTIO 1.2 §5.1; Linux `drivers/net/virtio_net.c`): the
//! feature policy of `virtnet_probe()`, the configuration space, link
//! status, the receive modes and the control queue.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | `virtio_net_hdr_v1`, `virtio_net_ctrl_hdr`, payload codecs, config offsets |
//! | [`rx`] | buffer sizing per mode, the mergeable reassembly state machine |
//! | [`tx`] | header for an offload request, the header+payload chain |
//! | [`ctrl`] | control-queue commands and the synchronous `exec` |
//!
//! [`NetDevice`] is the pure state `virtnet_probe()` derives from the
//! negotiated features and the configuration space: header length,
//! receive mode, queue pairs, MTU, MAC, link. The virtqueues themselves
//! are the caller's ([`crate::ring`]); this module says which index is
//! which ([`NetDevice::rx_queue`] etc.).

pub mod ctrl;
pub mod rx;
pub mod tx;
pub mod wire;

use pure_hw::flags;

use crate::ctrl::Controller;
use crate::error::{Error, Invalid};
use crate::features::Features;
use crate::net::rx::RxMode;
use crate::net::wire::{
    DUPLEX_FULL, DUPLEX_HALF, ETH_DATA_LEN, ETH_MAX_MTU, ETH_MIN_MTU, HDR_LEN_LEGACY, HDR_LEN_V1,
    S_ANNOUNCE, S_LINK_UP, config,
};
use crate::pci::{Kind, Transport};

flags! {
    /// `VIRTIO_NET_F_*` as a set.
    pub struct NetFeatures(u64) {
        /// Host handles packets with partial checksum.
        CSUM = 0, "VIRTIO_NET_F_CSUM";
        /// Guest handles packets with partial checksum.
        GUEST_CSUM = 1, "VIRTIO_NET_F_GUEST_CSUM";
        /// Dynamic offload configuration.
        CTRL_GUEST_OFFLOADS = 2, "VIRTIO_NET_F_CTRL_GUEST_OFFLOADS";
        /// Initial MTU advice.
        MTU = 3, "VIRTIO_NET_F_MTU";
        /// Host has given a MAC address.
        MAC = 5, "VIRTIO_NET_F_MAC";
        /// Legacy: host handles any GSO type.
        GSO = 6, "VIRTIO_NET_F_GSO";
        /// Guest can handle TSOv4.
        GUEST_TSO4 = 7, "VIRTIO_NET_F_GUEST_TSO4";
        /// Guest can handle TSOv6.
        GUEST_TSO6 = 8, "VIRTIO_NET_F_GUEST_TSO6";
        /// Guest can handle TSO with ECN.
        GUEST_ECN = 9, "VIRTIO_NET_F_GUEST_ECN";
        /// Guest can handle UFO.
        GUEST_UFO = 10, "VIRTIO_NET_F_GUEST_UFO";
        /// Host can handle TSOv4.
        HOST_TSO4 = 11, "VIRTIO_NET_F_HOST_TSO4";
        /// Host can handle TSOv6.
        HOST_TSO6 = 12, "VIRTIO_NET_F_HOST_TSO6";
        /// Host can handle TSO with ECN.
        HOST_ECN = 13, "VIRTIO_NET_F_HOST_ECN";
        /// Host can handle UFO.
        HOST_UFO = 14, "VIRTIO_NET_F_HOST_UFO";
        /// Host can merge receive buffers.
        MRG_RXBUF = 15, "VIRTIO_NET_F_MRG_RXBUF";
        /// `virtio_net_config.status` is valid.
        STATUS = 16, "VIRTIO_NET_F_STATUS";
        /// Control channel.
        CTRL_VQ = 17, "VIRTIO_NET_F_CTRL_VQ";
        /// Control channel RX mode support.
        CTRL_RX = 18, "VIRTIO_NET_F_CTRL_RX";
        /// Control channel VLAN filtering.
        CTRL_VLAN = 19, "VIRTIO_NET_F_CTRL_VLAN";
        /// Extra RX mode control.
        CTRL_RX_EXTRA = 20, "VIRTIO_NET_F_CTRL_RX_EXTRA";
        /// Guest can announce itself on the network.
        GUEST_ANNOUNCE = 21, "VIRTIO_NET_F_GUEST_ANNOUNCE";
        /// Multiqueue.
        MQ = 22, "VIRTIO_NET_F_MQ";
        /// Set MAC address through the control queue.
        CTRL_MAC_ADDR = 23, "VIRTIO_NET_F_CTRL_MAC_ADDR";
        /// Device-level statistics.
        DEVICE_STATS = 50, "VIRTIO_NET_F_DEVICE_STATS";
        /// Per-virtqueue notification coalescing.
        VQ_NOTF_COAL = 52, "VIRTIO_NET_F_VQ_NOTF_COAL";
        /// Notification coalescing.
        NOTF_COAL = 53, "VIRTIO_NET_F_NOTF_COAL";
        /// Guest can handle USOv4.
        GUEST_USO4 = 54, "VIRTIO_NET_F_GUEST_USO4";
        /// Guest can handle USOv6.
        GUEST_USO6 = 55, "VIRTIO_NET_F_GUEST_USO6";
        /// Host can handle USO.
        HOST_USO = 56, "VIRTIO_NET_F_HOST_USO";
        /// Hash report.
        HASH_REPORT = 57, "VIRTIO_NET_F_HASH_REPORT";
        /// Guest provides the exact `hdr_len`.
        GUEST_HDRLEN = 59, "VIRTIO_NET_F_GUEST_HDRLEN";
        /// RSS.
        RSS = 60, "VIRTIO_NET_F_RSS";
        /// Extended coalescing info.
        RSC_EXT = 61, "VIRTIO_NET_F_RSC_EXT";
        /// Standby for a failover device.
        STANDBY = 62, "VIRTIO_NET_F_STANDBY";
        /// Speed and duplex in the configuration.
        SPEED_DUPLEX = 63, "VIRTIO_NET_F_SPEED_DUPLEX";
    }
}

impl From<NetFeatures> for Features {
    fn from(f: NetFeatures) -> Self {
        Features(f.0)
    }
}

impl From<Features> for NetFeatures {
    fn from(f: Features) -> Self {
        NetFeatures(f.device().0)
    }
}

impl NetFeatures {
    /// `VIRTNET_FEATURES`: what Linux's `virtio_net` offers on a modern
    /// device (`features[]`), minus the UDP-tunnel bits above 64.
    pub const LINUX: Self = Self(
        Self::CSUM.0
            | Self::GUEST_CSUM.0
            | Self::MAC.0
            | Self::HOST_TSO4.0
            | Self::HOST_UFO.0
            | Self::HOST_TSO6.0
            | Self::HOST_ECN.0
            | Self::GUEST_TSO4.0
            | Self::GUEST_TSO6.0
            | Self::GUEST_ECN.0
            | Self::GUEST_UFO.0
            | Self::HOST_USO.0
            | Self::GUEST_USO4.0
            | Self::GUEST_USO6.0
            | Self::MRG_RXBUF.0
            | Self::STATUS.0
            | Self::CTRL_VQ.0
            | Self::CTRL_RX.0
            | Self::CTRL_VLAN.0
            | Self::GUEST_ANNOUNCE.0
            | Self::MQ.0
            | Self::CTRL_MAC_ADDR.0
            | Self::MTU.0
            | Self::CTRL_GUEST_OFFLOADS.0
            | Self::SPEED_DUPLEX.0
            | Self::STANDBY.0
            | Self::RSS.0
            | Self::HASH_REPORT.0
            | Self::NOTF_COAL.0
            | Self::VQ_NOTF_COAL.0
            | Self::GUEST_HDRLEN.0
            | Self::DEVICE_STATS.0,
    );
    /// `features_legacy[]`: `VIRTNET_FEATURES` plus `GSO` (and
    /// `VIRTIO_F_ANY_LAYOUT`, a transport bit; see [`wanted`]).
    pub const LINUX_LEGACY: Self = Self(Self::LINUX.0 | Self::GSO.0);
    /// What this crate implements: Linux's table minus the features that
    /// change the header or need code that is not here (RSS, hash report,
    /// coalescing, standby, statistics).
    pub const SUPPORTED: Self = Self(
        Self::LINUX_LEGACY.0
            & !(Self::RSS.0
                | Self::HASH_REPORT.0
                | Self::NOTF_COAL.0
                | Self::VQ_NOTF_COAL.0
                | Self::STANDBY.0
                | Self::DEVICE_STATS.0
                | Self::GUEST_HDRLEN.0),
    );
    /// The guest offloads `VIRTIO_NET_CTRL_GUEST_OFFLOADS_SET` controls
    /// (`guest_offloads[]`).
    pub const GUEST_OFFLOADS: Self = Self(
        Self::GUEST_TSO4.0
            | Self::GUEST_TSO6.0
            | Self::GUEST_ECN.0
            | Self::GUEST_UFO.0
            | Self::GUEST_CSUM.0
            | Self::GUEST_USO4.0
            | Self::GUEST_USO6.0,
    );
    /// `virtnet_check_guest_gso()`.
    #[must_use]
    pub const fn guest_gso(self) -> bool {
        self.intersects(Self(
            Self::GUEST_TSO4.0 | Self::GUEST_TSO6.0 | Self::GUEST_ECN.0 | Self::GUEST_UFO.0,
        )) || self.contains(Self(Self::GUEST_USO4.0 | Self::GUEST_USO6.0))
    }
}

/// The device-type features to ask for on `kind`: Linux's table filtered
/// to what this crate implements, plus `VIRTIO_F_ANY_LAYOUT` on legacy as
/// `features_legacy[]` has it.
#[must_use]
pub fn wanted(kind: Kind) -> Features {
    let f: Features = NetFeatures::SUPPORTED.into();
    match kind {
        Kind::Modern => f,
        Kind::Legacy => f | Features::ANY_LAYOUT,
    }
}

/// `virtnet_validate_features()`: every feature that needs the control
/// queue, with the one it needs.
const NEEDS_CTRL_VQ: [u32; 7] = [18, 19, 21, 22, 23, 60, 57];

/// `virtnet_validate()`: refuse control-queue features without the control
/// queue (`Invalid::FeatureDependency`); drop `MTU` when the device's MTU
/// is below `ETH_MIN_MTU`. Runs between [`Controller::negotiate`] and
/// [`Controller::features_ok`].
pub fn validate<X: Transport>(ctrl: &mut Controller<X>) -> Result<(), Error> {
    let f = ctrl.features();
    if !f.has(NetFeatures::CTRL_VQ.0.trailing_zeros()) {
        for bit in NEEDS_CTRL_VQ {
            if f.has(bit) {
                return Err(Invalid::FeatureDependency {
                    feature: bit,
                    needs: NetFeatures::CTRL_VQ.0.trailing_zeros(),
                }
                .into());
            }
        }
    }
    let mut refined = f;
    if f.contains(NetFeatures::MTU.into()) {
        let mtu = ctrl.read_config(|x| x.config_read16(config::MTU))?;
        if u32::from(mtu) < ETH_MIN_MTU {
            refined = refined.without(NetFeatures::MTU.into());
        }
    }
    if refined != f {
        ctrl.refine_features(refined)?;
    }
    Ok(())
}

/// Link duplex (`virtio_net_config.duplex`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Duplex {
    /// 0.
    Half,
    /// 1.
    Full,
    /// Anything else.
    Unknown,
}

/// What a configuration-change interrupt turned out to mean
/// (`virtnet_config_changed_work()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkEvent {
    /// The link state differs from the last read.
    pub changed: bool,
    /// The link is up now.
    pub up: bool,
    /// `VIRTIO_NET_S_ANNOUNCE`: the caller should send a gratuitous ARP
    /// (`netdev_notify_peers()`) and acknowledge with
    /// [`ctrl::announce_ack`].
    pub announce: bool,
}

/// The pure state of a virtio-net device after `virtnet_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NetDevice {
    features: NetFeatures,
    hdr_len: u32,
    rx_mode: RxMode,
    any_header_sg: bool,
    has_cvq: bool,
    max_queue_pairs: u16,
    curr_queue_pairs: u16,
    mtu: u16,
    max_mtu: u16,
    mac: Option<[u8; 6]>,
    status: u16,
    speed: u32,
    duplex: Duplex,
}

impl NetDevice {
    /// `virtnet_probe()`'s derivation from the negotiated features and the
    /// configuration space. `ctrl` must have passed `features_ok`.
    pub fn probe<X: Transport>(ctrl: &Controller<X>) -> Result<Self, Error> {
        let all = ctrl.features();
        let f = NetFeatures::from(all);
        // Find if host supports multiqueue/rss virtio_net device
        let mut max_queue_pairs = 1u16;
        if f.contains(NetFeatures::MQ) || f.contains(NetFeatures::RSS) {
            max_queue_pairs = ctrl.read_config(|x| x.config_read16(config::MAX_VIRTQUEUE_PAIRS))?;
        }
        // We need at least 2 queue's
        if !(wire::CTRL_MQ_VQ_PAIRS_MIN..=wire::CTRL_MQ_VQ_PAIRS_MAX).contains(&max_queue_pairs)
            || !f.contains(NetFeatures::CTRL_VQ)
        {
            max_queue_pairs = 1;
        }
        let mac = if f.contains(NetFeatures::MAC) {
            Some(ctrl.read_config(|x| {
                let mut m = [0u8; 6];
                for (i, b) in m.iter_mut().enumerate() {
                    *b = x.config_read8(config::MAC + i);
                }
                m
            })?)
        } else {
            None
        };
        let hdr_len = if f.contains(NetFeatures::MRG_RXBUF) || all.contains(Features::VERSION_1) {
            HDR_LEN_V1
        } else {
            HDR_LEN_LEGACY
        } as u32;
        let any_header_sg = all.contains(Features::ANY_LAYOUT) || all.contains(Features::VERSION_1);
        let has_cvq = f.contains(NetFeatures::CTRL_VQ);
        let (mtu, max_mtu, mtu_for_big) = if f.contains(NetFeatures::MTU) {
            let mtu = ctrl.read_config(|x| x.config_read16(config::MTU))?;
            if u32::from(mtu) < ETH_MIN_MTU {
                // Should never trigger: MTU was previously validated.
                return Err(Invalid::Length(u32::from(mtu)).into());
            }
            (mtu, mtu, u32::from(mtu))
        } else {
            (ETH_DATA_LEN as u16, ETH_MAX_MTU as u16, 0)
        };
        let rx_mode = if f.contains(NetFeatures::MRG_RXBUF) {
            RxMode::Mergeable
        } else if let Some(pages) = rx::big_packets(mtu_for_big, f.guest_gso()) {
            RxMode::Big { pages }
        } else {
            RxMode::Small
        };
        let mut dev = Self {
            features: f,
            hdr_len,
            rx_mode,
            any_header_sg,
            has_cvq,
            max_queue_pairs,
            curr_queue_pairs: max_queue_pairs,
            mtu,
            max_mtu,
            mac,
            status: S_LINK_UP,
            speed: wire::SPEED_UNKNOWN,
            duplex: Duplex::Unknown,
        };
        // virtnet_probe(): "Assume link up if device doesn't support
        // VIRTIO_NET_F_STATUS, otherwise get link status from config."
        if f.contains(NetFeatures::STATUS) {
            dev.status = ctrl.read_config(|x| x.config_read16(config::STATUS))? & S_LINK_UP;
        }
        if dev.status & S_LINK_UP != 0 {
            dev.update_settings(ctrl)?;
        }
        Ok(dev)
    }

    /// The negotiated device-type features.
    #[must_use]
    pub const fn features(&self) -> NetFeatures {
        self.features
    }
    /// `vi->hdr_len`: 12 (v1 / mergeable) or 10 (legacy).
    #[must_use]
    pub const fn hdr_len(&self) -> u32 {
        self.hdr_len
    }
    /// How receive buffers are posted.
    #[must_use]
    pub const fn rx_mode(&self) -> RxMode {
        self.rx_mode
    }
    /// `vi->mergeable_rx_bufs`.
    #[must_use]
    pub const fn mergeable(&self) -> bool {
        matches!(self.rx_mode, RxMode::Mergeable)
    }
    /// `vi->big_packets`.
    #[must_use]
    pub const fn big_packets(&self) -> bool {
        matches!(self.rx_mode, RxMode::Big { .. })
    }
    /// `vi->any_header_sg`: the header may share a descriptor with data.
    #[must_use]
    pub const fn any_header_sg(&self) -> bool {
        self.any_header_sg
    }
    /// Is there a control queue?
    #[must_use]
    pub const fn has_ctrl_queue(&self) -> bool {
        self.has_cvq
    }
    /// `vi->max_queue_pairs`.
    #[must_use]
    pub const fn max_queue_pairs(&self) -> u16 {
        self.max_queue_pairs
    }
    /// `vi->curr_queue_pairs`: the pairs the device was told to use.
    #[must_use]
    pub const fn curr_queue_pairs(&self) -> u16 {
        self.curr_queue_pairs
    }
    /// Record the result of a successful `VIRTIO_NET_CTRL_MQ_VQ_PAIRS_SET`
    /// (`vi->curr_queue_pairs = queue_pairs`); clamps to the maximum.
    pub fn set_curr_queue_pairs(&mut self, pairs: u16) {
        self.curr_queue_pairs = pairs.clamp(1, self.max_queue_pairs);
    }
    /// `dev->mtu`.
    #[must_use]
    pub const fn mtu(&self) -> u16 {
        self.mtu
    }
    /// `dev->max_mtu`.
    #[must_use]
    pub const fn max_mtu(&self) -> u16 {
        self.max_mtu
    }
    /// The MAC from the configuration space, if `VIRTIO_NET_F_MAC`; the
    /// caller picks a random one otherwise (`eth_hw_addr_random()`).
    #[must_use]
    pub const fn mac(&self) -> Option<[u8; 6]> {
        self.mac
    }
    /// `vi->status & VIRTIO_NET_S_LINK_UP`.
    #[must_use]
    pub const fn link_up(&self) -> bool {
        self.status & S_LINK_UP != 0
    }
    /// Speed in Mb/s, or [`wire::SPEED_UNKNOWN`].
    #[must_use]
    pub const fn speed(&self) -> u32 {
        self.speed
    }
    /// Duplex.
    #[must_use]
    pub const fn duplex(&self) -> Duplex {
        self.duplex
    }

    /// Queue index of receive queue `pair` (`vq2rxq`: `2 * pair`).
    #[must_use]
    pub const fn rx_queue(pair: u16) -> u16 {
        2 * pair
    }
    /// Queue index of transmit queue `pair` (`vq2txq`: `2 * pair + 1`).
    #[must_use]
    pub const fn tx_queue(pair: u16) -> u16 {
        2 * pair + 1
    }
    /// Queue index of the control queue (`2 * max_queue_pairs`), if any.
    #[must_use]
    pub const fn ctrl_queue(&self) -> Option<u16> {
        if self.has_cvq {
            Some(2 * self.max_queue_pairs)
        } else {
            None
        }
    }
    /// Total virtqueues (`virtnet_find_vqs()`: `2 * max_queue_pairs +
    /// has_cvq`).
    #[must_use]
    pub const fn num_queues(&self) -> u16 {
        2 * self.max_queue_pairs + self.has_cvq as u16
    }

    /// The length to post each receive buffer with on a ring of
    /// `ring_size`: `hdr_len + GOOD_PACKET_LEN` (small), the mergeable
    /// sizing without an EWMA, or the per-page chain length (big: the
    /// caller posts `hdr_len` + `pages` × 4 KiB as a chain).
    #[must_use]
    pub fn rx_buf_len(&self, ring_size: u16) -> u32 {
        match self.rx_mode {
            RxMode::Small => rx::small_buf_len(self.hdr_len),
            RxMode::Mergeable => {
                let min = rx::mergeable_min_buf_len(
                    self.hdr_len,
                    ring_size,
                    rx::mergeable_packet_len(false, u32::from(self.max_mtu)),
                );
                rx::mergeable_buf_len(self.hdr_len, min, min)
            }
            RxMode::Big { pages } => self.hdr_len + u32::from(pages) * wire::PAGE_SIZE,
        }
    }

    /// `virtnet_update_settings()`: speed and duplex from the configuration
    /// when `VIRTIO_NET_F_SPEED_DUPLEX`.
    pub fn update_settings<X: Transport>(&mut self, ctrl: &Controller<X>) -> Result<(), Error> {
        if !self.features.contains(NetFeatures::SPEED_DUPLEX) {
            return Ok(());
        }
        let (speed, duplex) = ctrl.read_config(|x| {
            (
                x.config_read32(config::SPEED),
                x.config_read8(config::DUPLEX),
            )
        })?;
        // ethtool_validate_speed: 0..=INT_MAX
        if i32::try_from(speed).is_ok() {
            self.speed = speed;
        }
        self.duplex = match duplex {
            DUPLEX_HALF => Duplex::Half,
            DUPLEX_FULL => Duplex::Full,
            _ => self.duplex,
        };
        Ok(())
    }

    /// `virtnet_config_changed_work()`: re-read the status after a
    /// configuration-change interrupt. Without `VIRTIO_NET_F_STATUS` nothing
    /// can change.
    pub fn config_changed<X: Transport>(
        &mut self,
        ctrl: &Controller<X>,
    ) -> Result<LinkEvent, Error> {
        if !self.features.contains(NetFeatures::STATUS) {
            return Ok(LinkEvent::default());
        }
        let v = ctrl.read_config(|x| x.config_read16(config::STATUS))?;
        let announce = v & S_ANNOUNCE != 0;
        // Ignore unknown (future) status bits
        let v = v & S_LINK_UP;
        let changed = v != self.status;
        self.status = v;
        if changed && v & S_LINK_UP != 0 {
            self.update_settings(ctrl)?;
        }
        Ok(LinkEvent {
            changed,
            up: v & S_LINK_UP != 0,
            announce,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feature_tables() {
        assert!(
            NetFeatures::LINUX
                .contains(NetFeatures::MRG_RXBUF | NetFeatures::MQ | NetFeatures::SPEED_DUPLEX)
        );
        assert!(!NetFeatures::LINUX.contains(NetFeatures::GSO));
        assert!(NetFeatures::LINUX_LEGACY.contains(NetFeatures::GSO));
        assert!(!NetFeatures::SUPPORTED.contains(NetFeatures::RSS));
        assert!(NetFeatures::SUPPORTED.contains(NetFeatures::CTRL_MAC_ADDR));
        assert!(wanted(Kind::Legacy).contains(Features::ANY_LAYOUT));
        assert!(!wanted(Kind::Modern).contains(Features::ANY_LAYOUT));
        assert_eq!(Features::from(NetFeatures::MQ).0, 1 << 22);
        assert_eq!(
            NetFeatures::from(Features::VERSION_1 | Features::bit(5)),
            NetFeatures::MAC
        );
        assert!(NetFeatures::GUEST_TSO4.guest_gso());
        assert!(
            !NetFeatures::GUEST_USO4.guest_gso(),
            "USO needs both v4 and v6"
        );
        assert!((NetFeatures::GUEST_USO4 | NetFeatures::GUEST_USO6).guest_gso());
        assert_eq!(NetDevice::rx_queue(3), 6);
        assert_eq!(NetDevice::tx_queue(3), 7);
        for bit in NEEDS_CTRL_VQ {
            assert!(NetFeatures::LINUX.0 & (1 << bit) != 0);
        }
    }
}

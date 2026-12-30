//! WMI service negotiation, host memory sizing and INIT.
//!
//! linux: ath10k/wmi-tlv.c `ath10k_wmi_tlv_op_pull_svc_rdy_ev`,
//! `ath10k_wmi_tlv_op_gen_init`, `ath10k_wmi_tlv_put_host_mem_chunks`,
//! ath10k/wmi.c `ath10k_wmi_event_service_ready_work`.
//! Qualcomm fw-api/fw/wmi_unified.h `wmi_service_available_event_fixed_param`.

use super::{
    Message, PARAM,
    ids::{cmd, id, tag},
    mac, malformed, status,
};
use crate::{
    Fault, Result, Unsupported,
    ce::valid_range,
    error::{MEMORY, PROTOCOL},
    htt,
};
use eth::MacAddr;
use hw::{BusAddr, ByteSource};
use qca_fw::wmi::{
    Tlvs,
    tag::{ARRAY_STRUCT, ARRAY_UINT32},
};

/// Host ABI version words, including the QCA namespace.
pub const ABI: [u32; 6] = [1 << 24, 53, 0x5f41_4351, 0x4c4d, 0, 0];
/// WMI_MAX_MEM_REQS.
pub const CHUNKS: usize = 16;
/// Number of supported virtual interfaces in the TLV profile.
pub const INTERFACES: u32 = 4;
/// Size of the peer table, including the self peer.
pub const PEERS: u32 = 33;
/// Wake-on-wireless pattern slots.
pub const WAKE_FILTERS: u32 = 22;
/// Maximum command length including the 24-bit WMI command header.
pub const INIT_BYTES: usize = 4 + 32 + 180 + 4 + CHUNKS * 20;

/// Firmware features used by this driver.
/// linux: enum wmi_tlv_service.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Feature {
    /// Transmit AP beacons from a template.
    Beacons = 0,
    /// Firmware scan engine.
    Scan = 1,
    /// Firmware roam scan.
    Roam = 2,
    /// Firmware beacon loss monitoring.
    BeaconMiss = 3,
    /// Station power save.
    StationSleep = 4,
    /// AP automatic power-save delivery.
    Uapsd = 6,
    /// Very high throughput rates.
    Vht = 8,
    /// Beacon IE change filters.
    BeaconFilter = 11,
    /// Wake-on-wireless.
    Wake = 13,
    /// ARP and Neighbor Solicitation.
    ArpNs = 16,
    /// Preferred network offload.
    NetworkList = 17,
    /// Group key refresh.
    Gtk = 18,
    /// Channel switch announcements reported by firmware.
    ChannelSwitch = 20,
    /// Station keep-alive.
    Keepalive = 29,
    /// Hardware TX encapsulation.
    Encap = 30,
    /// SAR power limits via per-band radio parameters.
    CoexSar = 50,
    /// Neighbor Awareness Networking discovery.
    Nan = 52,
    /// NAN data paths.
    NanData = 96,
    /// D0 wake-on-wireless handshake.
    D0 = 62,
    /// Firmware supplies receive buffers in delivery order.
    Reorder = 65,
    /// Station data receive offload to IPA.
    IpaStation = 67,
    /// AP ARP and Neighbor Solicitation.
    ApArpNs = 72,
    /// HTT management transport.
    ManagementHtt = 75,
    /// WMI management transport.
    ManagementWmi = 76,
    /// PEER_ASSOC_CONF events.
    ConfirmAssociation = 79,
    /// Protected management frame offload.
    Pmf = 81,
    /// Explicit peer and interface deletion confirmations.
    SyncDelete = 92,
    /// Multicast encapsulated in unicast frames.
    EnhancedMulticast = 101,
    /// Bulk multicast table management.
    MultipleMulticast = 108,
    /// Detailed per-peer throughput and receive chains.
    PeerStats = 116,
    /// Firmware regulatory database.
    Regulatory = 117,
    /// IEEE 802.11d country discovery offload.
    Dot11d = 118,
    /// Hardware broadcast/multicast filter.
    HardwareFilter = 119,
    /// Frequency in HTT transmit descriptors.
    OffchannelTid = 144,
    /// IEEE 802.11k automatic neighbor reports.
    NeighborReport = 148,
    /// TX data and management ACK RSSI.
    AckRssi = 174,
    /// Exclude the HTC header length even for compact HTT TX_FRM.
    UniformHttLength = 176,
    /// Firmware signal conversion to absolute dBm.
    Dbm = 178,
    /// Host memory chunks may reside above 4 GiB.
    WideAddress = 179,
    /// Which of the last beacons a station received.
    BeaconReception = 180,
    /// Multiple station interfaces performing roam scans concurrently.
    DualRoam = 233,
    /// Host can query the current roaming channel list.
    RoamChannels = 236,
}

/// Dense service bitmap covering the first 256 services.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Services([u32; 8]);
impl Services {
    /// Test an arbitrary service index.
    #[must_use]
    pub const fn enabled(self, n: u8) -> bool {
        self.0[(n / 32) as usize] & (1 << (n % 32)) != 0
    }
    /// Check a named service.
    #[must_use]
    pub const fn has(self, f: Feature) -> bool {
        self.enabled(f as u8)
    }
    /// Require one named service.
    pub fn require(self, f: Feature) -> Result<()> {
        if self.has(f) {
            Ok(())
        } else {
            Err(Unsupported::Service(f as u8).into())
        }
    }
    /// Decode an early SERVICE_AVAILABLE event. Extensions after
    /// segment 128 are outside the ath10k service table.
    pub fn available(&mut self, event: Message<'_>) -> Result<()> {
        if event.id != id::SERVICE_AVAILABLE {
            return Err(PROTOCOL);
        }
        let value = event.value(tag::SERVICE_AVAILABLE_EVENT, 20)?;
        match value.u32_at(0) {
            128 => {
                for i in 0..4 {
                    self.0[4 + i] = value.u32_at(4 + 4 * i);
                }
            }
            v if v >= 256 && v.is_multiple_of(128) => {}
            _ => return Err(PROTOCOL),
        }
        Ok(())
    }
    // WMI_SERVICE_IS_ENABLED takes just four bits per little-endian word.
    fn base(&mut self, b: &[u8]) -> Result<()> {
        if b.is_empty() || !b.len().is_multiple_of(4) {
            return Err(PROTOCOL);
        }
        self.0[..4].fill(0);
        for (i, v) in b.as_chunks::<4>().0.iter().take(32).enumerate() {
            self.0[i / 8] |= u32::from(v[0] & 15) << (i % 8 * 4);
        }
        Ok(())
    }
}

/// EEPROM regulatory limits reported for the physical device. The
/// caller still supplies the effective regulatory database.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Regulatory {
    /// Base domain.
    pub domain: u32,
    /// Extended domain.
    pub extended: u32,
    /// Regulatory capability words.
    pub caps: [u32; 2],
    /// Wireless mode flags.
    pub modes: u32,
    /// 2.4 GHz edge values as supplied by firmware.
    pub low_band: [u32; 2],
    /// 5 GHz edge values as supplied by firmware.
    pub high_band: [u32; 2],
}

/// One contiguous region of the caller's host memory arena.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Chunk {
    /// Target-selected request.
    pub id: u32,
    /// Start in bytes.
    pub offset: usize,
    /// Number of bytes.
    pub bytes: u32,
}

fn abi(b: &[u8]) -> Result<u32> {
    if ABI
        .iter()
        .enumerate()
        .any(|(i, &v)| i != 1 && b.u32_at(i * 4) != v)
    {
        return Err(Unsupported::Version.into());
    }
    Ok(b.u32_at(4))
}

/// Compute the size of a host memory request, including one peer/vdev
/// slot for the device when firmware requests table-relative sizing.
/// Every unit is rounded to a word before multiplication. The contiguous
/// memory flag is independent of the count selector. Each request uses
/// a single uninterrupted range of the caller's DMA arena.
/// linux: fw-api/fw/wlan_defs.h REQ_TO_HOST_FOR_CONT_MEMORY and
/// wmi_unified_tlv.c extract_host_mem_req_tlv.
#[must_use]
pub const fn chunk_bytes(unit: u32, flags: u32, count: u32) -> Option<u32> {
    const CONTIGUOUS: u32 = 1 << 3;
    let n = match flags & !CONTIGUOUS {
        0 => count,
        1 => INTERFACES + 1,
        2 | 4 => PEERS + 1,
        _ => return None,
    };
    if unit == 0 || unit > u32::MAX - 3 || n == 0 {
        return None;
    }
    unit.next_multiple_of(4).checked_mul(n)
}

/// Capabilities advertised before INIT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Advertisement {
    /// Firmware build.
    pub build: u32,
    /// ABI version word 1.
    pub version: u32,
    /// PHY capability word.
    pub phy: u32,
    /// Active RF chain count.
    pub chains: u32,
    /// HT capabilities.
    pub ht: u32,
    /// VHT capabilities.
    pub vht: u32,
    /// VHT rates.
    pub mcs: u32,
    /// Minimum and maximum TX power as reported.
    pub power: [i32; 2],
    /// System capability flags.
    pub system: u32,
    /// Advertised limit for beacon information elements.
    pub beacon_limit: u32,
    /// Advertised maximum scan channel count.
    pub scan_limit: u32,
    /// Hardware board family.
    pub board: u32,
    /// Domain and channel limits.
    pub regulatory: Regulatory,
    /// Compacted firmware features.
    pub services: Services,
    chunks: [Chunk; CHUNKS],
    count: usize,
    bytes: usize,
}
impl Advertisement {
    /// Parse SERVICE_READY with the previously received service segments.
    pub fn parse(event: Message<'_>, mut services: Services) -> Result<Self> {
        if event.id != id::SERVICE_READY {
            return Err(PROTOCOL);
        }
        let v = event.value(tag::SERVICE_READY_EVENT, 104)?;
        let r = event.value(tag::HAL_REG_CAPABILITIES, 36)?;
        let requests = event.value(ARRAY_STRUCT, 0)?;
        services.base(event.value(ARRAY_UINT32, 4)?)?;
        let count = v.u32_at(72) as usize;
        if count > CHUNKS || v.u32_at(36) == 0 {
            return Err(PROTOCOL);
        }
        let mut a = Self {
            build: v.u32_at(0),
            version: abi(&v[4..])?,
            phy: v.u32_at(28),
            chains: v.u32_at(36),
            ht: v.u32_at(40),
            vht: v.u32_at(44),
            mcs: v.u32_at(48),
            power: [v.u32_at(52).cast_signed(), v.u32_at(56).cast_signed()],
            system: v.u32_at(60),
            beacon_limit: v.u32_at(68),
            scan_limit: v.u32_at(76),
            board: v.u32_at(80),
            regulatory: Regulatory {
                domain: r.u32_at(0),
                extended: r.u32_at(4),
                caps: [r.u32_at(8), r.u32_at(12)],
                modes: r.u32_at(16),
                low_band: [r.u32_at(20), r.u32_at(24)],
                high_band: [r.u32_at(28), r.u32_at(32)],
            },
            services,
            chunks: [Chunk::default(); CHUNKS],
            count: 0,
            bytes: 0,
        };
        for entry in Tlvs::new(requests) {
            let item = entry.map_err(malformed)?;
            if item.tag != tag::WLAN_HOST_MEM_REQ || item.value.len() < 16 || a.count >= count {
                return Err(PROTOCOL);
            }
            let b = item.value;
            let id = b.u32_at(0);
            if a.chunks().iter().any(|c| c.id == id) {
                return Err(PROTOCOL);
            }
            let bytes = chunk_bytes(b.u32_at(4), b.u32_at(8), b.u32_at(12)).ok_or(PROTOCOL)?;
            a.chunks[a.count] = Chunk {
                id,
                offset: a.bytes,
                bytes,
            };
            a.bytes = a.bytes.checked_add(bytes as usize).ok_or(PROTOCOL)?;
            a.count += 1;
        }
        if a.count != count {
            return Err(PROTOCOL);
        }
        Ok(a)
    }

    /// Segments in request order.
    pub fn chunks(&self) -> &[Chunk] {
        &self.chunks[..self.count]
    }
    /// Required arena size. Four-byte alignment suffices.
    pub const fn bytes(&self) -> usize {
        self.bytes
    }

    /// Build INIT with the same reordering policy and descriptor count
    /// used by the data path. This does not modify the arena.
    pub fn init(
        &self,
        out: &mut [u8],
        arena: BusAddr,
        config: htt::Config,
        format: htt::Format,
    ) -> Result<usize> {
        if self.bytes != 0 && (!valid_range(arena, self.bytes) || !arena.is_aligned(4)) {
            return Err(MEMORY);
        }
        if self.bytes != 0 && arena.0 + (self.bytes as u64) > 1 << 32 {
            self.services.require(Feature::WideAddress)?;
        }
        if !config.rx.valid() || config.tx == 0 || matches!(format, htt::Format::Snap) {
            return Err(PARAM);
        }
        let firmware = self.services.has(Feature::Reorder);
        if (config.rx.reorder == htt::Reorder::Firmware) != firmware {
            return Err(Unsupported::Service(Feature::Reorder as u8).into());
        }
        let mut w = super::Command::new(out, cmd::INIT)?;
        let mut header = [0u32; 7];
        header[..6].copy_from_slice(&ABI);
        header[6] = self.count as u32;
        w.words(tag::INIT_CMD, &header)?;
        let offload = if firmware { INTERFACES } else { 0 };
        let mut caps = 1 << 9; // WMI_TLV_FLAG_MGMT_BUNDLE_TX_COMPL
        if self.services.has(Feature::AckRssi) {
            caps |= 1 << 18;
        }
        if self.services.has(Feature::UniformHttLength) {
            caps |= 1 << 19; // WMI_RSRC_CFG_FLAG_HTT_H2T_NO_HTC_HDR_LEN_IN_MSG_LEN
        }
        // wmi_tlv_resource_config. WCN3990 uses AST skid 16 and two WDS entries.
        #[rustfmt::skip]
        let resources:[u32;44]=[
            INTERFACES, PEERS, offload, offload, 2, PEERS*2, 16, 7, 7,
            100, 100, 100, 40, format as u32, 4, INTERFACES, INTERFACES, 8,
            0, 0, 0, 1024, 2, 0, 0, 0, 0, super::offload::GTK_PORTS as u32, u32::from(config.tx), 2,
            1, 32, 2, 5, WAKE_FILTERS, 6, 0, 1, 1, 0, 0, 0, 0, caps,
        ];
        w.words(tag::RESOURCE_CONFIG, &resources)?;
        let mut array = w.array(self.count * 20)?;
        for chunk in self.chunks() {
            let addr = arena.0 + chunk.offset as u64;
            array.words(
                tag::WLAN_HOST_MEMORY_CHUNK,
                &[chunk.id, addr as u32, chunk.bytes, (addr >> 32) as u32],
            )?;
        }
        Ok(w.finish())
    }
}

/// Successful unified READY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ready {
    /// ABI version word 1.
    pub version: u32,
    /// Unicast station address.
    pub mac: MacAddr,
}
impl Ready {
    /// Parse READY, including the target's INIT status.
    pub fn parse(event: Message<'_>) -> Result<Self> {
        if event.id != id::READY {
            return Err(PROTOCOL);
        }
        let v = event.value(tag::READY_EVENT, 36)?;
        status(event.id, v.u32_at(32))?;
        let version = abi(v)?;
        let mac = mac(&v[24..]);
        if !mac.is_valid() {
            return Err(Fault::Protocol.into());
        }
        Ok(Self { version, mac })
    }
}

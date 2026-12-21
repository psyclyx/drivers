//! Integrated WLAN copy engine layout. Pass [`configuration`] to the WLFW
//! client together with its mission mode request before starting SNOC.
//! Use [`Profile::configuration`] for the selected transport ABI.
//!
//! linux: ath10k/snoc.c `target_ce_config_wlan`, `target_service_to_ce_map_wlan`,
//! `target_shadow_reg_cfg_map`, qca-wifi-host-cmn/hif/src/ce/ce_assignment.h
//! `host_ce_config_wlan_adrastea`.

use Direction::{Both, HostOnly, In, Out};
use qca_fw::htc::svc;
use qmi::wlfw::{Configuration, Direction, Pipe, ServicePipe, Shadow};

/// Physical engine count.
pub const COUNT: usize = 12;
/// Number of queues the WLAN CPU owns.
pub const HOST: usize = 8;
/// Bytes of coherent read-index storage.
pub const INDEX_BYTES: usize = 4 * COUNT;
/// Frame capacity of a full-size Copy Engine transfer.
pub const FRAME: usize = 2048;
/// Maximum transfer on the HTT uplink.
pub const DATA: usize = 256;
/// Second HTT downlink service.
pub const HTT_DATA2_MSG: u16 = 0x301;
/// Third HTT downlink service.
pub const HTT_DATA3_MSG: u16 = 0x302;
/// WDI_IPA_TX_SVC in fw-api/fw/htc_services.h.
pub const WDI_IPA_TX: u16 = 0x500;

/// CE_ATTR_DIS_INTR. CE4 is reaped by polling the DDR read index.
const POLLED: u32 = 1 << 3;
const fn pipe(number: u32, direction: Direction, entries: u32, max_bytes: u32, flags: u32) -> Pipe {
    Pipe {
        number,
        direction,
        entries,
        max_bytes,
        flags,
    }
}
const TARGET: [Pipe; COUNT] = [
    pipe(0, Out, 32, 2048, 0),
    pipe(1, In, 32, 2048, 0),
    pipe(2, In, 64, 2048, 0),
    pipe(3, Out, 32, 2048, 0),
    pipe(4, Out, 256, 256, POLLED),
    pipe(5, Out, 1024, 64, POLLED),
    pipe(6, Both, 32, 16384, 0),
    pipe(7, HostOnly, 0, 0, POLLED),
    pipe(8, In, 32, 2048, 0),
    pipe(9, In, 32, 2048, 0),
    pipe(10, In, 32, 2048, 0),
    pipe(11, In, 32, 2048, 0),
];
const fn route(service: u16, direction: Direction, pipe: u32) -> ServicePipe {
    ServicePipe {
        service: service as u32,
        direction,
        pipe,
    }
}
// linux: qca-wifi-host-cmn/hif/src/ce/ce_main.c. CE5 is reserved
// for the WDI data path in the Adrastea service table.
const ROUTES: [ServicePipe; 21] = routes(svc::TEST_RAW_STREAMS);
const ADRASTEA: [ServicePipe; 21] = routes(WDI_IPA_TX);
const fn routes(ce5: u16) -> [ServicePipe; 21] {
    [
        route(svc::WMI_DATA_VO, Out, 3),
        route(svc::WMI_DATA_VO, In, 2),
        route(svc::WMI_DATA_BK, Out, 3),
        route(svc::WMI_DATA_BK, In, 2),
        route(svc::WMI_DATA_BE, Out, 3),
        route(svc::WMI_DATA_BE, In, 2),
        route(svc::WMI_DATA_VI, Out, 3),
        route(svc::WMI_DATA_VI, In, 2),
        route(svc::WMI_CONTROL, Out, 3),
        route(svc::WMI_CONTROL, In, 2),
        route(svc::RSVD_CTRL, Out, 0),
        route(svc::RSVD_CTRL, In, 2),
        route(svc::TEST_RAW_STREAMS, Out, 0),
        route(svc::TEST_RAW_STREAMS, In, 2),
        route(svc::HTT_DATA_MSG, Out, 4),
        route(svc::HTT_DATA_MSG, In, 1),
        route(ce5, Out, 5),
        route(HTT_DATA2_MSG, In, 9),
        route(HTT_DATA3_MSG, In, 10),
        route(svc::PKT_LOG, In, 11),
        route(0, Direction::None, 0),
    ]
}
const fn shadow(engine: u16, offset: u16) -> Shadow {
    Shadow { engine, offset }
}
const SHADOW: [Shadow; 12] = [
    shadow(0, 0x3c),
    shadow(3, 0x3c),
    shadow(4, 0x3c),
    shadow(5, 0x3c),
    shadow(7, 0x3c),
    shadow(1, 0x40),
    shadow(2, 0x40),
    shadow(7, 0x40),
    shadow(8, 0x40),
    shadow(9, 0x40),
    shadow(10, 0x40),
    shadow(11, 0x40),
];

/// Target-side WLAN_CFG parameters, including the terminating zero route.
/// The host programs its DDR index base through the CE wrapper.
#[must_use]
pub const fn configuration() -> Configuration<'static> {
    Configuration {
        version: None,
        engines: &TARGET,
        routes: &ROUTES,
        shadow: Some(&SHADOW),
        shadow_v2: None,
        read_indices: None,
        msi: None,
    }
}

/// Firmware transport ABI. Use the same value for WLFW, the SNOC
/// controller and its HTT data rings throughout a firmware generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Profile {
    /// Upstream SNOC. CE1, CE9 and CE10 share an HTC service.
    Ath10k,
    /// ICNSS2 Adrastea with 64-bit HTT and the HeliumPlus RX descriptor.
    /// The two secondary receive services connect even with steering off.
    Adrastea {
        /// Allow firmware to distribute ordered receive lists over three CEs.
        steering: bool,
        /// Maximum records per receive indication, from 4 through 32.
        max_msdus: u8,
        /// Request the extended status and frame classes used with packet logging.
        extended: bool,
    },
}
impl Profile {
    /// Ordinary data operation, one active downlink. linux: cfg_legacy_dp.h.
    pub const ADRASTEA: Self = Self::Adrastea {
        steering: false,
        max_msdus: 32,
        extended: false,
    };
    /// WLFW service routes for the chosen ABI.
    #[must_use]
    pub const fn configuration(self) -> Configuration<'static> {
        let mut config = configuration();
        if self.separate_endpoints() {
            config.routes = &ADRASTEA;
        }
        config
    }
    /// Whether CE9 and CE10 have their own HTC endpoint IDs.
    #[must_use]
    pub const fn separate_endpoints(self) -> bool {
        matches!(self, Self::Adrastea { .. })
    }
    /// Whether the firmware receives a supported indication bound.
    #[must_use]
    pub const fn valid(self) -> bool {
        matches!(
            self,
            Self::Ath10k
                | Self::Adrastea {
                    max_msdus: 4..=32,
                    ..
                }
        )
    }
}

/// Host-owned copy engine. Engines 5 and 8 belong to IPA, 6 to
/// firmware and 7 to the diagnostic transport.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Engine {
    /// Endpoint zero uplink.
    Control = 0,
    /// Primary HTT downlink.
    Data = 1,
    /// Control and WMI events.
    Event = 2,
    /// WMI commands.
    Command = 3,
    /// HTT commands and data.
    Transmit = 4,
    /// Second HTT downlink.
    Data2 = 9,
    /// Third HTT downlink.
    Data3 = 10,
    /// Packet log downlink.
    Log = 11,
}
impl Engine {
    /// Host allocation order.
    pub const ALL: [Self; HOST] = [
        Self::Control,
        Self::Data,
        Self::Event,
        Self::Command,
        Self::Transmit,
        Self::Data2,
        Self::Data3,
        Self::Log,
    ];
    /// Incoming message queues, in service priority order.
    pub const RX: [Self; 5] = [Self::Event, Self::Data, Self::Data2, Self::Data3, Self::Log];
    /// Outgoing message queues.
    pub const TX: [Self; 3] = [Self::Control, Self::Command, Self::Transmit];
    /// Convert an interrupt line number to its host-owned engine.
    #[must_use]
    pub const fn from_id(id: u8) -> Option<Self> {
        match id {
            0..=4 => Some(Self::ALL[id as usize]),
            9..=11 => Some(Self::ALL[id as usize - 4]),
            _ => None,
        }
    }
    /// Index in [`Self::ALL`].
    #[must_use]
    pub const fn index(self) -> usize {
        let id = self as usize;
        if id < 5 { id } else { id - 4 }
    }
    /// Host to target.
    #[must_use]
    pub const fn source(self) -> bool {
        matches!(self, Self::Control | Self::Command | Self::Transmit)
    }
    /// Maximum transfer in bytes.
    #[must_use]
    pub const fn capacity(self) -> usize {
        if matches!(self, Self::Transmit) {
            DATA
        } else {
            FRAME
        }
    }
    /// This engine's bit in a host interrupt bitmap.
    #[must_use]
    pub const fn bit(self) -> u16 {
        1u16 << (self as u8)
    }
}

/// Host ring depths in [`Engine::ALL`] order. Every queue keeps one
/// descriptor vacant. CE4 needs at least two usable descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Depths(pub [u16; HOST]);
impl Depths {
    /// SNOC host queue depths for the active engines.
    pub const LINUX: Self = Self([16, 512, 64, 32, 2048, 512, 512, 512]);
    /// ICNSS2 host queue depths with the larger CE2 event ring.
    pub const ADRASTEA: Self = Self([16, 512, 128, 32, 2048, 512, 512, 512]);
    /// Number of descriptors for an engine.
    #[must_use]
    pub const fn entries(self, id: Engine) -> u16 {
        self.0[id.index()]
    }
    /// Bytes of DMA storage including per-slot staging.
    #[must_use]
    pub const fn bytes(self, id: Engine) -> usize {
        (16 + id.capacity()) * self.entries(id) as usize
    }
    /// True if the sizes fit the CE index fields and gather path.
    #[must_use]
    pub fn valid(self) -> bool {
        self.0.iter().all(|&n| n >= 2 && n.is_power_of_two()) && self.entries(Engine::Transmit) >= 4
    }
}

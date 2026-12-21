//! Independent BOOKER NCI and PCIe fullmac model. Bind BAR0 at zero,
//! the second BAR at [`TCM`] and configuration via [`Function`].
//! The model parses reverse TLVs, publishes firmware IPC, follows host
//! descriptors through DMA and returns control, TX and RX completions.
//! Firmware images, RF and cryptography are not emulated.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use brcmfmac::{
    Features,
    regs::{self as r, config as c},
    wire::firmware::{POINTER, RAM_BASE},
};
use hw::{BusAddr, Instant, PciConfig, PciId, pci::vendor, time::us};
use sim::{Ctx, Device, Presence, Sim, Width, pci::ConfigBytes};
use std::{
    collections::{BTreeMap, VecDeque},
    time::Duration,
};
mod firmware;
mod station;
use firmware::Queues;
pub use station::{
    AccessLink, AccessPoint, Actions, Art, Direct, DirectGroup, FineTiming, MultiLink, Nan,
    PacketFilter, PfnVersion, Preferred, Signal, Station, TargetWake, TimingFormat, Transmission,
    WakeSession,
};

/// Offset of the model's TCM mapping.
pub const TCM: usize = 0x8000;
/// Synthetic shared structure address.
pub const SHARED: u32 = POINTER + 4 - 0x800;
const EWP: u32 = SHARED + 0x100;
const INFO: u32 = SHARED - 0x100;
const RINGS: u32 = INFO - 0x100;
const INDEX: u32 = RINGS - 0x400;
const H2D: u32 = SHARED - 0x20;
const D2H: u32 = SHARED - 0x1c;
const OOB: u32 = 0x1801_c000;
const EROM: u32 = OOB + 0x1020;
const ARM: u32 = OOB + 0x1c8;
const RAM: u32 = OOB + 0x248;
const ARM_WRAP: u32 = 0x1812_0000;
const MEM_WRAP: u32 = 0x1812_1000;
const PMNI: u32 = 0x1812_2000;
const BANKS: u32 = 0x1800_e000;

/// Firmware advertisement and silicon settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// PCI ID.
    pub id: PciId,
    /// Silicon ID.
    pub chip: u16,
    /// Silicon revision.
    pub revision: u8,
    /// PCIe revision.
    pub pcie: u8,
    /// ROM authentication required.
    pub secure: bool,
    /// BAR1 size in bytes.
    pub tcm_bytes: u32,
    /// Shared IPC revision.
    pub version: u8,
    /// Capabilities.
    pub features: Features,
    /// Second shared flags word. Bits 21 and 22 offer CSO and
    /// extended work items.
    pub flags2: u32,
    /// Extended TX tags available to the host.
    pub tags: u32,
    /// RX and event headroom.
    pub headroom: u16,
    /// Delay from CPU release to IPC.
    pub boot: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: PciId::new(vendor::BROADCOM, 0x4438),
            chip: 0x4390,
            revision: 5,
            pcie: 130,
            secure: true,
            tcm_bytes: 0x10_0000,
            version: 9,
            flags2: 0,
            tags: 0,
            features: Features::DMA_INDEX
                | Features::SHORT
                | Features::READY
                | Features::DAR
                | Features::IDLE_FLOW
                | Features::INBAND,
            headroom: 8,
            boot: us(80),
        }
    }
}

/// Persistent faults. Select one at a time using [`BrcmfmacModel::inject`].
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Normal operation.
    #[default]
    None,
    /// PCI configuration write to the RAM window has no effect.
    Window,
    /// Drop restoration of the CIS aperture selector.
    CisRestore,
    /// Drop posted writes to the device-to-host mailbox mask.
    Mask,
    /// Wait for WLAN power forever.
    Domain,
    /// Suppress writes to the fast power register.
    PowerRequest,
    /// Suppress independent direct-access register requests.
    DirectRequest,
    /// Core DMP write dropped.
    Clock,
    /// Wrapper reset stuck.
    Reset,
    /// Corrupt one downloaded word.
    Download,
    /// CPU stalls during boot.
    Boot,
    /// Publish a boot ROM status and withhold firmware readiness.
    Verification {
        /// Signed BL_E_* value.
        status: i32,
        /// Validation stage.
        stage: u16,
    },
    /// Publish an unaligned pointer.
    Pointer,
    /// Replace the IPC 9 early startup report.
    Startup {
        /// Version of the initialization record.
        version: u8,
        /// Initialization state.
        state: u8,
    },
    /// Signal a trap in the shared area.
    Trap,
    /// Invalid ring structure pointer.
    Rings,
    /// Leave submissions outstanding.
    Pause,
    /// Hold a completion continuation after publishing its head.
    HoldExtension,
    /// Duplicate the first packet ID in the last record.
    DuplicateAggregate,
    /// Replace the number of packet records in the head.
    AggregateCount(u8),
    /// Ignore the host aggregation capability byte.
    RefuseAggregation,
    /// Report a bogus packet ID.
    Packet,
    /// Report an excessive RX length.
    Length,
    /// Mismatch the command transaction.
    Transaction,
    /// Delay the final completion dword.
    Split(Duration),
    /// Reject a flow state change.
    Flow,
    /// Leave the legacy host mailbox busy.
    Mailbox,
    /// Ignore sleep commands.
    Sleep,
}

/// PCI configuration routed into the model. For host bridge tests,
/// mirror the writable vendor fields with [`BrcmfmacModel::config_write`].
#[derive(Clone)]
pub struct Function(pub Sim<BrcmfmacModel>);
impl PciConfig for Function {
    fn read32(&self, offset: u16) -> u32 {
        self.0.with_device(|model, _| model.config_read(offset))
    }
    fn write32(&self, offset: u16, value: u32) {
        self.0
            .with_device(|model, _| model.config_write(offset, value));
    }
}

/// Sparse memory keeps short boot fixtures inexpensive.
#[derive(Default)]
struct Memory(BTreeMap<u32, u8>);
impl Memory {
    fn write(&mut self, addr: u32, bytes: &[u8]) {
        for (i, &b) in bytes.iter().enumerate() {
            self.0.insert(addr + i as u32, b);
        }
    }
    fn get<const N: usize>(&self, addr: u32) -> [u8; N] {
        std::array::from_fn(|i| self.0.get(&(addr + i as u32)).copied().unwrap_or(0))
    }
    fn word(&self, addr: u32) -> u32 {
        u32::from_le_bytes(self.get(addr))
    }
    fn half(&self, addr: u32) -> u16 {
        u16::from_le_bytes(self.get(addr))
    }
    fn put(&mut self, addr: u32, val: u32) {
        self.write(addr, &val.to_le_bytes());
    }
}

enum Boot {
    Plain,
    Signed(u32),
}

/// Standalone endpoint.
pub struct BrcmfmacModel {
    cfg: ModelConfig,
    present: Presence,
    fault: Fault,
    pci: ConfigBytes,
    backplane: BTreeMap<u32, u32>,
    power: u32,
    direct: u32,
    status: u32,
    mask: u32,
    ram: Memory,
    start: Option<Instant>,
    regulators: Vec<(u32, u32)>,
    resets: Vec<u32>,
    ready: u32,
    queues: Queues,
    /// Captured Ethernet frames in transmit order.
    pub transmitted: Vec<Vec<u8>>,
    /// Captured ART data MPDUs, before a radio-appended FCS.
    pub radio_transmitted: Vec<Vec<u8>>,
    /// Observed TX descriptors including every extension and pad byte.
    pub tx_posts: Vec<Vec<u8>>,
    /// Optional firmware command interpreter. Explicitly queued replies
    /// take precedence. Only use synthetic credentials with this model.
    pub station: Option<Station>,
    /// Captured WLC command number and input bytes.
    pub commands: Vec<(u32, Vec<u8>)>,
    /// Queued status and payload for the next control commands.
    pub replies: VecDeque<(i16, Vec<u8>)>,
    /// Mailbox requests in host submission order.
    pub mailbox: Vec<u32>,
}
impl Default for BrcmfmacModel {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}

fn directory(pcie: u8) -> BTreeMap<u32, u32> {
    let mut regs = BTreeMap::new();
    // Two cores share an APB interface. A chip reset must skip it.
    for (at, value) in [
        (0x140, 0x3c | (u32::from(pcie) << 12)),
        (0x144, 0x1000),
        (0x1c0, 0x4047),
        (0x1c4, 0x2000),
        (0x240, 0xc049),
        (0x244, 0x2000),
    ] {
        regs.insert(OOB + at, value);
    }
    let words = [
        0x1811_0000,
        0x2020_0140,
        0x1800_2004,
        ARM_WRAP,
        0x1400_01c0,
        PMNI,
        0x2030_01c0,
        0x1800_a004,
        MEM_WRAP,
        0x1400_0240,
        PMNI,
        0x0030_0240,
        BANKS | 4,
        u32::MAX,
    ];
    for (i, v) in words.into_iter().enumerate() {
        regs.insert(EROM + i as u32 * 4, v);
    }
    regs.insert(BANKS, 0x0102_0000);
    regs.insert(BANKS + 0x40, 0x7f);
    regs
}

impl BrcmfmacModel {
    /// Construct a cold device.
    pub fn new(cfg: ModelConfig) -> Self {
        let pci = ConfigBytes::new().with_id(cfg.id).with_class(0x02_8000);
        pci.set32(c::SUBSYSTEM_CONTROL, 0x80080);
        Self {
            cfg,
            present: Presence::new(TCM + cfg.tcm_bytes as usize),
            fault: Fault::None,
            pci,
            backplane: directory(cfg.pcie),
            power: 0,
            direct: 0,
            status: 0,
            mask: 0,
            ram: Memory::default(),
            start: None,
            regulators: Vec::new(),
            resets: Vec::new(),
            ready: 0,
            queues: Queues::default(),
            transmitted: Vec::new(),
            radio_transmitted: vec![],
            tx_posts: vec![],
            station: None,
            commands: Vec::new(),
            replies: VecDeque::new(),
            mailbox: Vec::new(),
        }
    }
    /// Construction settings.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Seed fast and direct-access domain votes before attaching.
    pub fn seed_requests(&mut self, primary: u8, direct: u8) {
        self.power = u32::from(primary & 0x7f) * 0x1_0100;
        self.direct = u32::from(direct & 0x7f) * 0x1_0100;
    }
    /// PCIe core and direct-access request fields, excluding status.
    pub const fn power_requests(&self) -> (u8, u8) {
        (
            (self.power >> 8) as u8 & 0x7f,
            (self.direct >> 8) as u8 & 0x7f,
        )
    }
    /// Select a fault, or clear one.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = fault;
    }
    /// Signal a live firmware halt using the negotiated DMA channel
    /// or shared status bits. Stop producing queue completions.
    pub fn trap(&mut self, cx: &mut Ctx) {
        if !self.running() {
            return;
        }
        if self.ram.word(SHARED + 84) & (1 << 17) != 0 {
            let address = BusAddr(u64::from_le_bytes(self.ram.get(SHARED + 88)));
            cx.write_u32_le(address, (1 << 28) | (1 << 29));
        } else {
            self.ram.put(SHARED, self.ram.word(SHARED) | (1 << 10));
        }
        self.halt();
    }
    /// Lose the firmware and its IPC records without losing PCI access.
    pub fn restart(&mut self) {
        if !self.running() {
            return;
        }
        self.ram.put(POINTER, 0);
        self.halt();
    }
    /// Simulate a reboot that republishes the same firmware ID,
    /// pointer and features before the host checks for a reset.
    pub fn republish(&mut self) {
        if self.running() {
            self.retire_queues();
            self.publish();
        }
    }
    fn retire_queues(&mut self) {
        self.queues = Queues::default();
        if let Some(s) = self.station.as_mut() {
            s.retire();
        }
    }
    fn halt(&mut self) {
        self.start = None;
        self.retire_queues();
        self.backplane.insert(ARM, 0x21);
        self.status |= 1;
    }
    /// Accesses subsequently float high. Interrupts and in-flight DMA
    /// stop, including delayed completion markers.
    pub fn vanish(&mut self) {
        self.present.vanish();
        self.start = None;
        self.retire_queues();
    }
    /// Read endpoint configuration.
    pub fn config_read(&self, offset: u16) -> u32 {
        if !self.present.accepts(0, Width::W32) {
            return u32::MAX;
        }
        self.pci.get32(offset)
    }
    /// Apply configuration, including the indirect PMU path.
    pub fn config_write(&mut self, offset: u16, value: u32) {
        if !self.present.accepts(0, Width::W32)
            || (offset == c::BAR1_WIN && self.fault == Fault::Window)
            || (offset == c::CORE2_WIN && self.fault == Fault::CisRestore && value != 0x1801_1000)
        {
            return;
        }
        if offset == c::INDBP_DATA && self.pci.get32(c::SUBSYSTEM_CONTROL) & 0x40 != 0 {
            self.regulators.push((
                self.pci.get32(c::BAR0_WIN) + self.pci.get32(c::INDBP_ADDR),
                value,
            ));
        }
        self.pci.set32(offset, value);
    }
    /// Indirect PMU writes.
    pub fn regulators(&self) -> &[(u32, u32)] {
        &self.regulators
    }
    /// Addresses of reset wrappers acted upon in order.
    pub fn resets(&self) -> &[u32] {
        &self.resets
    }
    /// Sample a RAM word for tests.
    pub fn word(&self, address: u32) -> u32 {
        self.ram.word(address)
    }
    /// Firmware doorbell-one count including resume and legacy mailbox.
    pub const fn ready(&self) -> u32 {
        self.ready
    }
    /// Whether ARM is up and running.
    pub fn running(&self) -> bool {
        self.present.is_present() && self.backplane.get(&ARM) == Some(&1)
    }
    /// Program synthetic BCM4390 identification records. The device
    /// exposes these records on reads through the secondary aperture.
    pub fn module_records(&mut self, bytes: &[u8; 88]) {
        for (i, word) in bytes.as_chunks::<4>().0.iter().enumerate() {
            self.backplane
                .insert(0x1801_115c + i as u32 * 4, u32::from_le_bytes(*word));
        }
    }
    /// Change a directory word to exercise malformed descriptors.
    pub fn erom(&mut self, index: u32, value: u32) {
        self.backplane.insert(EROM + index * 4, value);
    }

    fn dma_enabled(&self) -> bool {
        self.running() && self.pci.get32(4) & 4 != 0
    }
    fn image(&self) -> Option<Boot> {
        let token = self.ram.word(POINTER);
        if token as u16 != !((token >> 16) as u16) {
            return None;
        }
        let top = POINTER - (token & 0xffff) * 4;
        if self.ram.word(top - 4) != 0xfeed_c0de || self.ram.word(top - 8) != 128 {
            return None;
        }
        if !self.cfg.secure {
            return (self.ram.word(0) == self.ram.word(RAM_BASE)).then_some(Boot::Plain);
        }
        let mut end = top - 136;
        let mut record = |expected: u32| {
            let check = self.ram.word(end - 8);
            let bytes = check & 0xffff;
            if bytes & 3 != 0
                || self.ram.word(end - 4) != expected
                || (check >> 16) ^ bytes != 0xffff
            {
                return None;
            }
            end -= bytes + 8;
            Some((end, bytes))
        };
        let (sig, size) = record(0xfeed_fe51)?;
        let (status, 40) = record(0xfeed_fe54)? else {
            return None;
        };
        let (map, 88) = record(0xfeed_fe53)? else {
            return None;
        };
        let (limit, 0) = record(0xfeed_0e2d)? else {
            return None;
        };
        let word = |off: u32| self.ram.word(map + off);
        let body = word(44);
        if size == 0
            || word(32) != status
            || word(36) != status + 40
            || word(40) != RAM_BASE
            || !(RAM_BASE + 4..limit).contains(&body)
            || word(48) != sig
            || word(52) != sig + size
            || word(56) != body.next_multiple_of(4) + 4096
            || word(60) != word(56) + 65536
            || word(60) > limit
        {
            return None;
        }
        Some(Boot::Signed(status))
    }

    fn publish(&mut self) {
        let fault = self.fault;
        let features = self.cfg.features.0 | if fault == Fault::Trap { 1 << 10 } else { 0 };
        self.ram.put(SHARED, features | u32::from(self.cfg.version));
        self.ram.put(SHARED + 128, EWP);
        let init = match fault {
            Fault::Startup { version, state } => u32::from(version) | (u32::from(state) << 8),
            _ => 0x201,
        };
        self.ram.put(EWP, init);
        for addr in [
            SHARED + 84,
            SHARED + 88,
            SHARED + 92,
            SHARED + 132,
            SHARED + 136,
            H2D,
            D2H,
        ] {
            self.ram.put(addr, 0);
        }
        self.ram.put(SHARED + 28, 0x12ab_3456);
        self.ram.put(SHARED + 32, 128 << 16);
        self.ram.put(SHARED + 36, u32::from(self.cfg.headroom));
        self.ram.put(SHARED + 80, self.cfg.flags2);
        self.ram.put(SHARED + 124, self.cfg.tags);
        self.ram.put(SHARED + 40, H2D);
        self.ram.put(SHARED + 44, D2H);
        self.ram.put(
            SHARED + 48,
            if fault == Fault::Rings { POINTER } else { INFO },
        );
        self.ram.put(INFO, RINGS);
        for i in 0..4 {
            self.ram.put(INFO + 4 + i * 4, INDEX + i * 0x100);
        }
        self.ram.put(INFO + 52, 16 | (18 << 16));
        self.ram.put(INFO + 56, 3 | (4 << 16));
        self.ram
            .put(POINTER, SHARED + u32::from(fault == Fault::Pointer));
    }
    fn core(&mut self, cx: &mut Ctx, addr: u32, v: u32) {
        if matches!(addr, ARM | RAM) && self.fault == Fault::Clock {
            return;
        }
        let prev = self.backplane.insert(addr, v);
        if addr == ARM {
            if v == 1
                && prev == Some(0x21)
                && self.fault != Fault::Boot
                && self.power & 0x300 == 0x200
                && (self.cfg.pcie < 68 || self.direct & 0x200 != 0)
                && let Some(image) = self.image()
            {
                if let (Boot::Signed(addr), Fault::Verification { status, stage }) =
                    (image, self.fault)
                {
                    self.ram.put(addr, status.cast_unsigned());
                    self.ram.put(addr + 4, u32::from(stage));
                    return;
                }
                let at = cx.now() + self.cfg.boot;
                self.start = Some(at);
                cx.wake_at(at);
            } else if v != 1 {
                self.start = None;
                self.retire_queues();
            }
        }
    }
}
impl Device for BrcmfmacModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(value) = self.present.guard(offset, width) {
            return value;
        }
        sim::catch_up(self, cx);
        if offset >= TCM {
            let addr = self.pci.get32(c::BAR1_WIN) + (offset - TCM) as u32;
            return u64::from_le_bytes(self.ram.get(addr)) & width.mask();
        }
        let value = match offset {
            0..=0xfff => self
                .backplane
                .get(&(self.pci.get32(c::BAR0_WIN) + offset as u32))
                .copied()
                .unwrap_or(0),
            0x1140 => self
                .backplane
                .get(&self.pci.get32(c::BAR0_WIN2))
                .copied()
                .unwrap_or(0),
            0x4000..=0x4fff => self
                .backplane
                .get(
                    &(self
                        .pci
                        .get32(c::CORE2_WIN)
                        .wrapping_add((offset - 0x4000) as u32)),
                )
                .copied()
                .unwrap_or(0),
            o if o == r::CHIP_ID.offset => {
                0x6000_0000 | u32::from(self.cfg.revision) << 16 | u32::from(self.cfg.chip)
            }
            o if o == r::EROM_PTR.offset => EROM,
            o if o == r::DAR_SECURITY_STATUS.offset => u32::from(self.cfg.secure) << 1,
            o if o == r::POWER_CONTROL.offset => self.power,
            o if o == r::DAR_POWER_CONTROL.offset => self.direct,
            o if o == r::MAILBOX_INT.offset => self.status,
            o if o == r::MAILBOX_MASK.offset => self.mask,
            _ => 0,
        };
        u64::from(value)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.present.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        let v = value as u32;
        if offset >= TCM {
            let addr = self.pci.get32(c::BAR1_WIN) + (offset - TCM) as u32;
            if self.fault == Fault::RefuseAggregation && addr == SHARED + 133 {
                return;
            }
            if self.fault != Fault::Download || addr != RAM_BASE {
                self.ram.write(addr, &value.to_le_bytes()[..width.bytes()]);
            }
            if (INDEX + 0x300..INDEX + 0x400).contains(&addr) {
                self.flush(cx);
            }
            if self.running() && addr == SHARED + 84 && !self.cfg.features.contains(Features::READY)
            {
                self.enable_queues();
            }
            return;
        }
        match offset {
            0..=0xfff => self.core(cx, self.pci.get32(c::BAR0_WIN) + offset as u32, v),
            0x1140 => {
                let base = self.pci.get32(c::BAR0_WIN2);
                self.resets.push(base);
                if self.fault != Fault::Reset {
                    self.backplane.insert(base, v);
                }
            }
            o if o == r::POWER_CONTROL.offset && self.fault != Fault::PowerRequest => {
                self.power = v & !(0x7f << 16);
                if self.fault != Fault::Domain {
                    self.power |= (v & 0x7f00) << 8;
                }
            }
            o if o == r::DAR_POWER_CONTROL.offset && self.fault != Fault::DirectRequest => {
                self.direct = (v & !(0x7f << 16)) | ((v & 0x7f00) << 8);
            }
            o if o == r::MAILBOX_INT.offset => self.status &= !v,
            o if o == r::MAILBOX_MASK.offset && self.fault != Fault::Mask => {
                self.mask = v;
                if v != 0 && !self.cfg.features.contains(Features::READY) {
                    self.queues.d3 = false;
                }
            }
            o if o == r::H2D0_DOORBELL1.offset => self.doorbell_one(cx),
            o if o == r::H2D0_DOORBELL0.offset || o == r::DAR_H2D0_DOORBELL0.offset => {
                self.work(cx);
            }
            _ => {}
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.present.accepts(0, Width::W32) {
            return None;
        }
        if self.start.is_some_and(|at| at <= cx.now()) {
            self.start = None;
            self.publish();
        }
        if self.dma_enabled() {
            self.tick_queues(cx).into_iter().chain(self.start).min()
        } else {
            self.start
        }
    }
    fn irq_asserted(&self) -> bool {
        self.present.is_present() && self.status & self.mask != 0
    }
}

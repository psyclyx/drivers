//! PCIe shared memory and host DMA layout.
//! linux: `include/bcmpcie.h` pciedev_shared_t and ring_info_t,
//! `dhd_pcie.c` dhdpcie_readshared and fillup_ring_sharedptr_info,
//! `dhd_msgbuf.c` dhd_set_host_cap and dhd_prot_ring_init.
use crate::{
    Fault, Invalid, Result, TxTags, Unsupported,
    wire::firmware::{POINTER, RAM_BASE},
};

hw::flags! {
    /// Firmware capabilities and status in the first shared word.
    pub struct Features(u32){
        /// Firmware assertion.
        ASSERT=9,"assert";
        /// Firmware trap.
        TRAP=10,"trap";
        /// Ring indices can reside in host RAM.
        DMA_INDEX=16,"dma-index";
        /// Last word carries the expected sequence.
        SEQUENCE=17,"d2h-sync-seqnum";
        /// Epoch and XOR checksum.
        XOR=18,"d2h-sync-xorcsum";
        /// Idle flows may be suspended.
        IDLE_FLOW=19,"idle-flow-ring";
        /// Two-byte index stride.
        SHORT=20,"2byte-indices";
        /// Legacy shared mailbox transport.
        MAILBOX=25,"use-mailbox";
        /// Host ready on doorbell one.
        READY=28,"hostrdy-support";
        /// No out-of-band wake.
        NO_OOB=29,"no-oob-dw";
        /// In-band wake and deep sleep.
        INBAND=30,"inband-ds";
        /// Direct access registers.
        DAR=31,"dar";
    }
}

/// Standard firmware halt indication and extended trap work area,
/// BCMPCIE_EXT_TRAP_DATA_MAXLEN in bcmpcie.h. It is independent of
/// the larger optional minidump buffer.
pub const TRAP_BYTES: usize = 4096;
const TRAP_OFFERED: u32 = 1;
pub(crate) const TRAP_ACCEPTED: u32 = 1 << 17;

/// linux: dhdpcie_ewp_do_init and dhdpcie_ewphw_chk_fwstate.
/// Only read the version and state, leaving log and debug pointers
/// entirely with firmware.
pub(crate) fn initialization(word: u32) -> Result<()> {
    if word as u8 != 1 {
        return Err(Unsupported::Ipc.into());
    }
    let state = (word >> 8) as u8;
    match state {
        2 => Ok(()),
        3 => Err(Fault::Halt.into()),
        _ => Err(Fault::Startup { state }.into()),
    }
}

/// Requested wake protocol. The caller drives any external GPIO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wake {
    /// No wake signal. Device sleep requests are rejected.
    None,
    /// External device wake line.
    External,
    /// Deep sleep handshake over PCIe.
    InBand,
}

/// Limits negotiated from the shared structures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Shared {
    pub(crate) address: u32,
    pub(crate) info: u32,
    pub(crate) rings: u32,
    pub(crate) index: [u32; 4],
    pub(crate) mailbox: [u32; 2],
    pub(crate) features: Features,
    tags: TxTags,
    trap: bool,
    pub(crate) version: u8,
    pub(crate) firmware: u32,
    pub(crate) flows: u16,
    pub(crate) submission: u16,
    pub(crate) completion: u16,
    pub(crate) interfaces: u16,
    pub(crate) max_rx: u16,
    pub(crate) rx_offset: u16,
}

/// Reject unaligned or out-of-RAM shared structures. The aperture stays
/// fixed at the last page during live traffic.
fn region(window: u32, address: u32, size: u32, align: u32) -> Result<()> {
    if address < RAM_BASE
        || address & (align - 1) != 0
        || address.checked_add(size).is_none_or(|end| end > POINTER)
    {
        return Err(Fault::Shared { address }.into());
    }
    if address < window {
        return Err(Unsupported::Window.into());
    }
    Ok(())
}

impl Shared {
    /// Parse and validate all live firmware pointers. Reads are absolute
    /// device addresses within the top aperture. Table sizes and offsets
    /// are checked before following any pointer.
    pub fn parse(
        window: u32,
        address: u32,
        mut read: impl FnMut(u32) -> Result<u32>,
    ) -> Result<Self> {
        region(window, address, 88, 4)?;
        let word = read(address)?;
        let version = word as u8;
        let features = Features(word & !255);
        if features.intersects(Features::ASSERT | Features::TRAP) {
            return Err(Fault::Halt.into());
        }
        // linux: dhdpcie_check_firmware_compatible excludes IPC 8.
        // This host implements the modern 7 and 9 common ring layouts.
        if !matches!(version, 7 | 9)
            || !features.intersects(Features::DMA_INDEX | Features::SEQUENCE | Features::XOR)
            || features.contains(Features::SEQUENCE | Features::XOR)
        {
            return Err(Unsupported::Ipc.into());
        }
        if version == 9 {
            region(window, address, 132, 4)?;
            let ewp = read(address + 128)?;
            region(window, ewp, 32, 4)?;
            initialization(read(ewp)?)?;
        }
        let flags2 = read(address + 80)?;
        let trap = flags2 & TRAP_OFFERED != 0;
        if trap {
            region(window, address, 96, 4)?;
        }
        let tags = if flags2 & super::post::EXTENDED != 0 {
            region(window, address, 128, 4)?;
            TxTags::advertised(flags2, read(address + 124)?)
        } else {
            TxTags::NONE
        };
        let firmware = read(address + 28)?;
        let rx = (read(address + 32)? >> 16) as u16;
        let rx_offset =
            u16::try_from(read(address + 36)?).map_err(|_| Fault::Shared { address })?;
        let mailbox = [read(address + 40)?, read(address + 44)?];
        if features.contains(Features::MAILBOX) {
            for m in mailbox {
                region(window, m, 4, 4)?;
            }
        }
        let info = read(address + 48)?;
        region(window, info, 60, 4)?;
        let rings = read(info)?;
        region(window, rings, 5 * 16, 4)?;
        let index = [
            read(info + 4)?,
            read(info + 8)?,
            read(info + 12)?,
            read(info + 16)?,
        ];
        let h2d = read(info + 52)?;
        let d2h = read(info + 56)?;
        let flows = h2d as u16;
        let submission = (h2d >> 16) as u16;
        let completion = d2h as u16;
        let interfaces = (d2h >> 16) as u16;
        if flows == 0
            || flows > u16::MAX - 5
            || submission.saturating_sub(flows) < 2
            || completion < 3
        {
            return Err(Fault::Shared { address: info }.into());
        }
        let stride = if features.contains(Features::SHORT) {
            2
        } else {
            4
        };
        for (i, &ptr) in index.iter().enumerate() {
            let n = if i < 2 { submission } else { completion };
            region(window, ptr, u32::from(n) * stride, 2)?;
        }
        Ok(Self {
            address,
            info,
            rings,
            index,
            mailbox,
            features,
            tags,
            trap,
            version,
            firmware,
            flows,
            submission,
            completion,
            interfaces,
            max_rx: if rx == 0 { 256 } else { rx },
            rx_offset,
        })
    }
    pub(crate) fn aggregate_address(&self, window: u32) -> Result<u32> {
        region(window, self.address, 140, 4)?;
        Ok(self.address + 132)
    }
    /// Device IPC revision. This host advertises at most revision 9.
    pub const fn version(&self) -> u8 {
        self.version
    }
    /// Firmware build identifier.
    pub const fn firmware(&self) -> u32 {
        self.firmware
    }
    /// Status and feature bits.
    pub const fn features(&self) -> Features {
        self.features
    }
    /// TX work item extensions offered by firmware. Select a subset
    /// with [`Arena::with_tags`] and [`crate::Device::start_extended`].
    pub const fn extensions(&self) -> TxTags {
        self.tags
    }
    /// Firmware can report a fatal trap by DMA before the control ring
    /// or the shared mailbox responds.
    pub const fn trap_dma(&self) -> bool {
        self.trap
    }
    /// Maximum usable flow ring count.
    pub const fn flows(&self) -> u16 {
        self.flows
    }
    /// Maximum receive buffers in flight.
    pub const fn max_rx(&self) -> u16 {
        self.max_rx
    }
    /// Receive headroom in bytes for events and default RX offsets.
    pub const fn rx_offset(&self) -> u16 {
        self.rx_offset
    }
    /// Maximum interface count or zero when not advertised.
    pub const fn interfaces(&self) -> u16 {
        self.interfaces
    }
    /// Stride between ring indices. Only the low 16 bits are accessed.
    pub const fn stride(&self) -> usize {
        if self.features.contains(Features::SHORT) {
            2
        } else {
            4
        }
    }
    /// Host capabilities for ordinary Ethernet and five common rings.
    /// Firmware uses its baseline message sizes when aggregation,
    /// metadata, timestamp and extended TX work items are disabled.
    pub fn host_cap(&self, wake: Wake) -> Result<u32> {
        self.host_cap_with_tags(wake, TxTags::NONE)
    }
    /// Negotiate a fixed layout for all TX flow rings. Starting a
    /// device clears extended trap support if the host buffer lies
    /// beyond the 32-bit trap address range.
    pub fn host_cap_with_tags(&self, wake: Wake, tags: TxTags) -> Result<u32> {
        let mut cap = u32::from(self.version.min(9)) | 0x100;
        if self.trap {
            cap |= TRAP_ACCEPTED;
        }
        if self.features.contains(Features::READY) {
            cap |= 0x400;
        }
        if self.features.contains(Features::DAR) {
            cap |= 0x1_0000;
        }
        match wake {
            Wake::None => cap |= 0x1000,
            Wake::External if !self.features.contains(Features::NO_OOB) => {}
            Wake::InBand
                if self
                    .features
                    .contains(Features::INBAND | Features::DMA_INDEX) =>
            {
                cap |= 0x3000;
            }
            _ => return Err(Unsupported::Ipc.into()),
        }
        Ok(cap | tags.negotiated(self.tags)?)
    }
}

/// Entries in each ring. One slot is reserved so equal indices mean empty.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Depths {
    /// Control submissions.
    pub control: u16,
    /// Receive buffer posts.
    pub receive: u16,
    /// Control completions.
    pub responses: u16,
    /// Transmit completions.
    pub tx: u16,
    /// Receive completions.
    pub rx: u16,
    /// Each flow ring.
    pub flow: u16,
}
impl Depths {
    /// DHD version 3 ring allocation, selected by
    /// `dhdpcie_chip_specific_init` for this family.
    /// linux: `dhd_msgbuf.c` H2DRING_TXPOST_SIZE_V3.
    pub const LINUX: Self = Self {
        control: 128,
        receive: 8192,
        responses: 64,
        tx: 2048,
        rx: 8192,
        flow: 768,
    };
    /// High-throughput ring allocation for large block acknowledgements.
    pub const HIGH_THROUGHPUT: Self = Self {
        flow: 2048,
        ..Self::LINUX
    };
    const fn array(self) -> [u16; 6] {
        [
            self.control,
            self.receive,
            self.responses,
            self.tx,
            self.rx,
            self.flow,
        ]
    }
}

/// DMA memory requirements. One caller-owned contiguous IOVA range,
/// with separate cache lines for each direction and ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Arena {
    pub(crate) index: [usize; 4],
    pub(crate) ring: [usize; 6],
    pub(crate) sizes: [u16; 6],
    pub(crate) flow_stride: usize,
    tags: TxTags,
    pub(crate) count: u16,
    trap: bool,
    bytes: usize,
}

/// Baseline message sizes in ring ID order.
pub const ITEM: [usize; 6] = [40, 32, 24, 24, 40, 48];

impl Arena {
    /// Alignment in bytes.
    pub const ALIGN: u64 = 128;
    /// Compute offsets without allocation. Flow count may be smaller
    /// than the firmware limit.
    pub fn new(shared: &Shared, depths: Depths, flows: usize) -> Result<Self> {
        Self::with_tags(shared, depths, flows, TxTags::NONE)
    }
    /// Include selected TX work item extensions in the DMA budget.
    /// Use the same selection when starting the device.
    pub fn with_tags(shared: &Shared, depths: Depths, flows: usize, tags: TxTags) -> Result<Self> {
        tags.negotiated(shared.tags)?;
        let sizes = depths.array();
        if flows == 0 || flows > usize::from(shared.flows) || sizes.iter().any(|&n| n < 2) {
            return Err(Invalid::Config.into());
        }
        // Reserve the first cache line for the eight-byte D2H scratch.
        let mut bytes = Self::ALIGN as usize;
        if shared.trap {
            bytes += TRAP_BYTES;
        }
        let mut index = [0; 4];
        if shared.features.contains(Features::DMA_INDEX) {
            for (i, offset) in index.iter_mut().enumerate() {
                *offset = bytes;
                let n = if i < 2 {
                    shared.submission
                } else {
                    shared.completion
                };
                bytes += (usize::from(n) * shared.stride()).next_multiple_of(Self::ALIGN as usize);
            }
        }
        let mut ring = [0; 6];
        let mut flow_stride = 0;
        for (i, offset) in ring.iter_mut().enumerate() {
            *offset = bytes;
            let size = if i == 5 { tags.item_bytes() } else { ITEM[i] };
            let len = (usize::from(sizes[i]) * size).next_multiple_of(Self::ALIGN as usize);
            if i == 5 {
                flow_stride = len;
                bytes = flows
                    .checked_mul(len)
                    .and_then(|n| n.checked_add(bytes))
                    .ok_or(Invalid::Config)?;
            } else {
                bytes += len;
            }
        }
        Ok(Self {
            index,
            ring,
            sizes,
            flow_stride,
            tags,
            count: flows as u16,
            trap: shared.trap,
            bytes,
        })
    }
    /// Negotiated TX extension tags.
    pub const fn tags(&self) -> TxTags {
        self.tags
    }
    /// Byte offset of the optional [`TRAP_BYTES`] indication area.
    /// The host must keep it mapped with the common rings.
    pub fn trap_offset(&self) -> Option<usize> {
        self.trap.then_some(Self::ALIGN as usize)
    }
    /// linux: bcmpcie.h pciedev_shared_t::host_trap_addr currently
    /// promises only 32-bit destinations, despite the 64-bit field.
    /// Leave the reservation in place to keep all other offsets fixed.
    pub(crate) fn bind(&mut self, base: u64, cap: &mut u32) {
        if self
            .trap_offset()
            .is_some_and(|at| !addressable(base, at + TRAP_BYTES, 32))
        {
            self.trap = false;
            *cap &= !TRAP_ACCEPTED;
        }
    }
    /// Required arena length in bytes.
    pub const fn bytes(&self) -> usize {
        self.bytes
    }
    /// Return the base, depth and slot size for one common or flow ring.
    /// Flow ring IDs start at 5 while their protocol flow IDs start at 2.
    pub fn ring(&self, id: u16) -> Option<(usize, u16, usize)> {
        if id < 5 {
            let i = usize::from(id);
            Some((self.ring[i], self.sizes[i], ITEM[i]))
        } else if id - 5 < self.count {
            Some((
                self.ring[5] + usize::from(id - 5) * self.flow_stride,
                self.sizes[5],
                self.tags.item_bytes(),
            ))
        } else {
            None
        }
    }
}

/// Validate an inclusive DMA span without constructing a one-past
/// address. A wrapped or zero-length range is rejected.
pub fn addressable(base: u64, bytes: usize, bits: u8) -> bool {
    bytes != 0
        && bits > 0
        && bits <= 64
        && base
            .checked_add(bytes as u64 - 1)
            .is_some_and(|last| last <= u64::MAX >> (64 - bits))
}

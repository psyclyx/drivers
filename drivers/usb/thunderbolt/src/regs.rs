//! The NHI register map (BAR0, Linux `nhi_regs.h`), with Linux's names.
//!
//! Per-hop ring registers are arrays: hop `h`'s TX ring block is
//! `REG_TX_RING_BASE + 16 * h`, its options `REG_TX_OPTIONS_BASE + 32 *
//! h`, and so on. The interrupt registers are bit arrays over every hop
//! (`3 * hop_count` notify bits: TX, RX, RX overflow; `2 * hop_count`
//! enable bits: TX, RX).
//!
//! `unordered` rows never publish memory (interrupt control, throttling,
//! vector allocation, the mailbox, the reset, capabilities): Linux writes
//! them with no ordering requirement against descriptor stores. The ring
//! block and option registers stay ordered: a ring's base, size and
//! enable must follow the zeroed descriptors, and its producer/consumer
//! index publishes descriptors.

/// Most hops (rings per direction) this driver uses. `REG_CAPS` reports
/// the controller's count; Intel controllers have 12 or 21. Larger
/// counts are clamped for ring allocation (the interrupt bit positions
/// still use the real count).
pub const MAX_HOPS: usize = 32;

/// Dword registers covering `3 * MAX_HOPS` notify bits.
pub const NOTIFY_REGS: usize = (3 * MAX_HOPS).div_ceil(32);
/// Dword registers covering `2 * MAX_HOPS` interrupt-enable bits.
pub const INTERRUPT_REGS: usize = (2 * MAX_HOPS).div_ceil(32);

hw::bitfield! {
    /// `REG_CAPS`.
    pub struct Caps(u32) {
        /// Number of hops (paths) the NHI supports (Linux reads `& 0x3ff`).
        HOP_COUNT: [0..10],
        /// `REG_CAPS_VERSION_MASK`.
        VERSION: [16..24],
    }
}

/// `REG_CAPS_VERSION_2`: routers this version and later get the host
/// router reset (`nhi_reset()`).
pub const REG_CAPS_VERSION_2: u32 = 0x40;

hw::bitfield! {
    /// `REG_DMA_MISC`.
    pub struct DmaMisc(u32) {
        /// `REG_DMA_MISC_INT_AUTO_CLEAR`: Intel's auto-clear of ring
        /// interrupt status (not in the USB4 spec).
        INT_AUTO_CLEAR: [2],
        /// `REG_DMA_MISC_DISABLE_AUTO_CLEAR`.
        DISABLE_AUTO_CLEAR: [17],
    }
}

hw::bitfield! {
    /// `REG_RESET`.
    pub struct Reset(u32) {
        /// `REG_RESET_HRR`: host router reset (self-clearing).
        HRR: [0],
    }
}

hw::bitfield! {
    /// `REG_INMAIL_CMD`.
    pub struct InmailCmd(u32) {
        /// `REG_INMAIL_CMD_MASK`.
        CMD: [0..8],
        /// `REG_INMAIL_ERROR`.
        ERROR: [30],
        /// `REG_INMAIL_OP_REQUEST`: set by the host, cleared by firmware.
        OP_REQUEST: [31],
    }
}

hw::bitfield! {
    /// `REG_OUTMAIL_CMD`.
    pub struct OutmailCmd(u32) {
        /// `REG_OUTMAIL_CMD_OPMODE_MASK` (`enum nhi_fw_mode`).
        OPMODE: [8..12],
    }
}

hw::bitfield! {
    /// `REG_FW_STS`.
    pub struct FwSts(u32) {
        /// `REG_FW_STS_ICM_EN`.
        ICM_EN: [0],
        /// `REG_FW_STS_ICM_EN_INVERT`.
        ICM_EN_INVERT: [1],
        /// `REG_FW_STS_ICM_EN_CPU`.
        ICM_EN_CPU: [2],
        /// `REG_FW_STS_CIO_RESET_REQ`.
        CIO_RESET_REQ: [30],
        /// `REG_FW_STS_NVM_AUTH_DONE`.
        NVM_AUTH_DONE: [31],
    }
}

hw::bitfield! {
    /// The ring options flags dword (`enum ring_flags`, written at
    /// `REG_TX_OPTIONS_BASE`/`REG_RX_OPTIONS_BASE`).
    pub struct RingFlags(u32) {
        /// `REG_RX_OPTIONS_E2E_HOP_MASK`: the TX HopID an end-to-end
        /// flow-controlled RX ring returns credits to.
        E2E_HOP: [12..23],
        /// `RING_FLAG_ISOCH_ENABLE`.
        ISOCH_ENABLE: [27],
        /// `RING_FLAG_E2E_FLOW_CONTROL`.
        E2E_FLOW_CONTROL: [28],
        /// `RING_FLAG_PCI_NO_SNOOP`.
        PCI_NO_SNOOP: [29],
        /// `RING_FLAG_RAW`: ignore the SOF/EOF masks, keep the checksum.
        RAW: [30],
        /// `RING_FLAG_ENABLE`.
        ENABLE: [31],
    }
}

hw::bitfield! {
    /// The dword at offset 8 of a TX ring block: the NHI's consumer index
    /// (`tail`) in the low half, the host's producer index (`head`) in
    /// the high half (`ring_iowrite_prod()` writes `prod << 16`).
    pub struct TxRingIdx(u32) {
        /// Consumer (written by the NHI; read only).
        CONS: [0..16],
        /// Producer (written by the host).
        PROD: [16..32],
    }
}

hw::bitfield! {
    /// The dword at offset 8 of an RX ring block: the host's consumer
    /// index (`ring_iowrite_cons()` writes it alone) in the low half, the
    /// NHI's producer index in the high half.
    pub struct RxRingIdx(u32) {
        /// Consumer (written by the host).
        CONS: [0..16],
        /// Producer (written by the NHI; read only).
        PROD: [16..32],
    }
}

hw::bitfield! {
    /// The dword at offset 12 of an RX ring block: the descriptor count,
    /// and the frame size (`frame_size << 16`; 0 means 4096).
    pub struct RxRingSize(u32) {
        /// Descriptor count.
        SIZE: [0..16],
        /// Frame size in bytes.
        FRAME_SIZE: [16..32],
    }
}

hw::regs! {
    /// NHI BAR0.
    pub map NHI {
        /// Ring descriptor array address, low dword (`REG_TX_RING_BASE + 16 * hop`).
        REG_TX_RING_BASE: u32 = 0x00000, array(MAX_HOPS, 16);
        /// Ring descriptor array address, high dword.
        REG_TX_RING_BASE_HI: u32 = 0x00004, array(MAX_HOPS, 16);
        /// TX consumer (NHI) / producer (host) indices.
        REG_TX_RING_IDX: TxRingIdx = 0x00008, array(MAX_HOPS, 16);
        /// TX descriptor count.
        REG_TX_RING_SIZE: u32 = 0x0000c, array(MAX_HOPS, 16);
        /// RX descriptor array address, low dword (`REG_RX_RING_BASE + 16 * hop`).
        REG_RX_RING_BASE: u32 = 0x08000, array(MAX_HOPS, 16);
        /// RX descriptor array address, high dword.
        REG_RX_RING_BASE_HI: u32 = 0x08004, array(MAX_HOPS, 16);
        /// RX consumer (host) / producer (NHI) indices.
        REG_RX_RING_IDX: RxRingIdx = 0x08008, array(MAX_HOPS, 16);
        /// RX descriptor count and frame size.
        REG_RX_RING_SIZE: RxRingSize = 0x0800c, array(MAX_HOPS, 16);
        /// TX ring flags (`REG_TX_OPTIONS_BASE + 32 * hop`).
        REG_TX_OPTIONS_BASE: RingFlags = 0x19800, array(MAX_HOPS, 32);
        /// TX isochronous time stamp (write 0).
        REG_TX_OPTIONS_TS: u32 = 0x19804, array(MAX_HOPS, 32);
        /// RX ring flags (`REG_RX_OPTIONS_BASE + 32 * hop`).
        REG_RX_OPTIONS_BASE: RingFlags = 0x29800, array(MAX_HOPS, 32);
        /// RX SOF mask (high half) and EOF mask (low half).
        REG_RX_OPTIONS_MASK: u32 = 0x29804, array(MAX_HOPS, 32);
        /// Ring notify status: TX, RX, RX overflow bits for every hop.
        REG_RING_NOTIFY_BASE: u32 = 0x37800, array(2, 4), unordered;
        /// Ring interrupt status clear (write 1s).
        REG_RING_INT_CLEAR: u32 = 0x37808, array(2, 4), unordered;
        /// Ring interrupt enable: TX, RX bits for every hop.
        REG_RING_INTERRUPT_BASE: u32 = 0x38200, array(INTERRUPT_REGS, 4), unordered;
        /// Ring interrupt mask clear (write 1s to disable).
        REG_RING_INTERRUPT_MASK_CLEAR_BASE: u32 = 0x38208, array(INTERRUPT_REGS, 4), unordered;
        /// Interrupt throttling interval of an MSI-X vector, in 256 ns.
        REG_INT_THROTTLING_RATE: u32 = 0x38c00, array(16, 4), unordered;
        /// Interrupt vector allocation: four bits per ring interrupt.
        REG_INT_VEC_ALLOC_BASE: u32 = 0x38c40, array(8, 4), unordered;
        /// Capabilities: hop count, version.
        REG_CAPS: Caps = 0x39640, unordered;
        /// DMA miscellaneous: interrupt auto-clear.
        REG_DMA_MISC: DmaMisc = 0x39864, unordered;
        /// Host router reset.
        REG_RESET: Reset = 0x39898, unordered;
        /// Firmware mailbox data.
        REG_INMAIL_DATA: u32 = 0x39900, unordered;
        /// Firmware mailbox command.
        REG_INMAIL_CMD: InmailCmd = 0x39904, unordered;
        /// Firmware mailbox status (operation mode).
        REG_OUTMAIL_CMD: OutmailCmd = 0x3990c, unordered;
        /// Firmware status.
        REG_FW_STS: FwSts = 0x39944, unordered;
    }
}

/// Bytes of BAR0 the map covers.
pub const BAR0_SIZE: usize = 0x3a000;

/// Bits per vector in `REG_INT_VEC_ALLOC_BASE` (`REG_INT_VEC_ALLOC_BITS`).
pub const REG_INT_VEC_ALLOC_BITS: u32 = 4;
/// Vectors per allocation register (`REG_INT_VEC_ALLOC_REGS`).
pub const REG_INT_VEC_ALLOC_REGS: u32 = 32 / REG_INT_VEC_ALLOC_BITS;
/// `REG_INT_THROTTLING_RATE_INTERVAL_MASK`.
pub const REG_INT_THROTTLING_RATE_INTERVAL_MASK: u32 = 0xffff;

/// Ice Lake and later NHI vendor-specific registers in PCI configuration
/// space (`nhi_regs.h` "ICL NHI VSEC registers"), used by
/// [`Controller::init_pci`](crate::ctrl::Controller::init_pci).
pub mod vsec {
    /// `VS_CAP_9`: firmware ready.
    pub const VS_CAP_9: u16 = 0xc8;
    /// `VS_CAP_9_FW_READY`.
    pub const VS_CAP_9_FW_READY: u32 = 1 << 31;
    /// `VS_CAP_15`: LTR (snoop and no-snoop).
    pub const VS_CAP_15: u16 = 0xe0;
    /// `VS_CAP_16`: maximum LTR.
    pub const VS_CAP_16: u16 = 0xe4;
    /// `VS_CAP_18`: TBT2PCIe (LC mailbox done).
    pub const VS_CAP_18: u16 = 0xec;
    /// `VS_CAP_18_DONE`.
    pub const VS_CAP_18_DONE: u32 = 1 << 0;
    /// `VS_CAP_19`: PCIe2TBT (LC mailbox command).
    pub const VS_CAP_19: u16 = 0xf0;
    /// `VS_CAP_19_VALID`.
    pub const VS_CAP_19_VALID: u32 = 1 << 0;
    /// `VS_CAP_22`: force power.
    pub const VS_CAP_22: u16 = 0xfc;
    /// `VS_CAP_22_FORCE_POWER`.
    pub const VS_CAP_22_FORCE_POWER: u32 = 1 << 1;
    /// `VS_CAP_22_DMA_DELAY_MASK` (bits 31:24).
    pub const VS_CAP_22_DMA_DELAY_MASK: u32 = 0xff << 24;
    /// The DMA delay `icl_nhi_force_power()` programs (`0x22`).
    pub const VS_CAP_22_DMA_DELAY: u32 = 0x22 << 24;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_are_linuxs() {
        assert_eq!(REG_RX_RING_BASE.at(1, 16).offset, 0x8010);
        assert_eq!(REG_RX_OPTIONS_BASE.at(2, 32).offset, 0x29840);
        assert_eq!(REG_RING_INTERRUPT_MASK_CLEAR_BASE.offset, 0x38208);
        assert_eq!(REG_INT_VEC_ALLOC_BASE.offset, 0x38c40);
        assert_eq!(REG_CAPS.offset, 0x39640);
        assert_eq!(REG_FW_STS.offset, 0x39944);
        assert_eq!(RingFlags(0).with(RingFlags::ENABLE, 1).raw(), 1 << 31);
        assert_eq!(
            RingFlags(0).with(RingFlags::E2E_HOP, 0x7ff).raw(),
            0x7ff << 12
        );
        assert_eq!((NOTIFY_REGS, INTERRUPT_REGS), (3, 2));
        let caps = Caps(0x0040_000c);
        assert_eq!(
            (caps.get(Caps::HOP_COUNT), caps.get(Caps::VERSION)),
            (12, 0x40)
        );
    }
}

//! Arm PL330 PrimeCell registers.
//! linux: `drivers/dma/pl330.c`.

hw::regs! {
    /// Arm PL330 PrimeCell registers.
    pub map PL330 {
        /// Manager thread status.
        DS: Manager = 0x000, unordered;
        /// Manager program counter.
        DPC: u32 = 0x004, unordered;
        /// Event interrupt enables.
        INTEN: u32 = 0x020, unordered;
        /// Raw event status.
        ES: u32 = 0x024, unordered;
        /// Unmasked interrupt status.
        INTSTATUS: u32 = 0x028, unordered;
        /// Interrupt acknowledge, write one to clear.
        INTCLR: u32 = 0x02c, unordered;
        /// Manager fault status.
        FSM: u32 = 0x030, unordered;
        /// Channel fault mask.
        FSC: u32 = 0x034, unordered;
        /// Manager fault type.
        FTM: u32 = 0x038, unordered;
        /// Channel fault types.
        FTC: u32 = 0x040, array(8, 4), unordered;
        /// Channel state.
        CS: Channel = 0x100, array(8, 8), unordered;
        /// Channel program counters.
        CPC: u32 = 0x104, array(8, 8), unordered;
        /// Source address.
        SA: u32 = 0x400, array(8, 0x20), unordered;
        /// Destination address.
        DA: u32 = 0x404, array(8, 0x20), unordered;
        /// Channel control.
        CC: Control = 0x408, array(8, 0x20), unordered;
        /// Loop zero counter.
        LC0: u32 = 0x40c, array(8, 0x20), unordered;
        /// Loop one counter.
        LC1: u32 = 0x410, array(8, 0x20), unordered;
        /// Debug port state.
        DBGSTATUS: Debug = 0xd00, unordered;
        /// Execute an instruction via the debug port.
        DBGCMD: u32 = 0xd04;
        /// Low two instruction bytes and issuing thread.
        DBGINST0: Instruction = 0xd08, unordered;
        /// High four instruction bytes.
        DBGINST1: u32 = 0xd0c, unordered;
        /// Synthesized thread and event counts.
        CR0: Config = 0xe00, unordered;
        /// Instruction cache.
        CR1: Cache = 0xe04, unordered;
        /// Boot address.
        CR2: u32 = 0xe08, unordered;
        /// Events permitted to non-secure channels.
        CR3: u32 = 0xe0c, unordered;
        /// Peripheral requests permitted to non-secure channels.
        CR4: u32 = 0xe10, unordered;
        /// Data bus width and buffering.
        CRD: Data = 0xe14, unordered;
        /// PrimeCell peripheral identification bytes.
        PERIPH_ID: u32 = 0xfe0, array(4, 4), unordered;
        /// PrimeCell identification bytes.
        PCELL_ID: u32 = 0xff0, array(4, 4), unordered;
    }
}
hw::bitfield! {
    /// Manager thread status.
    pub struct Manager(u32) {
        STATE: [0..4],
        NONSECURE: [9],
    }
}
hw::bitfield! {
    /// Channel state.
    pub struct Channel(u32) {
        STATE: [0..4],
        NONSECURE: [21],
    }
}
hw::bitfield! {
    /// Channel control.
    pub struct Control(u32) {
        SRCINC: [0],
        SRCSIZE: [1..4],
        SRCLEN: [4..8],
        SRCPRI: [8],
        SRCNS: [9],
        SRCIA: [10],
        SRCCCTRL: [11..14],
        DSTINC: [14],
        DSTSIZE: [15..18],
        DSTLEN: [18..22],
        DSTPRI: [22],
        DSTNS: [23],
        DSTIA: [24],
        DSTCCTRL: [25..28],
        SWAP: [28..31],
    }
}
hw::bitfield! {
    /// Debug port state.
    pub struct Debug(u32) {
        BUSY: [0],
    }
}
hw::bitfield! {
    /// Low two instruction bytes and issuing thread.
    pub struct Instruction(u32) {
        CHANNEL: [0],
        ID: [8..11],
        OPCODE: [16..24],
        OPERAND: [24..32],
    }
}
hw::bitfield! {
    /// Synthesized thread and event counts.
    pub struct Config(u32) {
        PERIPH_REQ_SET: [0],
        BOOT_EN: [1],
        BOOT_MAN_NS: [2],
        NUM_CHANS: [4..7],
        NUM_PERIPH: [12..17],
        NUM_EVENTS: [17..22],
    }
}
hw::bitfield! {
    /// Instruction cache.
    pub struct Cache(u32) {
        LENGTH: [0..3],
        LINES: [4..8],
    }
}
hw::bitfield! {
    /// Data bus width and buffering.
    pub struct Data(u32) {
        WIDTH: [0..3],
        WR_CAP: [4..7],
        WR_Q_DEP: [8..12],
        RD_CAP: [12..15],
        RD_Q_DEP: [16..20],
        BUFF: [20..30],
    }
}

hw::regs! {
    /// Single word per separately mapped Exynos high-address extension.
    pub map EXTENSION{
        /// Upper nibble of the instruction, read or write DMA address.
        HIGH: u32 = 0x00, unordered;
    }
}
/// Largest number of hardware channels.
pub const CHANNELS: usize = 8;
/// PrimeCell peripheral and designer fields.
pub const ID: u32 = 0x0004_1330;
/// Mask ignoring the revision and configuration bytes.
pub const ID_MASK: u32 = 0x000f_ffff;

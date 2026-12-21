//! Exynos DisplayPort LINK and SST1 registers.
//! linux: `display/samsung/cal_9865/regs-dp.h`.

hw::regs! {
    /// Exynos DisplayPort LINK and SST1 registers.
    pub map LINK {
        /// Link implementation version.
        VERSION: u32 = 0x000, unordered;
        /// Active high software reset.
        RESET: Reset = 0x004, unordered;
        /// Main-link clock mux, TX selects and readback.
        CLOCK: Clock = 0x008, unordered;
        /// Oscillator Q-channel.
        OSC_QCH: Gate = 0x00c, unordered;
        /// Number of active lanes.
        MAIN_LANES: Count = 0x010, unordered;
        /// Software function enable.
        SW_ENABLE: Software = 0x014, unordered;
        /// Common block gates.
        COMMON_FUNCTION: Common = 0x018, unordered;
        /// Stream function gates and long-hop island.
        FUNCTION: Function = 0x01c, unordered;
        /// Hotplug event control.
        HPD: Hotplug = 0x028, unordered;
        /// PLL lock monitor.
        PLL: Pll = 0x02c, unordered;
        /// HPD timer cycles.
        DIV_HPD: u32 = 0x050, unordered;
        /// I²C 10 µs timer.
        DIV_HDCP: u32 = 0x054, unordered;
        /// 1 ms GTC clock.
        DIV_GTC: u32 = 0x058, unordered;
        /// AUX 1 µs clock.
        DIV_AUX: u32 = 0x05c, unordered;
        /// AUX Manchester unit interval.
        DIV_AUX_MAN: u32 = 0x060, array(2, 4), unordered;
        /// AUX 10 µs clock.
        DIV_AUX_10: u32 = 0x064, unordered;
        /// Link interrupt sources.
        IRQ_REQUEST: Interrupt = 0x104, unordered;
        /// Common interrupt causes, write one to clear.
        IRQ_STATUS: Events = 0x108, unordered;
        /// Enabled common interrupts.
        IRQ_MASK: u32 = 0x10c, unordered;
        /// AUX wire polarity, retry and timeout.
        AUX_CONTROL: Auxiliary = 0x1000, unordered;
        /// AUX transaction in progress, self-clearing.
        AUX_START: Start = 0x1004, unordered;
        /// Clear the AUX receive and transmit buffers.
        AUX_CLEAR: u32 = 0x1008, unordered;
        /// I²C address-only transaction.
        AUX_ADDRESS_ONLY: u32 = 0x100c, unordered;
        /// AUX transaction header.
        AUX_REQUEST: Message = 0x1010, unordered;
        /// Automatic defer handling.
        AUX_COMMAND: Defer = 0x1014, unordered;
        /// AUX hardware and reply status.
        AUX_MONITOR: Monitor = 0x1018, unordered;
        /// Auxiliary monitor error.
        AUX_ERROR: u32 = 0x101c, unordered;
        /// AUX write bytes.
        AUX_TX: u32 = 0x1030, array(4, 4), unordered;
        /// AUX read bytes.
        AUX_RX: u32 = 0x1040, array(4, 4), unordered;
        /// Training, scrambling and FEC.
        PCS: Coding = 0x3000, unordered;
        /// Physical to logical lane selection.
        PCS_LANES: Map = 0x3004, unordered;
        /// Link compliance pattern.
        PCS_PATTERN: Quality = 0x3008, unordered;
        /// User-specified 80-bit pattern.
        PCS_CUSTOM: u32 = 0x300c, array(3, 4), unordered;
        /// Fourth-symbol FEC control.
        PCS_DEBUG: Decode = 0x3018, unordered;
        /// HBR2 scrambler reset interval.
        PCS_EYE: Eye = 0x3020, unordered;
        /// Serializer clock and output enables.
        PCS_DATAPATH: Path = 0x3200, unordered;
        /// Authentication status.
        HDCP13_STATUS: Auth = 0x4000, unordered;
        /// Legacy cipher control.
        HDCP13_CONTROL: Cipher = 0x4004, unordered;
        /// Transmitter selector.
        AKSV: u32 = 0x4010, array(2, 4), unordered;
        /// Transmitter nonce.
        AN: u32 = 0x4018, unordered;
        /// Receiver selector.
        BKSV: u32 = 0x4020, array(2, 4), unordered;
        /// Response value.
        R0: u32 = 0x4028, unordered;
        /// Repeater authentication value.
        AM0: u32 = 0x4048, array(2, 4), unordered;
        /// Protected key presence indication.
        KEY_VALID: u32 = 0x4050, unordered;
        /// FEC control of cipher advancement.
        HDCP13_HIDDEN: Hold = 0x4064, unordered;
        /// HDCP 2.2 system enable.
        HDCP22_ENABLE: u32 = 0x4400, unordered;
        /// Encryption gate.
        HDCP22_CONTROL: Cipher2 = 0x4404, unordered;
        /// SST mode selection.
        MAIN: Stream = 0x5000, unordered;
        /// Stream FIFO reset.
        FIFO: Fifo = 0x5004, unordered;
        /// Video events, write one to clear.
        VIDEO_IRQ: VideoIrq = 0x5024, unordered;
        /// Audio FIFO events, write one to clear.
        AUDIO_IRQ: AudioIrq = 0x5028, unordered;
        /// Enabled video events.
        VIDEO_MASK: u32 = 0x502c, unordered;
        /// Enabled audio events.
        AUDIO_MASK: u32 = 0x5030, unordered;
        /// Master video numerator.
        MVID_MASTER: u32 = 0x5044, unordered;
        /// Master video denominator.
        NVID_MASTER: u32 = 0x5048, unordered;
        /// Video M.
        MVID: u32 = 0x504c, unordered;
        /// Video N.
        NVID: u32 = 0x5050, unordered;
        /// Master audio numerator.
        MAUD_MASTER: u32 = 0x505c, unordered;
        /// Master audio denominator.
        NAUD_MASTER: u32 = 0x5060, unordered;
        /// Audio M.
        MAUD: u32 = 0x5064, unordered;
        /// Audio N.
        NAUD: u32 = 0x5068, unordered;
        /// Active symbols per TU, FEC off and on.
        ACTIVE_INTEGER: u32 = 0x5080, array(2, 16), unordered;
        /// Fraction of an active symbol in billionths.
        ACTIVE_FRACTION: u32 = 0x5084, array(2, 16), unordered;
        /// TU start threshold.
        ACTIVE_THRESHOLD: u32 = 0x5088, array(2, 16), unordered;
        /// TU threshold override.
        ACTIVE_SELECT: u32 = 0x508c, array(2, 16), unordered;
        /// Color, sync and validity.
        VIDEO_CONTROL: Video = 0x5400, unordered;
        /// SST video generator.
        VIDEO_ENABLE: u32 = 0x5404, unordered;
        /// Master timing generation.
        VIDEO_TIMING: u32 = 0x5408, unordered;
        /// Total pixels per line.
        HTOTAL: u32 = 0x5414, unordered;
        /// Total lines per frame.
        VTOTAL: u32 = 0x5418, unordered;
        /// Horizontal front porch.
        HFRONT: u32 = 0x541c, unordered;
        /// Horizontal back porch.
        HBACK: u32 = 0x5420, unordered;
        /// Visible pixels per line.
        HACTIVE: u32 = 0x5424, unordered;
        /// Vertical front porch.
        VFRONT: u32 = 0x5428, unordered;
        /// Vertical back porch.
        VBACK: u32 = 0x542c, unordered;
        /// Visible lines per frame.
        VACTIVE: u32 = 0x5430, unordered;
        /// Video test pattern.
        VIDEO_BIST: Bist = 0x5450, unordered;
        /// Secure secondary CRC results.
        SEC_CRC_RGB: u32 = 0x5500, array(3, 4), unordered;
        /// Secure secondary CRC control.
        SEC_CRC: Secondary = 0x550c, unordered;
        /// Audio format and DMA controls.
        AUDIO_CONTROL: Audio = 0x5800, unordered;
        /// Audio generator.
        AUDIO_ENABLE: u32 = 0x5804, unordered;
        /// Audio timing generator.
        AUDIO_TIMING: u32 = 0x5808, unordered;
        /// DMA handshake status and latency settings.
        AUDIO_LATENCY: Latency = 0x580c, unordered;
        /// Write-only PCM data port for the DMA engine.
        AUDIO_FIFO: u32 = 0x5818, unordered;
        /// Internal audio test generator.
        AUDIO_BIST: Tone = 0x5830, unordered;
        /// Test stream channel status.
        AUDIO_BIST_STATUS: u32 = 0x5834, array(2, 4), unordered;
        /// Audio FIFO level and channel count.
        AUDIO_BUFFER: Buffer = 0x583c, unordered;
        /// PCM stream channel status.
        AUDIO_STATUS: Channel = 0x5860, unordered;
        /// PCM word length.
        AUDIO_STATUS_WORD: Word = 0x5864, unordered;
        /// Stream interface CRC control.
        IF_CRC: Interface = 0x58e0, unordered;
        /// Update outgoing information frames.
        INFO_UPDATE: Update = 0x5c04, unordered;
        /// Repeat information frames.
        INFO_SEND: SendFrame = 0x5c08, unordered;
        /// Source product description type.
        SPD_TYPE: u32 = 0x5c10, unordered;
        /// AVI body, 13 bytes.
        AVI_PACKET: u32 = 0x5c40, array(4, 4), unordered;
        /// Audio body, 10 bytes.
        AUDIO_PACKET: u32 = 0x5c50, array(3, 4), unordered;
        /// Product description body, 25 bytes.
        SPD_PACKET: u32 = 0x5c60, array(7, 4), unordered;
    }
}
hw::bitfield! {
    /// Active high software reset.
    pub struct Reset(u32) {
        SW_RESET: [0],
    }
}
hw::bitfield! {
    /// Main-link clock mux, TX selects and readback.
    pub struct Clock(u32) {
        SELECT: [4..6],
        STATUS: [8..12],
    }
}
hw::bitfield! {
    /// Oscillator Q-channel.
    pub struct Gate(u32) {
        ENABLE: [0],
    }
}
hw::bitfield! {
    /// Number of active lanes.
    pub struct Count(u32) {
        LANES: [0..3],
    }
}
hw::bitfield! {
    /// Software function enable.
    pub struct Software(u32) {
        ENABLE: [0],
    }
}
hw::bitfield! {
    /// Common block gates.
    pub struct Common(u32) {
        AUX: [0],
        PCS: [1],
        GTC: [2],
        HDCP13: [3],
        HDCP22: [4],
    }
}
hw::bitfield! {
    /// Stream function gates and long-hop island.
    pub struct Function(u32) {
        VIDEO: [0],
        AUDIO: [1],
        AUDIO_FIFO: [2],
        LH_POWER: [4],
        LH_STATUS: [5],
    }
}
hw::bitfield! {
    /// Hotplug event control.
    pub struct Hotplug(u32) {
        FORCE_EN: [0],
        FORCE: [1],
        HOST: [4],
        STATUS: [8],
    }
}
hw::bitfield! {
    /// PLL lock monitor.
    pub struct Pll(u32) {
        LOCK: [4],
    }
}
hw::bitfield! {
    /// Link interrupt sources.
    pub struct Interrupt(u32) {
        COMMON: [0],
        STREAM: [1],
        PCS: [6],
    }
}
hw::bitfield! {
    /// Common interrupt causes, write one to clear.
    pub struct Events(u32) {
        SOFTWARE: [0],
        PLL: [1],
        AUX_ERROR: [4],
        AUX_REPLY: [5],
        PLUG: [8],
        LOST: [9],
        CHANGED: [10],
        HPD: [11],
        HDCP: [16..23],
    }
}
hw::bitfield! {
    /// AUX wire polarity, retry and timeout.
    pub struct Auxiliary(u32) {
        INVERT: [1],
        RETRY: [8..11],
        TIMER: [12..14],
        POWER_DOWN: [16],
    }
}
hw::bitfield! {
    /// AUX transaction in progress, self-clearing.
    pub struct Start(u32) {
        GO: [0],
    }
}
hw::bitfield! {
    /// AUX transaction header.
    pub struct Message(u32) {
        LENGTH: [0..6],
        ADDRESS: [8..28],
        COMMAND: [28..32],
    }
}
hw::bitfield! {
    /// Automatic defer handling.
    pub struct Defer(u32) {
        COUNT: [0..7],
        ENABLE: [8],
    }
}
hw::bitfield! {
    /// AUX hardware and reply status.
    pub struct Monitor(u32) {
        BUSY: [2],
        REPLY: [4..8],
        STATUS: [8..12],
        COUNT: [24..31],
    }
}
hw::bitfield! {
    /// Training, scrambling and FEC.
    pub struct Coding(u32) {
        BYPASS: [0],
        BIT_SWAP: [2],
        BYTE_SWAP: [3],
        TRAIN: [4..7],
        FEC: [8],
        FEC_READY: [9],
    }
}
hw::bitfield! {
    /// Physical to logical lane selection.
    pub struct Map(u32) {
        L0: [0..2],
        L1: [4..6],
        L2: [8..10],
        L3: [12..14],
    }
}
hw::bitfield! {
    /// Link compliance pattern.
    pub struct Quality(u32) {
        PATTERN: [0..3],
    }
}
hw::bitfield! {
    /// Fourth-symbol FEC control.
    pub struct Decode(u32) {
        ON: [4],
        OFF: [3],
    }
}
hw::bitfield! {
    /// HBR2 scrambler reset interval.
    pub struct Eye(u32) {
        COUNT: [0..16],
    }
}
hw::bitfield! {
    /// Serializer clock and output enables.
    pub struct Path(u32) {
        CLOCK: [0..4],
        READY: [8..12],
        DATA: [16..20],
    }
}
hw::bitfield! {
    /// Authentication status.
    pub struct Auth(u32) {
        AKSV_VALID: [0],
        ENCRYPT: [2],
        BKSV_VALID: [3],
        FAIL: [6],
        REAUTH: [7],
    }
}
hw::bitfield! {
    /// Legacy cipher control.
    pub struct Cipher(u32) {
        ENCRYPT: [2],
        AUTH_OK: [4],
        REPEATER: [6],
        NONCE: [7],
    }
}
hw::bitfield! {
    /// FEC control of cipher advancement.
    pub struct Hold(u32) {
        CIPHER: [0],
        LINE: [1],
    }
}
hw::bitfield! {
    /// Encryption gate.
    pub struct Cipher2(u32) {
        ENCRYPT: [0],
    }
}
hw::bitfield! {
    /// SST mode selection.
    pub struct Stream(u32) {
        ENHANCED: [5],
        VIDEO_MODE: [6],
        AUDIO_MODE: [10],
    }
}
hw::bitfield! {
    /// Stream FIFO reset.
    pub struct Fifo(u32) {
        AUDIO_CLEAR: [3],
    }
}
hw::bitfield! {
    /// Video events, write one to clear.
    pub struct VideoIrq(u32) {
        VSYNC: [7],
        UNDERFLOW: [8],
        INCOMPLETE: [9],
        FAIL_SAFE: [10],
    }
}
hw::bitfield! {
    /// Audio FIFO events, write one to clear.
    pub struct AudioIrq(u32) {
        OVER: [6],
        UNDER: [7],
    }
}
hw::bitfield! {
    /// Color, sync and validity.
    pub struct Video(u32) {
        HSYNC: [0],
        VSYNC: [1],
        COLOR: [2..4],
        BPC: [4..7],
        LIMITED: [7],
        FORCE_ENABLE: [8],
        FORCE_VALID: [9],
        VALID: [10],
    }
}
hw::bitfield! {
    /// Video test pattern.
    pub struct Bist(u32) {
        KIND: [0..2],
        WIDTH: [2],
        ENABLE: [3],
        CTS: [15..17],
        CTS_ENABLE: [17],
    }
}
hw::bitfield! {
    /// Secure secondary CRC control.
    pub struct Secondary(u32) {
        ENABLE: [0],
        CLEAR: [1],
        CLEAR_LFSR: [2],
    }
}
hw::bitfield! {
    /// Audio format and DMA controls.
    pub struct Audio(u32) {
        SAME: [5],
        SIZE: [13..15],
        MAPPING: [16..18],
        BURST: [18..21],
        REQUEST: [30],
    }
}
hw::bitfield! {
    /// DMA handshake state, sampled independently of the buffer level.
    pub struct Latency(u32) {
        REQUEST: [18],
        ACKNOWLEDGE: [21],
    }
}
hw::bitfield! {
    /// Internal audio test generator.
    pub struct Tone(u32) {
        ENABLE: [0],
        AMPLITUDE: [4..8],
    }
}
hw::bitfield! {
    /// Audio FIFO level and channel count.
    pub struct Buffer(u32) {
        LEVEL: [5..12],
        COUNT: [12..17],
    }
}
hw::bitfield! {
    /// PCM stream channel status.
    pub struct Channel(u32) {
        SOURCE: [16..20],
        NUMBER: [20..24],
        RATE: [24..28],
        ACCURACY: [28..30],
    }
}
hw::bitfield! {
    /// PCM word length.
    pub struct Word(u32) {
        MAX: [0],
        LENGTH: [1..4],
    }
}
hw::bitfield! {
    /// Stream interface CRC control.
    pub struct Interface(u32) {
        ENABLE: [0],
        COMPARE: [4],
        CLEAR: [13],
    }
}
hw::bitfield! {
    /// Update outgoing information frames.
    pub struct Update(u32) {
        SPD: [0],
        AVI: [2],
        AUDIO: [3],
    }
}
hw::bitfield! {
    /// Repeat information frames.
    pub struct SendFrame(u32) {
        SPD: [0],
        AVI: [2],
        AUDIO: [3],
    }
}

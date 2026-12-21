//! Normalized event reports. Event names and bit positions are from
//! `dt-bindings/lwis/platform/zuma/isp_fe.h`.
use super::Port;
use crate::Notice;
hw::flags! {
    /// Abort handshake on capture and replay.
    pub struct Abort(u8) {
        /// Controller stopped.
        DONE=0,"ABORT_DONE";
        /// DMA stopped.
        DMA_DONE=1,"ABORT_DMA_DONE";
        /// Abort began.
        START=2,"ABORT_START";
    }
}

hw::flags! {
    /// Processing stages. Reader status is normalized to bits 3 through 5.
    pub struct Process(u8) {
        /// Start of frame.
        SOF=0,"SOF";
        /// End of frame.
        EOF=1,"EOF";
        /// End of line.
        EOL=2,"EOL";
        /// Shadow registers were latched.
        SHADOW=3,"SHADOW_UPDATE";
        /// Memory transfer completed.
        DMA_DONE=4,"DMA_DONE";
        /// Processing completed.
        FRAME_DONE=5,"FRAME_DONE";
    }
}

hw::flags! {
    /// Capture diagnostics.
    pub struct WriteError(u16) {
        /// Vertical synchronization lost.
        VSYNC=0,"LOST_OF_VSYNC";
        /// Insufficient vertical blanking.
        SHORT_BLANK=1,"SHORT_VB_ERROR";
        /// Sensor dimensions did not match.
        SIZE=2,"SENSOR_RESOL_MISMATCH";
        /// Elastic buffer overflow.
        EBUF=3,"EBUF_OVERFLOW";
        /// Register update arrived late.
        LATE=4,"LATE_CONFIG_ERROR";
        /// Write DMA fault.
        WDMA=5,"WDMA_ERROR";
        /// Write queue fault.
        QUEUE=6,"SQ_WDMA_ERROR";
        /// SBWC fault.
        SBWC=7,"SBWC_ERROR";
        /// SBWC encoder allocation fault.
        ALLOCATION=8,"SBWC_ENC_ALC_ERROR";
        /// SBWC padding fault.
        PADDING=9,"SBWC_ZP_FAIL_ERROR";
        /// Stream error.
        STREAM=10,"STREAM_ERROR";
        /// Context enable fault.
        CONTEXT=11,"CTX_CTL_EN_ERROR";
        /// Write DMA configuration fault.
        CSR=12,"WDMA_CSR_CHECK_FAIL";
        /// Fatal vertical blanking fault.
        FATAL_BLANK=13,"SHORT_VB_FATAL_ERROR";
    }
}

hw::flags! {
    /// Input replay diagnostics.
    pub struct ReadError(u8) {
        /// Read DMA fault.
        RDMA=0,"RDMA_ERR";
        /// SBWC fault.
        SBWC=1,"SBWC_ERR";
        /// Context enable fault.
        CONTEXT=2,"CTX_CTL_EN_ERROR";
    }
}

hw::flags! {
    /// Channel suppression events.
    pub struct Mute(u8) {
        /// Channel muted.
        ENABLED=0,"MUTE_EN";
        /// Channel unmuted.
        DISABLED=1,"UNMUTE_EN";
    }
}

/// Decoded status or overflow bits for a single channel.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Signals {
    /// Frame stages.
    pub process: Process,
    /// Abort stages.
    pub abort: Abort,
    /// Capture channel errors.
    pub write: WriteError,
    /// Replay channel errors.
    pub read: ReadError,
    /// Mute transitions.
    pub mute: Mute,
}
impl Signals {
    fn insert(&mut self, reader: bool, bank: usize, bit: u16) {
        match bank {
            0 => self.abort |= Abort(bit as u8),
            1 => self.process |= Process(if reader { (bit << 3) as u8 } else { bit as u8 }),
            2 if reader => self.read |= ReadError(bit as u8),
            2 => self.write |= WriteError(bit),
            3 => self.mute |= Mute(bit as u8),
            _ => unreachable!(),
        }
    }
}
/// All observed bits since the last submission. Repeated end-of-line
/// interrupts are normal. Ambiguous DMA or frame completion is fatal.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// Accumulated status, including any combined flags.
    pub events: Signals,
    /// Bits that occurred more than once before acknowledgement.
    pub overflow: Signals,
}
impl Status {
    const FRAME: Process = Process::DMA_DONE.with(Process::FRAME_DONE);
    const STOP: Abort = Abort::DONE.with(Abort::DMA_DONE);
    /// A complete pair of frame and DMA events without ambiguity.
    #[must_use]
    pub const fn complete(self) -> bool {
        self.events.process.contains(Self::FRAME) && !self.failed()
    }
    /// The native RAW10 profile generates SOF, EOF, SHADOW and
    /// DMA_DONE. Linux `ispfe_ch_irq` retires the buffer on DMA_DONE.
    /// One-shot and final frames require gate shutdown. A live
    /// stream confirms a new destination before releasing the old one.
    #[must_use]
    pub const fn image_complete(self) -> bool {
        self.events.process.contains(Process::DMA_DONE) && !self.failed()
    }
    /// Error, unexpected abort or repetition across the frame boundary.
    #[must_use]
    pub const fn failed(self) -> bool {
        !self.events.abort.is_empty()
            || !self.events.write.is_empty()
            || !self.events.read.is_empty()
            || self
                .overflow
                .process
                .intersects(Self::FRAME.with(Process::SOF))
    }
    /// Both abort acknowledgements arrived exactly once.
    #[must_use]
    pub const fn aborted(self) -> bool {
        self.events.abort.contains(Self::STOP) && !self.overflow.abort.intersects(Self::STOP)
    }

    /// Join one event from the selected port. Returns false for another
    /// path or event family. The caller checks controller ownership.
    #[inline]
    pub fn observe(&mut self, port: Port, notice: Notice) -> bool {
        let (index, groups) = port.banks();
        let code = notice.id.code();
        let Some(bank) = groups.iter().position(|group| {
            group.base(index) == Some(code & !31) && group.bits() & (1 << (code & 31)) != 0
        }) else {
            return false;
        };
        let bit = 1u16 << (code & 31);
        let mut incoming = Signals::default();
        incoming.insert(port.reads(), bank, bit);
        if notice.overflow
            || self.events.process.intersects(incoming.process)
            || self.events.abort.intersects(incoming.abort)
        {
            self.overflow.insert(port.reads(), bank, bit);
        }
        self.events.insert(port.reads(), bank, bit);
        true
    }
}

//! Configuration, timeout, turn-around and stream errors.
use crate::Request;
hw::errors! {
    /// Bounded hardware waits and secondary errors.
    pub enum Wait {
        /// Software reset completion.
        Reset=>"software reset",
        /// Clock stabilization.
        Lock=>"DP PHY PLL lock",
        /// Completion of a single AUX transaction.
        Aux=>"AUX transfer",
        /// Stream power control.
        LongHop=>"long-hop power on",
        /// Recovery of a partial transaction or resource transition.
        Release=>"DP cleanup",
    }
    /// Invalid requests.
    pub enum Invalid {
        /// Conflicts with the active lifecycle stage.
        State=>"wrong DP state",
        /// Poll or retry policy would not make progress.
        Poll=>"invalid polling or retry parameters",
        /// The selected oscillator rate overflows the timing fields.
        Clock=>"invalid oscillator",
        /// Address or length out of range.
        Message=>"invalid AUX message",
        /// Unordered, zero or overflowing timing fields.
        Mode=>"invalid video timing",
        /// The selected link cannot carry this format.
        Bandwidth=>"insufficient main-link bandwidth",
        /// Unsupported PCM channel or sample layout.
        Format=>"invalid audio format",
        /// Invalid DMA address, period or ring length.
        Buffer=>"invalid cyclic playback buffer",
        /// Connector assignment, rate or lane count conflict.
        Link=>"invalid link configuration",
        /// The protected LINK register address must fit an aligned SMC32 argument.
        CrcAddress=>"invalid protected CRC address",
        /// The receiver selector must contain twenty set bits.
        Selector=>"invalid receiver KSV",
    }
    /// Unsupported hardware or protocol features.
    pub enum Unsupported {
        /// Interlace requires a different timing generator.
        Interlace=>"interlaced mode",
        /// This AUX engine handles basic seven-bit transfers.
        Message=>"unsupported I2C message flags or address",
        /// No downstream sink to train.
        Empty=>"no downstream sink",
    }
    /// Controller, sink and provider failures.
    pub enum Fault {
        /// The resource or PHY provider refused this request.
        Provider(Request)=>"DP request {:?} failed",
        /// A configuration write did not latch.
        Readback{offset:usize,wanted:u32,got:u32}=>"at {offset:#x} wanted {wanted:#x}, got {got:#x}",
        /// Both hardware AUX monitor values.
        Aux{status:u8,monitor:u32,error:u32}=>"AUX result {status}, monitor {monitor:#x}, errors {error:#x}",
        /// Invalid receiver capabilities.
        Sink(dp::Error)=>"receiver capabilities {:?}",
        /// Sink count inconsistent with port capabilities.
        Topology(u8)=>"invalid downstream count {}",
        /// Invalid EDID header or checksum.
        Edid(u8)=>"invalid EDID block {}",
        /// Link training tried all allowed lane/rate combinations.
        Training=>"no stable link",
        /// PCM transfer failed at the DMA controller.
        Dma(hw::error::Kind)=>"playback DMA {:?}",
        /// Secure monitor refused CRC access.
        Monitor=>"secure CRC denied",
        /// The system monitor transport failed before the secure service could reply.
        Conduit(hw::Kind)=>"secure monitor transport {:?}",
        /// The authentication material is unavailable.
        Key=>"transmitter selector invalid",
    }
}
impl i2c::FaultKind for Fault {
    fn bus_kind(&self) -> i2c::ErrorKind {
        use i2c::ErrorKind as K;
        match self {
            Self::Aux {
                status: 1 | 7 | 8, ..
            } => K::NoAck,
            Self::Aux { status: 2, .. } => K::Timeout,
            Self::Aux { status: 4, .. } => K::Busy,
            Self::Aux { status: 5 | 6, .. } => K::Protocol,
            _ => K::Io,
        }
    }
}

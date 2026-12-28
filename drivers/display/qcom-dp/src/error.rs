//! Request, sink and controller errors.
use crate::{Request, aux::AuxFault};
hw::errors! {
    /// Bounded waits and cleanup steps.
    pub enum Wait {
        /// One AUX transaction.
        Aux => "AUX transaction",
        /// PLL core out of reset.
        Core => "PLL core ready",
        /// VCO calibrated.
        Frequency => "PLL frequency found",
        /// PLL phase lock.
        Lock => "PLL lock",
        /// Lanes synchronized.
        Sync => "PHY lane synchronization",
        /// PHY ready.
        Ready => "PHY ready",
        /// Training pattern on the wire.
        Pattern => "training pattern sent",
        /// Controller accepts video.
        Video => "ready for video",
        /// Main link carries video.
        Link => "main link ready",
        /// Idle pattern on the wire.
        Idle => "idle pattern sent",
        /// Sink decodes error correction.
        Fec => "sink error correction",
        /// Cleanup after an earlier error.
        Release => "DP cleanup",
    }
    /// Invalid requests.
    pub enum Invalid {
        /// Wrong lifecycle stage.
        State => "wrong DP state",
        /// Zero attempts or an unpaced wait.
        Timeouts => "invalid polling or retry parameters",
        /// More lanes than the connector assigns.
        Link => "invalid link configuration",
        /// Address or length out of range.
        Message => "invalid AUX message",
        /// Raster or clock out of range.
        Mode => "invalid video timing",
        /// The trained link cannot carry the stream.
        Bandwidth => "insufficient main link bandwidth",
    }
    /// Unsupported hardware or streams.
    pub enum Unsupported {
        /// PHY generation with another register layout.
        Phy(u32) => "DP PHY revision {:#x}",
        /// Only progressive rasters.
        Interlace => "interlaced mode",
        /// Dock without a monitor.
        Empty => "no downstream sink",
    }
    /// Provider, sink and link failures.
    pub enum Fault {
        /// The clock or power owner refused.
        Provider(Request) => "DP request {:?} failed",
        /// AUX transaction without data.
        Aux(AuxFault) => "AUX {:?}",
        /// Receiver capabilities do not parse.
        Sink(dp::Error) => "receiver capabilities {:?}",
        /// EDID header or checksum.
        Edid(u8) => "invalid EDID block {}",
        /// No combination of rate and lanes trained.
        Training => "no stable link",
        /// A running link no longer trains.
        Retrain => "running link lost",
    }
}

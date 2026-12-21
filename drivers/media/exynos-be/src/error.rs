//! Driver errors. Preserve the command queue's cause and time bounds.
use pablo_cmdq as q;
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait{
        /// Command dispatch quiescence.
        Locked=>"ISP command pop lock",
        /// Reset request self-clear.
        Reset=>"ISP software reset",
        /// Matching frame-end interrupt.
        Frame=>"ISP frame completion",
    }
    /// Rejected request or mapping.
    pub enum Invalid{
        /// Dimensions cannot be represented on all selected paths.
        Geometry=>"ISP image geometry",
        /// A scaler or motion-vector ratio exceeds the hardware envelope.
        Scale=>"ISP image scale",
        /// Parameters are internally inconsistent.
        Route=>"ISP stream or memory route",
        /// A program targets a different processor.
        Block=>"Wrong ISP processor",
        /// A temporal reference is missing or has the wrong precision.
        History=>"ISP temporal reference",
        /// Tuning window outside an addressable pixel-processing region.
        Tuning(usize)=>"ISP tuning range at {:#x}",
        /// Wrong controller phase.
        State=>"ISP state",
        /// Plane mapping or ownership.
        Buffer(blit::Error)=>"ISP image buffer {:?}",
        /// Register image, transport or pending command.
        Queue(q::Invalid)=>"ISP queue {}",
    }
    /// Unsupported hardware choices.
    pub enum Unsupported{
        /// Unexpected IP version.
        Version(u32)=>"ISP version {:#x}",
        /// Input or output sample representation is unsupported.
        Format=>"ISP pixel format",
    }
    /// Device or completion protocol failure.
    pub enum Fault{
        /// Command or datapath fault.
        Queue(q::Fault)=>"ISP queue {}",
        /// No lease matches a hardware completion.
        Ownership=>"ISP completion without an image lease",
    }
}
pub(crate) fn queue(e: q::Error) -> Error {
    match e {
        q::Error::Gone => Error::Gone,
        q::Error::Device(f) => Fault::Queue(f).into(),
        q::Error::Unsupported(q::Unsupported::Version(v)) => Unsupported::Version(v).into(),
        q::Error::Invalid(i) => Invalid::Queue(i).into(),
        q::Error::Timeout {
            waiting_for,
            timeout,
        } => Error::Timeout {
            waiting_for: match waiting_for {
                q::Wait::Locked => Wait::Locked,
                q::Wait::Reset => Wait::Reset,
                q::Wait::Frame => Wait::Frame,
            },
            timeout,
        },
    }
}

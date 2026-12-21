//! Driver errors. Preserve the command queue's cause and time bounds.
use pablo_cmdq as q;
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait{
        /// Command dispatch quiescence.
        Locked=>"GDC command pop lock",
        /// Reset request self-clear.
        Reset=>"GDC software reset",
        /// Matching frame-end interrupt.
        Frame=>"GDC frame completion",
    }
    /// Rejected request or mapping.
    pub enum Invalid{
        /// Invalid surface extent or crop.
        Geometry=>"GDC image or crop geometry",
        /// Unsupported upscaling ratio.
        Scale=>"GDC scaler range",
        /// Pitch outside the usable range.
        Pitch=>"GDC stride or alignment",
        /// A noncanonical displacement.
        Grid=>"GDC displacement exceeds 24 bits",
        /// Wrong controller phase.
        State=>"GDC state",
        /// Plane mapping or ownership.
        Buffer(blit::Error)=>"GDC image buffer {:?}",
        /// Block layout arithmetic.
        Compression(sbwc::Error)=>"GDC compressed layout {:?}",
        /// Register image, transport or pending command.
        Queue(q::Invalid)=>"GDC queue {}",
    }
    /// Unsupported hardware choices.
    pub enum Unsupported{
        /// Unexpected IP version.
        Version(u32)=>"GDC version {:#x}",
        /// Input and output sampling must match.
        Sampling=>"GDC chroma sampling change",
        /// Dedicated output FIFO unavailable or format incompatible.
        Stream=>"GDC stream format or version",
        /// This revision lacks the requested compression.
        Compression=>"GDC compression for this packing and revision",
    }
    /// Device or completion protocol failure.
    pub enum Fault{
        /// Command or datapath fault.
        Queue(q::Fault)=>"GDC queue {}",
        /// No lease matches a hardware completion.
        Ownership=>"GDC completion without an image lease",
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

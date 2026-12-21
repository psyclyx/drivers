//! Driver errors. Preserve the command queue's cause and time bounds.
use pablo_cmdq as q;
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait{
        /// Command dispatch quiescence.
        Locked=>"MCSC command pop lock",
        /// Reset request self-clear.
        Reset=>"MCSC software reset",
        /// Matching frame-end interrupt.
        Frame=>"MCSC frame completion",
    }
    /// Rejected request or mapping.
    pub enum Invalid{
        /// Input, crop or output extent or alignment.
        Geometry=>"MCSC image or crop geometry",
        /// Scale factor outside the hardware envelope.
        Scale=>"MCSC scaler range",
        /// Pitch outside the usable range.
        Pitch=>"MCSC stride or alignment",
        /// Missing, duplicate or unavailable output.
        Port=>"MCSC writeback port",
        /// Distinct or invalid batch lengths.
        Count=>"MCSC FRO count",
        /// Invalid brightness, contrast, hue, saturation or clipping controls.
        Color=>"MCSC color adjustment",
        /// Detail gain exceeds the recomposition field.
        Weight=>"MCSC high-frequency contribution",
        /// No current high-frequency input available for a producer.
        Detail=>"MCSC high-frequency input",
        /// The compressed outputs exceed the shared line store.
        Sram=>"MCSC SBWC line store",
        /// Wrong controller phase.
        State=>"MCSC state",
        /// Plane mapping or ownership.
        Buffer(blit::Error)=>"MCSC image buffer {:?}",
        /// Block layout arithmetic.
        Compression(sbwc::Error)=>"MCSC compressed layout {:?}",
        /// Register image, transport or pending command.
        Queue(q::Invalid)=>"MCSC queue {}",
    }
    /// Unsupported hardware choices.
    pub enum Unsupported{
        /// Unexpected IP version.
        Version(u32)=>"MCSC version {:#x}",
        /// Unsupported pixel type or sampling.
        Format=>"MCSC writeback format",
        /// Compression unavailable on the specified port or pixel type.
        Compression=>"MCSC compression and packing",
        /// Invalid port combination or format for hardware flow control.
        Flow=>"MCSC HWFC routing",
    }
    /// Device or completion protocol failure.
    pub enum Fault{
        /// Command or datapath fault.
        Queue(q::Fault)=>"MCSC queue {}",
        /// No lease matches a hardware completion.
        Ownership=>"MCSC completion without an image lease",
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

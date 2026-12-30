//! [`Cores`]: what a test can put in the place of tiler and shader cores.
//!
//! The model runs command streams, and knows nothing of vertices, pixels or
//! shaders. Whoever does can take the instructions about them and work on
//! the memory that the stream's address space has, through the model's own
//! translations and caches.

/// The memory of the stream's address space.
///
/// `false`: the access went nowhere. The model has seen to the fault, if it
/// was one. Then [`Cores::before`] gives up, and gets the same instruction
/// again if the stream goes on.
pub trait Memory {
    /// Read as shader cores do.
    fn read(&mut self, va: u64, dst: &mut [u8]) -> bool;
    /// Fetch instructions of a shader.
    fn fetch(&mut self, va: u64, dst: &mut [u8]) -> bool;
    /// Write as shader cores do.
    fn write(&mut self, va: u64, src: &[u8]) -> bool;
}

/// Tiler and shader cores.
pub trait Cores {
    /// The ring calls a stream.
    fn begin(&mut self);
    /// `RUN_IDVS` or `RUN_FRAGMENT` is about to be issued. The error becomes
    /// a `CS_FAULT` of that exception type, and the stream goes on.
    fn before(&mut self, instruction: u64, memory: &mut dyn Memory) -> Result<(), u8>;
    /// Any other instruction of a called stream has been executed.
    fn after(&mut self, instruction: u64);
}

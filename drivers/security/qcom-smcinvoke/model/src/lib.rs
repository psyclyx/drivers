//! Object marshalling and scripted QTEE firmware through registered DMA.
#![forbid(unsafe_code)]
mod firmware;
pub use firmware::{Answer, Callback, Command, Firmware, Reference, Step};
pub use scm_model::endpoint::Failure;
/// Simulated single-attempt secure monitor with object service responses.
pub type Model<'a, D> = scm_model::endpoint::Endpoint<'a, D, Firmware>;
impl scm_model::endpoint::Service for Firmware {
    fn reply(&mut self, bus: &mut sim::Bus, r: &scm::Request) -> Option<scm::Reply> {
        Self::reply(self, bus, r)
    }
}

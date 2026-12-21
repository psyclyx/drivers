//! Synthetic packet fixture.
use google_usf::{Buffers, Config, Controller, Slot};

pub(crate) struct Memory {
    request: [u8; 4096],
    packet: [u8; 1024],
    assembly: [u8; 4096],
    reply: [u8; 4096],
    slots: [Slot; 3],
}
impl Memory {
    pub(crate) fn new() -> Self {
        Self {
            request: [0; 4096],
            packet: [0; 1024],
            assembly: [0; 4096],
            reply: [0; 4096],
            slots: [Slot::new(); 3],
        }
    }
    pub(crate) fn buffers(&mut self) -> Buffers<'_> {
        Buffers {
            request: &mut self.request,
            packet: &mut self.packet,
            assembly: &mut self.assembly,
            reply: &mut self.reply,
            slots: &mut self.slots,
        }
    }
    pub(crate) fn attach(&mut self, config: Config) -> Controller<'_> {
        Controller::new(config, 11, self.buffers()).unwrap()
    }
}

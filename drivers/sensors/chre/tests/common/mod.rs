//! Synthetic host storage and short transport bounds.
use chre::{Buffers, Code, Config, Controller, Notice, Receipt, Retries, Timeouts};
use hw::{Bound, time::ms};
pub(crate) const CLIENT: u16 = 29;
pub(crate) const CONFIG: Config = Config {
    client: CLIENT,
    timeouts: Timeouts {
        request: Bound::new(ms(16), ms(1)),
        load: Bound::new(ms(8), ms(1)),
        delivery: Bound::new(ms(12), ms(1)),
        dump: Bound::new(ms(20), ms(1)),
        publish: Bound::new(ms(6), ms(1)),
    },
    retries: Retries {
        attempts: 4,
        interval: ms(3),
        retention: ms(36),
    },
};
pub(crate) fn reject(_: Notice<'_>) -> Code {
    Code::DESTINATION_NOT_FOUND
}
pub(crate) struct Memory {
    request: [u8; 1020],
    packet: [u8; 1020],
    receipts: [Receipt; 4],
}
impl Memory {
    pub(crate) fn new() -> Self {
        Self {
            request: [0; 1020],
            packet: [0; 1020],
            receipts: [Receipt::EMPTY; 4],
        }
    }
    pub(crate) fn buffers(&mut self) -> Buffers<'_> {
        Buffers {
            request: &mut self.request,
            packet: &mut self.packet,
            receipts: &mut self.receipts,
        }
    }
    pub(crate) fn attach(&mut self) -> Controller<'_> {
        Controller::new(CONFIG, self.buffers()).unwrap()
    }
}

//! Synthetic sensor identity and host storage.
use hw::{Bound, time::ms};
use qcom_see::{Buffers, Config, Controller, Notice, Protocol, Slot, Suid, Timeouts};

pub(crate) const SENSOR: Suid = Suid {
    low: 1001,
    high: 2002,
};
const BOUND: Bound = Bound::new(ms(30), ms(1));
pub(crate) fn ignore(_: Notice<'_>) {}
pub(crate) struct Memory {
    tx: [u8; 1024],
    rx: [u8; 2048],
    slots: [Slot; 2],
}
impl Memory {
    pub(crate) fn new() -> Self {
        Self {
            tx: [0; 1024],
            rx: [0; 2048],
            slots: [Slot::EMPTY; 2],
        }
    }
    pub(crate) fn attach(&mut self, protocol: Protocol) -> Controller<'_> {
        let config = Config {
            protocol,
            timeouts: Timeouts {
                connect: BOUND,
                response: BOUND,
                flush: BOUND,
            },
        };
        Controller::new(
            Buffers {
                request: &mut self.tx,
                packet: &mut self.rx,
                subscriptions: &mut self.slots,
            },
            config,
        )
        .unwrap()
    }
}

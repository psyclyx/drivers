//! Binding and event polling shared by firmware virtual interfaces.
use super::{Completion, Control, Device, Poll, Power, Ring, Wait};
use crate::Result;
use hw::{Bound, BusAddr, DmaBuffer, Hal, Mmio, wait::Paced};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Owner {
    queues: BusAddr,
    input: BusAddr,
    response: BusAddr,
    epoch: u64,
}
impl Owner {
    pub(super) fn new<M: Mmio, B: DmaBuffer, D: DmaBuffer>(
        radio: &Device<'_, M, B>,
        control: &Control<D>,
    ) -> Self {
        Self {
            queues: radio.dma.bus_addr(),
            input: control.input.bus_addr(),
            response: control.response.bus_addr(),
            epoch: radio.ctrl.epoch,
        }
    }
}

// IF and command replies share the control ring. After the reply
// arrives keep returning unrelated traffic to the caller and declining
// sleep requests until the expected notification arrives.
pub(super) async fn wait<M: Mmio, B: DmaBuffer>(
    radio: &mut Device<'_, M, B>,
    h: &(impl Hal + ?Sized),
    bound: Bound,
    mut receive: impl FnMut(Completion) -> bool,
) -> Result<()> {
    let mut wait = Paced::start(h, Wait::Interface, bound);
    loop {
        let bits = radio.take_mailbox()?;
        if !bits.is_empty() && receive(Completion::Mailbox(bits)) {
            return wait.ready(Ok(()));
        }
        if radio.power() == Power::Requested {
            radio.answer_sleep(h, false).await?;
        }
        if let Poll::Item(c) = radio.poll(h, Ring::Control)?
            && receive(c)
        {
            return wait.ready(Ok(()));
        }
        radio.ctrl.presence()?;
        wait.not_yet_unread().await?;
    }
}

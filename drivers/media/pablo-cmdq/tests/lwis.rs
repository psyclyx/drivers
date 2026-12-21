//! One owner acknowledges commands. A client broker schedules the
//! next frame from the same source bits as the LWIS event bindings.
mod common;
use common::*;
use google_lwis::zuma::{gdc, mcsc};
use lwis::{
    Broker, Context, Control, EventId, FenceStatus, Input, Request, Scheduler, Source, Tracker,
    Trigger,
};
use pablo_cmdq::{Frame, regs as r};

struct Vote(Option<EventId>);
impl Source for Vote {
    type Error = core::convert::Infallible;
    fn set_enabled(&mut self, id: EventId, enabled: bool) -> Result<(), Self::Error> {
        self.0 = enabled.then_some(id);
        Ok(())
    }
}
#[test]
fn frame_end_releases_next_submission() {
    let s = world();
    let mut c = bring_up(&s);
    let owner = 12;
    let end = gdc::INT0.event(owner, 0, 1).unwrap();
    let mut rows = [Tracker::new(end)];
    let mut broker = Broker::new(owner, &mut rows).unwrap();
    let mut votes = Vote(None);
    broker
        .set(&mut votes, end, 3, Control::QUEUE | Control::ONCE)
        .unwrap();
    let mut q = Scheduler::<Frame, 2, 1>::new();
    let next = Frame::single(101);
    q.submit(
        s.now(),
        Request::new(next, Trigger::On(Input::next(end))),
        |id| broker.counter(id).unwrap(),
        |_| FenceStatus::Pending,
    )
    .unwrap();
    c.submit(&s, Frame::single(100), IMAGE).unwrap();
    let irq = c.irq_handle();
    s.advance(hw::time::us(100));
    let captured = irq.take_irq().unwrap().unwrap();
    let done = c.on_irq(&s, captured).unwrap().unwrap();
    assert_eq!(done.frame.id, 100);
    let mut pipeline = captured.events.pipeline;
    while pipeline != 0 {
        let bit = pipeline.trailing_zeros() as u8;
        pipeline &= pipeline - 1;
        let event = gdc::INT0.event(owner, 0, bit).unwrap();
        if votes.0 == Some(event) {
            let delivery = broker.emit(&mut votes, event, s.now(), false).unwrap();
            assert_eq!(delivery.queues, 1 << 3);
            assert_eq!(q.event(delivery.event).unwrap(), 1);
        }
    }
    assert!(votes.0.is_none());
    let task = q.dispatch(s.now(), Context::Worker).unwrap();
    c.submit(&s, task.program.unwrap(), IMAGE).unwrap();
    assert_eq!(s.run(c.wait(&s)).unwrap().frame, next);
    q.finish(task.ticket, true).unwrap();
    assert_eq!(q.active(), 0);
}

#[test]
fn queue_and_scaler_causes_retain_their_namespaces() {
    assert_eq!(gdc::INT0.bits() & r::ERRORS, r::ERRORS);
    assert_eq!(mcsc::INT0.bits() & r::ERRORS, r::ERRORS);
    for group in [gdc::INT1, mcsc::INT1] {
        assert_eq!(group.event(7, 0, 0), Some(EventId::irq(7, 32)));
    }
    assert_eq!(gdc::CMDQ_INT.event(7, 0, 7), Some(EventId::irq(7, 71)));
    assert_eq!(mcsc::CMDQ_INT.event(7, 0, 7), None);
}

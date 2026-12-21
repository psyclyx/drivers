//! Shared lifecycle around the real GSI engine.
#![allow(dead_code, unreachable_pub)]
use hw::Window;
use qcom_ipa::{
    Commands, Data,
    monitor::{self, Monitor},
};
use qcom_ipa_model::{
    MAILBOX,
    fixture::{Core, Dma, Engine, Map, System},
};
pub type Command<'a> = Commands<'a, Window<Map>, Dma>;
pub type Lan<'a, 'b> = Data<'a, 'b, Window<Map>, Dma>;
pub fn stop(
    s: &System,
    controller: &mut Core<'_>,
    engine: &mut Engine,
    cmd: &mut Command<'_>,
    lan: &mut Lan<'_, '_>,
) {
    s.run(controller.quiesce(s)).unwrap();
    s.run(engine.release(s, lan.queue_mut())).unwrap();
    while lan.cancelled().unwrap().is_some() {}
    s.run(engine.release(s, cmd.queue_mut())).unwrap();
    engine.shutdown(s).unwrap();
    controller.shutdown(s).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations, Vec::<&str>::new()));
}
pub fn pending(f: impl Future) {
    let mut pin = core::pin::pin!(f);
    let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
    assert!(pin.as_mut().poll(&mut cx).is_pending());
}
pub fn monitor(s: &System) -> Monitor<Window<Map>, Dma> {
    Monitor::new(
        Window::new(s.mmio(), MAILBOX),
        s.alloc(monitor::SLOTS * monitor::BYTES, 64),
        s.alloc(monitor::SCRATCH, 64),
    )
    .unwrap()
}
pub fn deliver(s: &System, index: usize) {
    s.with_device(|m, cx| {
        let event = m.gsi.deferred.remove(index).unwrap();
        m.gsi.post(cx, event);
    });
}

//! Address reuse, queued alert ownership and cancellation recovery.
mod common;
use common::{
    Plan, clock, empty, headset, id, links, playback, rx, settings, started, swr, target, tx,
};
use hw::{Diag, Kind, Sleep, exec::step};
use qcom_swr::Controller as Host;
use qcom_swr_model::{Model as Swr, ModelConfig as SwrConfig};
use sim::{DMA_BASE, Sim};
use soundwire::{Bus, Direction, Number};
use soundwire_model::Model as Link;
use wcd937x::{Controller, Error, Events, Invalid, Protection, State, regs};
use wcd937x_model::{Model, ModelConfig, Reset};

#[test]
fn tx_identity_includes_generation_support_and_is_checked_before_ack() {
    let s = clock();
    for (old, new) in [(None, Some(0)), (Some(0), None), (Some(u64::MAX), Some(0))] {
        let mut link = tx(ModelConfig::default());
        let mut c = Controller::new(settings()).unwrap();
        link.generation = old;
        s.run(c.start(&mut link, &s, links())).unwrap();
        let previous = link.commands.len();
        link.generation = new;
        assert_eq!(s.run(c.interrupts(&mut link, &s)), Err(Error::Gone));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.links(), None);
        assert_eq!(link.commands.len(), previous);
        assert_eq!(
            s.run(c.emergency_stop(&mut link, &s)),
            Err(Invalid::State.into())
        );
        assert_eq!(link.commands.len(), previous);
        let mut pin = Reset::new(link.devices.get_mut(&links().tx).unwrap());
        s.run(c.reset(&mut pin, &s, Reset::LINE)).unwrap();
        s.run(c.start(&mut link, &s, links())).unwrap();
        s.run(c.stop(&mut link, &s)).unwrap();
    }
}

#[test]
fn changed_receive_enumeration_leaves_only_emergency_tx() {
    let s = clock();
    let mut control = tx(ModelConfig::default());
    let mut output = rx();
    control.generation = Some(30);
    output.generation = Some(60);
    let mut c = Controller::new(settings()).unwrap();
    s.run(c.start(&mut control, &s, links())).unwrap();
    c.bind_links(&control, &output, &s).unwrap();
    let path = playback();
    let out = Plan::new(Direction::Playback, path.signals().unwrap());
    s.run(c.play(&mut control, &mut output, &s, path, out.routes()))
        .unwrap();
    assert_ne!(target(&mut control).value(regs::ANA_HPH) & 0xc0, 0);
    let before = (control.commands.len(), output.commands.len());
    output.generation = Some(61);
    assert_eq!(
        s.run(c.stop_playback(&mut control, &mut output, &s, empty())),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!((control.commands.len(), output.commands.len()), before);
    s.run(c.emergency_stop(&mut control, &s)).unwrap();
    assert_eq!(target(&mut control).value(regs::ANA_HPH) & 0xc0, 0);
    assert_eq!(output.commands.len(), before.1);
    c.offline(&s);
    assert_eq!(c.links(), None);
}

#[test]
fn alerts_are_ordered_once_per_consumer_and_retired_at_reconfiguration() {
    let (s, mut c, mut control) = started();
    let mut output = rx();
    let path = playback();
    let out = Plan::new(Direction::Playback, path.signals().unwrap());
    s.run(c.arm_headset(&mut control, &s, headset())).unwrap();
    s.run(c.play(&mut control, &mut output, &s, path, out.routes()))
        .unwrap();
    target(&mut control).raise(Events::LEFT_OCP);
    let first = s.run(c.interrupts(&mut control, &s)).unwrap();
    assert_eq!(
        s.run(c.protect(&mut control, &s, first)),
        Ok(Protection::Rearmed(Events::LEFT_OCP))
    );
    assert_eq!(
        s.run(c.protect(&mut control, &s, first)),
        Err(Invalid::Stale.into())
    );
    s.run(c.service_jack_irq(&mut control, &s, first)).unwrap();
    assert_eq!(
        s.run(c.service_jack_irq(&mut control, &s, first)),
        Err(Invalid::Stale.into())
    );
    target(&mut control).raise(Events::LEFT_OCP);
    let queued = s.run(c.interrupts(&mut control, &s)).unwrap();
    s.run(c.stop_playback(&mut control, &mut output, &s, empty()))
        .unwrap();
    s.run(c.play(&mut control, &mut output, &s, path, out.routes()))
        .unwrap();
    let before = control.commands.len();
    assert_eq!(
        s.run(c.protect(&mut control, &s, queued)),
        Err(Invalid::Stale.into())
    );
    assert_eq!(control.commands.len(), before);
    s.run(c.service_jack_irq(&mut control, &s, queued)).unwrap();

    let queued = s.run(c.interrupts(&mut control, &s)).unwrap();
    s.run(c.disarm_headset(&mut control, &s)).unwrap();
    s.run(c.arm_headset(&mut control, &s, headset())).unwrap();
    assert_eq!(
        s.run(c.service_jack_irq(&mut control, &s, queued)),
        Err(Invalid::Stale.into())
    );
    assert_eq!(
        s.run(c.protect(&mut control, &s, queued)),
        Ok(Protection::Unrelated)
    );
}

#[test]
fn reused_unicast_on_new_manager_generation_is_not_an_existing_binding() {
    let s = Sim::new(
        Swr::with_bus(SwrConfig::default(), tx(ModelConfig::default())),
        DMA_BASE,
    );
    let mut link = Host::<_, 8>::new(s.mmio(), None, swr()).unwrap();
    let mut c = Controller::new(settings()).unwrap();
    for iteration in 1..=2 {
        s.run(link.start(&s)).unwrap();
        assert_eq!(Bus::generation(&link), Some(iteration));
        assert_eq!(s.run(link.discover(&s, id())).unwrap().number, links().tx);
        if iteration == 1 {
            s.run(c.start(&mut link, &s, links())).unwrap();
            link.offline(&s);
            s.with_device(|m, _| m.power_loss());
        } else {
            let before = s.with_device(|m, _| m.bus.commands.len());
            assert_eq!(
                s.run(c.arm_headset(&mut link, &s, headset())),
                Err(Error::Gone)
            );
            assert_eq!(s.with_device(|m, _| m.bus.commands.len()), before);
            assert_eq!(c.state(), State::Failed);
            assert_eq!(c.links(), None);
            s.run(link.stop(&s)).unwrap();
        }
    }
    let records = s.records();
    assert_eq!(
        probe::audit::fences(&records, qcom_swr::regs::SWRM).next(),
        None
    );
    assert_eq!(
        probe::audit::sync(&records, qcom_swr::regs::SWRM).next(),
        None
    );
}

/// Withhold the host completion after a device register transfer.
struct Interrupted<'a> {
    bus: &'a mut Link<Model>,
    at: usize,
}
impl Interrupted<'_> {
    async fn delivered(&self) {
        if self.bus.commands.len() == self.at {
            core::future::pending::<()>().await;
        }
    }
}
impl Bus for Interrupted<'_> {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        self.bus.generation()
    }
    fn assignment(&self, number: Number) -> Option<u64> {
        self.bus.assignment(number)
    }
    async fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
    ) -> Result<u8, Kind> {
        let value = self.bus.read(h, device, reg).await?;
        self.delivered().await;
        Ok(value)
    }
    async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        device: Number,
        reg: u16,
        value: u8,
    ) -> Result<(), Kind> {
        self.bus.write(h, device, reg, value).await?;
        self.delivered().await;
        Ok(())
    }
}

#[test]
fn cancellation_during_any_codec_ack_step_cannot_resume_normal_traffic() {
    for position in 1..32 {
        let (s, mut c, mut link) = started();
        target(&mut link).raise(Events::LEFT_OCP | Events::AUX_SHORT | Events::LDO_SHORT);
        let start = link.commands.len();
        let mut held = Interrupted {
            at: start + position,
            bus: &mut link,
        };
        let result = step(core::pin::pin!(c.interrupts(&mut held, &s)));
        if let core::task::Poll::Ready(done) = result {
            assert!(done.unwrap().active.contains(Events::LEFT_OCP));
            assert_eq!(link.commands.len(), start + position - 1);
            println!("Codec acknowledgement {} operations", position - 1);
            assert_eq!(c.state(), State::Running);
            return;
        }
        assert_eq!(c.state(), State::Changing);
        assert_eq!(
            s.run(c.interrupts(&mut link, &s)),
            Err(Invalid::State.into())
        );
        assert_eq!(link.commands.len(), start + position);
        c.offline(&s);
        assert_eq!(c.state(), State::Failed);
    }
    panic!("acknowledgement did not finish")
}

#[test]
fn reenumeration_and_hotplug_revoke_a_bound_codec_before_the_next_access() {
    for reset in [false, true] {
        let s = Sim::new(
            Swr::with_bus(SwrConfig::default(), tx(ModelConfig::default())),
            DMA_BASE,
        );
        let mut link = Host::<_, 8>::new(s.mmio(), None, swr()).unwrap();
        let mut c = Controller::new(settings()).unwrap();
        s.run(link.start(&s)).unwrap();
        let handle = link.irq_handle().unwrap();
        link.on_irq(handle.take_irq().unwrap().unwrap()).unwrap();
        s.run(c.start(&mut link, &s, links())).unwrap();
        let old = link.assignment(links().tx);
        if reset {
            s.run(link.reenumerate(&s)).unwrap();
        } else {
            let target = s.with_device(|m, _| m.detach(links().tx).unwrap());
            link.on_irq(handle.take_irq().unwrap().unwrap()).unwrap();
            s.with_device(|m, _| m.attach(target));
            link.on_irq(handle.take_irq().unwrap().unwrap()).unwrap();
        }
        assert_eq!(s.run(link.discover(&s, id())).unwrap().number, links().tx);
        assert_ne!(link.assignment(links().tx), old);
        let count = s.with_device(|m, _| m.bus.commands.len());
        assert_eq!(s.run(c.interrupts(&mut link, &s)), Err(Error::Gone));
        assert_eq!(s.with_device(|m, _| m.bus.commands.len()), count);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.links(), None);
        assert_eq!(
            probe::audit::sync(&s.records(), qcom_swr::regs::SWRM).next(),
            None
        );
        assert_eq!(
            probe::audit::fences(&s.records(), qcom_swr::regs::SWRM).next(),
            None
        );
    }
}

#[test]
fn cancellation_during_gain_or_rearm_requires_immediate_shutdown() {
    for gain in [false, true] {
        let mut done = false;
        for position in 1..24 {
            let (s, mut c, mut control) = started();
            let mut output = rx();
            let path = playback();
            let out = Plan::new(Direction::Playback, path.signals().unwrap());
            s.run(c.play(&mut control, &mut output, &s, path, out.routes()))
                .unwrap();
            target(&mut control).raise(Events::LEFT_OCP);
            let irq = s.run(c.interrupts(&mut control, &s)).unwrap();
            let start = control.commands.len();
            let mut held = Interrupted {
                bus: &mut control,
                at: start + position,
            };
            let result = step(core::pin::pin!(async {
                if gain {
                    c.output_gain(&mut held, &output, &s, wcd937x::Output::Left, 3)
                        .await
                } else {
                    c.protect(&mut held, &s, irq).await.map(|_| ())
                }
            }));
            if let core::task::Poll::Ready(result) = result {
                result.unwrap();
                assert_eq!(c.state(), State::Running);
                println!("gain={gain}: {} operations", position - 1);
                done = true;
                break;
            }
            assert_eq!(c.state(), State::Changing);
            assert_eq!(c.playback(), Some(path));
            assert_eq!(
                s.run(c.protect(&mut control, &s, irq)),
                Err(Invalid::State.into())
            );
            assert_eq!(control.commands.len(), start + position);
            s.run(c.emergency_stop(&mut control, &s)).unwrap();
            assert_eq!(c.state(), State::Failed);
            assert_eq!(target(&mut control).value(regs::ANA_HPH) & 0xc0, 0);
        }
        assert!(done);
    }
}

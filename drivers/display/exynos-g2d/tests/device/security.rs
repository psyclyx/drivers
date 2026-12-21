//! Mixed image ownership and protection failures on the real DMA path.
use super::{Family, Model, ModelConfig, Power, cfg, world_with};
use crate::common::{command_memory, image, image_memory, job, layer};
use blit::{Address, Engine, Rect};
use exynos_g2d::{Controller, Error, Fault, Invalid, Layer, Pixel, State, Vote, regs};
use exynos_g2d_model::{Fault as Injection, MONITOR};
use hw::{DmaBuffer, Window};
use sim::{Sim, SimDma, SimMmio};
use smccc::exynos::media::{Error as Rejection, State as Grant};
use smccc_model::{Conduit, media::Fault as Refusal};
use video::{Allocation, Arena, Protected};

type D = SimDma<Model>;
type M = SimMmio<Model>;
type Device<'a> = Controller<M, D, 4, 2, Allocation<D, D>, Conduit<'a, Window<M>, Model>>;

fn setup(s: &Sim<Model>) -> (Device<'_>, Power) {
    let secure = || {
        let d = s.alloc(128, 128);
        s.with_device(|m, _| m.map_protected(&d)).unwrap();
        let a = Arena::of(&d).unwrap();
        Allocation::Protected(Protected::new(d, a))
    };
    let images = [
        secure(),
        secure(),
        secure(),
        Allocation::Mapped(image_memory(s, 128)),
    ];
    let monitor = Conduit::new(s, Window::new(s.mmio(), MONITOR));
    let mut cfg = cfg();
    cfg.family = s.with_device(|m, _| m.config().family);
    let mut c = Device::protected(s.mmio(), cfg, images, command_memory(s, 2), monitor).unwrap();
    let mut power = Power::default();
    s.run(c.start(s, &mut power)).unwrap();
    s.run(c.reserve(s, &mut power, &[job(1, &[layer(), ordinary()])]))
        .unwrap();
    (c, power)
}
fn ordinary() -> Layer<'static> {
    Layer::image(image(Pixel::Abgr8888, 4, 2, 3), Rect::from_size(4, 2))
}
fn refuse(s: &Sim<Model>, fault: Refusal) {
    s.with_device(|m, _| m.inject(Injection::Protection(fault)));
}
fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}

#[test]
fn source_banks_and_writeback_follow_storage_on_all_revisions() {
    for family in [Family::Gs101, Family::Gs201, Family::Zuma] {
        let s = world_with(ModelConfig {
            family,
            ..ModelConfig::default()
        });
        let (mut c, mut power) = setup(&s);
        let command = |on| [0x8200_2010, 0, 37, on, 0, 0, 0, 0];
        assert_eq!(c.protection(), Some(Grant::Free));
        assert_eq!(
            c.buffers().read(Address::base(0), &mut [0; 4]),
            Err(blit::Error::Protection)
        );
        c.buffers()
            .write(Address::base(3), &[0x45, 0x85, 0x14, 0xff])
            .unwrap();
        let sources = [ordinary(), layer()];
        let first = c.submit(&s, &job(1, &sources)).unwrap();
        let second = c.submit(&s, &job(2, &[layer()])).unwrap();
        assert_eq!(c.protection(), Some(Grant::Held));
        assert_eq!(c.buffers().busy(), 15);
        let batch = s.run(c.wait(&s)).unwrap();
        assert_eq!(batch.tickets().collect::<Vec<_>>(), [first]);
        assert_eq!(c.buffers().busy(), 5);
        assert_eq!(c.protection(), Some(Grant::Held));
        let irq = c.irq_handle();
        s.advance(hw::time::us(50));
        let batch = c.on_irq(&s, irq.take_irq().unwrap().unwrap()).unwrap();
        assert_eq!(batch.tickets().collect::<Vec<_>>(), [second]);
        assert_eq!(c.protection(), Some(Grant::Free));
        s.with_device(|m, _| {
            assert_eq!(m.monitor().calls(), [command(1), command(0)]);
            let shift = u32::from(family == Family::Zuma);
            assert_eq!(m.frames()[0].protection, 0x100_0000 | (2 << shift));
            assert_eq!(m.frames()[1].protection, 0x100_0000 | (1 << shift));
        });
        let clear = [Layer::solid(0xff12_3456, Rect::from_size(4, 2))];
        s.run(c.run(&s, &mut power, &job(1, &clear))).unwrap();
        s.run(c.run(&s, &mut power, &job(3, &clear))).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.frames()[2].protection, 0x100_0000);
            assert_eq!(m.frames()[3].protection, 0);
            assert_eq!(m.errors().len(), 0);
        });
        s.run(c.stop(&s, &mut power)).unwrap();
        let ([_, _, _, Allocation::Mapped(map)], _, Some(_)) = c.into_parts() else {
            panic!()
        };
        assert_eq!(map.read_u32_le(0), 0xff12_3456);
    }
}

#[test]
fn reject_protected_input_to_unprotected_target_before_publication() {
    let s = world();
    let (mut c, mut p) = setup(&s);
    assert_eq!(
        c.submit(&s, &job(3, &[layer()])),
        Err(Invalid::Protection.into())
    );
    assert_eq!(c.pending(), 0);
    assert_eq!(c.buffers().busy(), 0);
    s.with_device(|m, _| assert_eq!(m.monitor().calls().len(), 0));
    s.run(c.stop(&s, &mut p)).unwrap();
}

#[test]
fn monitor_refusal_prevents_access_then_retains_pending_slots_until_retry() {
    let s = world();
    let (mut c, mut power) = setup(&s);
    refuse(&s, Refusal::Deny(0x33));
    let error = Err(Fault::Protection(Rejection::Status(0x33)).into());
    assert_eq!(c.submit(&s, &job(1, &[layer()])), error);
    assert_eq!(c.protection(), Some(Grant::Free));
    assert_eq!(c.buffers().busy(), 0);
    assert_eq!(c.state(), State::Failed);
    s.run(c.recover(&s, &mut power)).unwrap();
    let t = c.submit(&s, &job(1, &[layer()])).unwrap();
    refuse(&s, Refusal::Deny(9));
    assert_eq!(
        s.run(c.wait(&s)),
        Err(Fault::Protection(Rejection::Status(9)).into())
    );
    assert!(c.active(t));
    assert_eq!(c.protection(), Some(Grant::Held));
    refuse(&s, Refusal::Deny(2));
    assert_eq!(
        s.run(c.stop(&s, &mut power)),
        Err(Fault::Protection(Rejection::Status(2)).into())
    );
    assert_eq!(c.buffers().busy(), 3);
    assert_ne!(c.vote(), Vote::OFF);
    s.run(c.stop(&s, &mut power)).unwrap();
    assert_eq!(c.protection(), Some(Grant::Free));
    assert_eq!(c.buffers().busy(), 0);
    assert_eq!(c.vote(), Vote::OFF);
}

#[test]
fn missing_acknowledgements_keep_both_resource_domains_pinned() {
    for early in [true, false] {
        let s = world();
        let (mut c, mut power) = setup(&s);
        if early {
            refuse(&s, Refusal::LostAck);
            assert_eq!(c.submit(&s, &job(1, &[layer()])), Err(Error::Gone));
        } else {
            c.submit(&s, &job(1, &[layer()])).unwrap();
            refuse(&s, Refusal::LostAck);
            assert_eq!(s.run(c.wait(&s)), Err(Error::Gone));
        }
        s.with_device(|m, _| assert_eq!(m.monitor().engine(), early));
        assert_eq!(c.protection(), Some(Grant::Uncertain));
        assert_eq!(c.buffers().busy(), if early { 0 } else { 3 });
        assert_ne!(c.vote(), Vote::OFF);
        assert_eq!(s.run(c.stop(&s, &mut power)), Err(Error::Gone));
        s.run(c.isolated(&s, &mut power)).unwrap();
        assert_eq!(c.vote(), Vote::OFF);
        assert_eq!(c.protection(), Some(Grant::Free));
        assert_eq!(c.buffers().busy(), 0);
    }
}

#[test]
fn active_removal_and_failed_release_require_isolation() {
    let s = world();
    let (mut c, mut power) = setup(&s);
    let ticket = c.submit(&s, &job(1, &[layer()])).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.wait(&s)), Err(Error::Gone));
    refuse(&s, Refusal::Deny(4));
    assert_eq!(
        s.run(c.isolated(&s, &mut power)),
        Err(Fault::Protection(Rejection::Status(4)).into())
    );
    assert!(c.active(ticket));
    s.run(c.isolated(&s, &mut power)).unwrap();
    assert!(!c.active(ticket));
    assert_eq!(c.protection(), Some(Grant::Free));
    assert_eq!(c.vote(), Vote::OFF);
}

#[test]
fn independently_decoded_mask_is_required_even_on_reused_slots() {
    let s = world();
    let (mut c, mut power) = setup(&s);
    c.submit(&s, &job(1, &[layer()])).unwrap();
    s.run(c.wait(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Ignore(Some(regs::JOB_LAYER_SECURE.offset))));
    c.submit(&s, &job(1, &[layer()])).unwrap();
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Device(Fault::Status(_)))
    ));
    assert_ne!(c.buffers().busy(), 0);
    s.run(c.stop(&s, &mut power)).unwrap();
    assert_eq!(c.protection(), Some(Grant::Free));
}

#[test]
fn invalid_construction_returns_control_of_borrowed_leases() {
    let s = world();
    let mut loan = s.alloc(4096, 4096);
    let area = Arena::of(&loan).unwrap();
    let mut other = s.alloc(4096, 4096);
    let view = [
        Protected::new(&mut loan, area),
        Protected::new(&mut other, area),
    ];
    let result = Controller::<_, _, 2, 1, _, _>::protected(
        s.mmio(),
        cfg(),
        view,
        command_memory(&s, 1),
        smccc_model::Model::default(),
    );
    assert!(matches!(
        result,
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Overlap)))
    ));
    assert_eq!(loan.bus_addr(), area.segment().addr);
    assert_ne!(other.bus_addr(), loan.bus_addr());
    s.with_device(|m, _| assert_eq!(m.monitor().calls().len(), 0));
}

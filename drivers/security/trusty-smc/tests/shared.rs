//! Shared services on native and compatibility transports.
mod common;
use common::{bring_up, world, world_with};
use hw::time::ms;
use trusty_smc::{
    Error, Fault, Invalid,
    shared::{Cursor, Role, Shared, State},
    wire,
};
use trusty_smc_model::{Injection, ModelConfig};
#[test]
fn priorities() {
    let s = world();
    let mut t = bring_up(&s);
    let mut cpu = Shared::new(s.alloc(4096, 4096), Role::Scheduler(9));
    s.run(cpu.start(&mut t, &s)).unwrap();
    for i in 0..9 {
        assert_eq!(cpu.requested(&s, i), Ok(0));
        s.with_device(|d, cx| {
            cx.write_u32_le(d.scheduler.unwrap().offset(16 + u64::from(i) * 8), 3);
        });
        assert_eq!(cpu.requested(&s, i), Ok(-20));
        cpu.report(&s, i, 10).unwrap();
        s.with_device(|d, cx| {
            assert_eq!(
                cx.read_u32_le(d.scheduler.unwrap().offset(12 + u64::from(i) * 8)),
                1
            );
        });
    }
    assert_eq!(cpu.requested(&s, 9), Err(Error::Invalid(Invalid::Cpu)));
    s.run(cpu.stop(&mut t, &s)).unwrap();
    t.stop(&s).unwrap();
}
#[test]
fn log_wrap() {
    for api in [3, 4, 5] {
        let s = world_with(ModelConfig {
            api,
            ..ModelConfig::default()
        });
        let mut t = bring_up(&s);
        let mut log = Shared::new(s.alloc(4096, 4096), Role::Log);
        s.run(log.start(&mut t, &s)).unwrap();
        let mut c = Cursor { get: u32::MAX - 1 };
        s.with_device(|d, cx| {
            cx.write_u32_le(d.log.unwrap().offset(4), c.get);
            d.append(cx, b"a line\nnext\n");
        });
        let mut line = [0; 16];
        assert_eq!(log.read_line(&s, &mut c, &mut line), Ok(7));
        assert_eq!(&line[..7], b"a line\n");
        assert_eq!(c.get, 5);
        assert_eq!(log.read_line(&s, &mut c, &mut line[..2]), Ok(2));
        assert_eq!(&line[..2], b"ne");
        assert_eq!(log.read_line(&s, &mut c, &mut line), Ok(3));
        assert_eq!(&line[..3], b"xt\n");
        assert_eq!(log.read_line(&s, &mut c, &mut line), Ok(0));
        s.with_device(|d, cx| {
            cx.write_u32_le(d.log.unwrap().offset(8), 8);
            d.append(cx, b"abcd12345678");
        });
        assert_eq!(
            log.read_line(&s, &mut c, &mut line),
            Err(Error::Device(Fault::Overrun))
        );
        assert_eq!(log.read_line(&s, &mut c, &mut line), Ok(8));
        assert_eq!(&line[..8], b"12345678");
        s.with_device(|d, cx| cx.write_u32_le(d.log.unwrap().offset(8), 4096));
        assert_eq!(
            log.read_line(&s, &mut c, &mut line),
            Err(Error::Device(Fault::Protocol))
        );
        s.run(log.stop(&mut t, &s)).unwrap();
        t.stop(&s).unwrap();
        s.with_device(|d, _| assert!(d.valid && d.log.is_none()));
    }
}
#[test]
fn cancelled_start_stop() {
    let s = world();
    let mut t = bring_up(&s);
    let mut cpu = Shared::new(s.alloc(4096, 4096), Role::Scheduler(8));
    s.with_device(|d, _| d.inject(Injection::Status(wire::CPU_IDLE)));
    assert_eq!(s.run_within(ms(1), cpu.start(&mut t, &s)), None);
    let id = cpu.id().unwrap();
    assert_eq!(cpu.state(), State::Registering);
    s.run(cpu.start(&mut t, &s)).unwrap();
    assert_eq!(cpu.id(), Some(id));
    s.with_device(|d, _| d.inject(Injection::Status(wire::CPU_IDLE)));
    assert_eq!(s.run_within(ms(1), cpu.stop(&mut t, &s)), None);
    assert_eq!(cpu.state(), State::Removing);
    s.with_device(|d, _| d.inject(Injection::Ffa(-6)));
    assert_eq!(
        s.run(cpu.stop(&mut t, &s)),
        Err(Error::Device(Fault::Ffa(-6)))
    );
    assert_eq!(cpu.state(), State::Reclaim);
    s.run(cpu.stop(&mut t, &s)).unwrap();
    assert_eq!(cpu.state(), State::Stopped);
    assert_eq!(cpu.id(), None);
    s.with_device(|d, _| assert!(d.valid && d.grants.is_empty()));
    t.stop(&s).unwrap();
}
#[test]
fn rejected_start() {
    let s = world();
    let mut t = bring_up(&s);
    let mut cpu = Shared::new(s.alloc(4096, 4096), Role::Scheduler(8));
    s.with_device(|d, _| d.inject(Injection::Status(-8)));
    assert_eq!(
        s.run(cpu.start(&mut t, &s)),
        Err(Error::Device(Fault::Service(-8)))
    );
    assert_eq!(cpu.state(), State::Reclaim);
    s.run(cpu.stop(&mut t, &s)).unwrap();
    t.stop(&s).unwrap();
}

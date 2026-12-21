//! Share, register, use and reclaim the secure log.
use sim::{DMA_BASE, Sim};
use trusty::Trusty;
use trusty_smc::{
    Config, Controller,
    shared::{Cursor, Role, Shared},
};
use trusty_smc_model::{Conduit, Model};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut t = Controller::<_, _, 4>::new(
        Conduit::new(&s, s.mmio()),
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        Config::LINUX,
    );
    t.start(&s).unwrap();
    let mut log = Shared::new(s.alloc(4096, 4096), Role::Log);
    s.run(log.start(&mut t, &s)).unwrap();
    s.with_device(|d, cx| d.append(cx, b"ready\n"));
    let mut line = [0; 32];
    let n = log
        .read_line(&s, &mut Cursor::default(), &mut line)
        .unwrap();
    assert_eq!(&line[..n], b"ready\n");
    println!(
        "Trusty API {} registered object {:#x} and read {n} bytes",
        t.api(),
        log.id().unwrap().0
    );
    s.run(log.stop(&mut t, &s)).unwrap();
    t.stop(&s).unwrap();
    s.with_device(|d, _| assert!(d.valid && d.grants.is_empty() && d.mailbox().is_none()));
}

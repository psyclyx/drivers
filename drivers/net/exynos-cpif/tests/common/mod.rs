#![allow(dead_code, unused_imports)]
use cpif::{Command, Interrupt, Mode};
use exynos_cpif::{Config, Event, Lane, Notice, Source, State, boot::Image};
pub(crate) use exynos_cpif_model::fixture::{
    BASE, BYTES, Engine, MSI, World, config, standard, world,
};
use hw::time::ms;

pub(crate) const SPI: spi::Client = spi::Client {
    cs: 0,
    mode: spi::Mode::Mode0,
    max_hz: 10_000_000,
};
pub(crate) fn bell(s: &World, c: &mut Engine) -> Notice {
    let notice = c.publish(s).unwrap().unwrap();
    assert_eq!(
        notice.message(),
        s.with_device(|m, cx| m.bell(cx, notice.signal())).unwrap()
    );
    c.notified(s, notice).unwrap();
    notice
}
pub(crate) fn image(s: &World, c: &mut Engine, image: Image, bytes: &[u8]) {
    c.begin_image(image, bytes.len() as u32).unwrap();
    c.append_image(bytes).unwrap();
    c.offer(s).unwrap();
    let notice = c.publish(s).unwrap().unwrap();
    assert!(notice.image());
    s.with_device(|m, cx| m.boot(cx, image)).unwrap();
    c.notified(s, notice).unwrap();
}
pub(crate) fn command(s: &World, cmd: Command) {
    s.with_device(|m, cx| m.send(cx, Interrupt::Command(cmd)))
        .unwrap();
}
pub(crate) fn irq(s: &World, c: &mut Engine, source: Source) -> exynos_cpif::Result<Event> {
    let irq = c.take_irq(s, source)?;
    s.with_device(|m, _| m.ack(source));
    c.on_irq(s, irq)
}
pub(crate) fn msg(s: &World, c: &mut Engine) -> Event {
    irq(s, c, Source::Message).unwrap()
}
pub(crate) fn handshake(s: &World, c: &mut Engine) {
    command(s, Command::InitStart);
    assert_eq!(msg(s, c), Event::Init);
    c.ack_init(s).unwrap();
    assert_eq!(
        bell(s, c).message(),
        Some(Interrupt::Command(Command::InitDone))
    );
    assert_eq!(msg(s, c), Event::Phone(c.config().caps));
    c.activate(s).unwrap();
    c.announce(s).unwrap();
    assert_eq!(
        bell(s, c).message(),
        Some(Interrupt::Command(Command::InitEnd))
    );
    s.run(c.wait_online(s)).unwrap();
    assert_eq!(c.state(), State::Online);
}
pub(crate) fn up_with(cfg: &Config) -> (World, Engine) {
    let (s, mut c) = world(*cfg, ms(0));
    c.prepare(&s, Mode::Boot, 0).unwrap();
    c.start(&s).unwrap();
    handshake(&s, &mut c);
    (s, c)
}
pub(crate) fn up() -> (World, Engine) {
    up_with(&config())
}
pub(crate) fn collect(s: &World, lane: Lane, mode: Mode) -> usize {
    s.with_device(|m, cx| m.collect(cx, lane, mode)).unwrap()
}
pub(crate) fn deliver(s: &World, lane: Lane, ch: u8, body: &[u8]) {
    s.with_device(|m, cx| m.deliver(cx, lane, ch, body, 0))
        .unwrap();
}

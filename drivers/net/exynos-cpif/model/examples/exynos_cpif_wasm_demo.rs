//! Exercise a complete shared-memory handshake and a wrapped message.
use cpif::{Command, Interrupt, Mode};
use exynos_cpif::{Event, Lane, Source, boot::Image};
use exynos_cpif_model::fixture::{Engine, World, standard};

fn message(s: &World, c: &mut Engine) -> Event {
    let irq = c.take_irq(s, Source::Message).unwrap();
    s.with_device(|m, _| m.ack(Source::Message));
    c.on_irq(s, irq).unwrap()
}
fn bell(s: &World, c: &mut Engine) {
    let n = c.publish(s).unwrap().unwrap();
    let word = s.with_device(|m, cx| m.bell(cx, n.signal())).unwrap();
    assert_eq!(n.message(), word);
    c.notified(s, n).unwrap();
}
fn main() {
    let (s, mut c) = standard();
    c.prepare(&s, Mode::Boot, 1).unwrap();
    let input = b"model-only image";
    c.begin_image(Image::Single, input.len() as u32).unwrap();
    c.append_image(input).unwrap();
    c.offer(&s).unwrap();
    let image = c.publish(&s).unwrap().unwrap();
    s.with_device(|m, cx| m.boot(cx, Image::Single)).unwrap();
    c.notified(&s, image).unwrap();
    let progress = s.run(c.finish_image(&s)).unwrap();
    c.start(&s).unwrap();
    s.with_device(|m, cx| m.send(cx, Interrupt::Command(Command::InitStart)))
        .unwrap();
    assert_eq!(message(&s, &mut c), Event::Init);
    c.ack_init(&s).unwrap();
    bell(&s, &mut c);
    assert!(matches!(message(&s, &mut c), Event::Phone(_)));
    c.activate(&s).unwrap();
    c.announce(&s).unwrap();
    bell(&s, &mut c);
    s.run(c.wait_online(&s)).unwrap();
    for n in 0..3 {
        assert!(c.send(&s, 245, &[n; 1920]).unwrap());
        bell(&s, &mut c);
        s.with_device(|m, cx| {
            assert_eq!(m.collect(cx, Lane::Formatted, Mode::Ipc), Ok(1));
            assert_eq!(m.packets.last().unwrap().body, [n; 1920]);
        });
    }
    s.with_device(|m, cx| m.deliver(cx, Lane::Raw, 240, b"ok", 0))
        .unwrap();
    let mut dst = [0; 4];
    let h = c.receive_frame(&s, Lane::Raw, &mut dst).unwrap().unwrap();
    assert_eq!(&dst[..h.payload_len()], b"ok");
    println!(
        "ROM {:#x}, {:?}, three sends, reply on channel {}",
        progress.stage,
        c.state(),
        h.channel()
    );
    c.stop(&s);
}

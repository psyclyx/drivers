//! Removal at every link operation, alone and over GLINK.
mod common;
use common::{FAST, world};
use hw::time::ms;
use qcom_glink_model::fixture as glink;
use qcom_qrtr_model::fixture::{kind, sweep};
use qcom_spcom::{Channel, Error, Result, wire::CHANNELS};
use qcom_spcom_model::{Model, answer, frame};
fn direct(k: usize) -> (usize, Result<()>) {
    let (s, mut c) = world();
    let mut app = Model::default();
    app.vanish_at(k);
    let r = s
        .run_within(ms(5), async {
            let mut reply = [0; 8];
            c.request(&mut app, &s, b"one", &[], &mut reply, ms(1))
                .await?;
            c.request(&mut app, &s, b"two", &[], &mut reply, ms(1))
                .await?;
            c.close(&s);
            c.open(&s)?;
            app.post(frame(5, b"req"));
            c.next(&mut app, &s, &mut reply)?;
            c.respond(&mut app, &s, b"ok", &[]).await?;
            c.close(&s);
            Ok(())
        })
        .expect("channel hung");
    (app.accesses, r)
}
#[test]
fn removal() {
    let (n, r) = direct(usize::MAX);
    r.unwrap();
    println!("{n} operations");
    assert!(n >= 6);
    for k in 1..=n {
        assert_eq!(direct(k).1, Err(Error::Gone), "operation {k}");
    }
}
#[test]
fn glink_removal() {
    let n = sweep(&async |s, plan| {
        s.with_device(|link, _| {
            link.peer.respond_with(|_, raw| answer(raw));
        });
        glink::exercise(s, plan, CHANNELS[0].as_bytes(), async |p| {
            let mut c = Channel::new(FAST);
            c.open(s).map_err(kind)?;
            let mut reply = [0; 8];
            for body in [b"one", b"two"] {
                c.request(p, s, body, &[], &mut reply, ms(5))
                    .await
                    .map_err(kind)?;
            }
            c.close(s);
            Ok(())
        })
        .await
    });
    println!("GLINK {n}");
    assert!(n > 20);
}

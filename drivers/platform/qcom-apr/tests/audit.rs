//! Production Q6 audio over a shared APR endpoint and actual GLINK,
//! SMEM and IPCC removal sweeps using the common fence and DMA audit.
mod common;
use common::{AUDIO_PORT as A, VOICE_PORT as V, audio, host, original, response, voice, world};
use hw::{Kind, time::ms};
use ipc::Packet;
use qcom_apr::{AUDIO, Controller, Endpoint, Remote, Slot, State, Step, VOICE};
use qcom_apr_model::{Model, reply};
use qcom_glink_model::fixture::{self, kind, sweep};
use sim::{DMA_BASE, Sim};

fn direct(fault: Option<usize>) -> (usize, Result<(), Kind>) {
    let mut p = Model::default();
    if let Some(i) = fault {
        p.vanish_at(i);
    }
    let s = host();
    let result = world(|c| {
        let result = s
            .run_within(ms(50), async {
                c.start(&s).map_err(kind)?;
                let mut out = [0; 96];
                for (i, h) in [(V, voice(1)), (A, audio(2)), (V, voice(3)), (A, audio(4))] {
                    let sent = c
                        .port(&s, &mut p, i)
                        .map_err(kind)?
                        .try_send(&original(h))
                        .map_err(kind)?;
                    assert!(sent);
                }
                for (i, h) in [(A, audio(2)), (V, voice(1)), (V, voice(3)), (A, audio(4))] {
                    let mut n = c
                        .port(&s, &mut p, i)
                        .map_err(kind)?
                        .try_recv(&mut out)
                        .map_err(kind)?;
                    if n.is_none() {
                        n = c
                            .port(&s, &mut p, i)
                            .map_err(kind)?
                            .try_recv(&mut out)
                            .map_err(kind)?;
                    }
                    assert_eq!(out[..n.unwrap()], response(h));
                }
                c.stop(&s).map_err(kind)
            })
            .unwrap();
        if result.is_err() {
            assert_eq!(c.state(), State::Failed);
        }
        result
    });
    (p.accesses(), result)
}
#[test]
fn remove_at_each_send_and_receive() {
    let (n, ok) = direct(None);
    ok.unwrap();
    assert_eq!(n, 8);
    for i in 1..=n {
        assert_eq!(direct(Some(i)), (i, Err(Kind::Gone)));
    }
}
fn avcs(fault: Option<usize>) -> (usize, Result<(), Kind>) {
    let mut model = q6audio_model::Model::default();
    if let Some(i) = fault {
        model.vanish_at(i);
    }
    model.push(&response(voice(99)));
    let expected = model.firmware();
    let s = Sim::new(model, DMA_BASE);
    let mut packet = [0; 512];
    let mut events = [None; 4];
    let mut audio =
        q6audio::Controller::new(q6audio::Config::LINUX, &mut packet, &mut events).unwrap();
    let mut queued = [0; 64];
    let mut slots = [Slot::new(&mut queued)];
    let mut endpoints = [
        Endpoint::new(&AUDIO, &mut []),
        Endpoint::new(&VOICE, &mut slots),
    ];
    let mut scratch = [0; 512];
    let mut c = Controller::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    let mut p = q6audio_model::Port(&s);
    let result = s
        .run_within(ms(500), async {
            c.start(&s).map_err(kind)?;
            let mut port = c.port(&s, &mut p, A).map_err(kind)?;
            let firmware = audio.bind(&mut port).start(&s).await.map_err(kind)?;
            assert_eq!(firmware, expected);
            let mut out = [0; 64];
            let n = c.receive(V, &mut out).map_err(kind)?.unwrap();
            assert_eq!(out[..n], response(voice(99)));
            audio.stop(&s).map_err(kind)?;
            c.stop(&s).map_err(kind)
        })
        .unwrap();
    (s.with_device(|m, _| m.accesses), result)
}
#[test]
fn real_q6audio_discovery_preserves_a_voice_reply() {
    let (n, ok) = avcs(None);
    ok.unwrap();
    println!("Shared Q6 discovery {n}");
    for i in 1..=n {
        assert_eq!(avcs(Some(i)), (i, Err(Kind::Gone)));
    }
}
#[test]
fn service_ports_over_glink() {
    let n = sweep(&async |s, plan| {
        fixture::exercise(s, plan, apr::AUDIO_CHANNEL, async |link| {
            s.with_device(|m, _| m.peer.respond_with(|_, bytes| reply(bytes, 0)));
            let mut qa = [0; 48];
            let mut qv = [0; 48];
            let mut va = [Slot::new(&mut qa)];
            let mut vv = [Slot::new(&mut qv)];
            let mut endpoints = [
                Endpoint::new(&AUDIO, &mut va),
                Endpoint::new(&VOICE, &mut vv),
            ];
            let mut scratch = [0; 96];
            let mut c =
                Controller::new(Remote::Audio, &mut endpoints, &mut scratch).map_err(kind)?;
            c.start(s).map_err(kind)?;
            let bound = hw::Bound::new(ms(20), ms(1));
            for (index, h) in [(V, voice(1)), (A, audio(2))] {
                let sent = c
                    .port(s, link, index)
                    .map_err(kind)?
                    .try_send(&original(h))
                    .map_err(kind)?;
                assert!(sent);
                let step = c.wait(s, link, bound).await.map_err(kind)?;
                assert_eq!(step, Step::Queued(index));
            }
            let mut out = [0; 64];
            for (index, h) in [(A, audio(2)), (V, voice(1))] {
                let n = c.receive(index, &mut out).map_err(kind)?.unwrap();
                assert_eq!(out[..n], response(h));
            }
            c.stop(s).map_err(kind)
        })
        .await
    });
    println!("APR GLINK {n}");
    assert!(n > 40);
}

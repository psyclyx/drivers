//! One ADSP reset retires every service sharing the APR edge.
mod common;
use common::{APP, GRAPH, VOIP, cfg, sink};
use hw::Kind;
use q6::{
    Service,
    avcs::Query,
    voice::{Command, Service as Voice},
};
use q6audio::Mapping;
use q6voice::{Controller, Options, Role, State, Window};
use qcom_apr::{AUDIO, Controller as Router, Endpoint, Remote};
use qcom_glink_model::fixture::{self, kind};

#[test]
fn withdrawn_dsp_keeps_inflight_voice_and_audio_pinned_until_reset() {
    let accesses = fixture::sweep(&async |s, plan| {
        let routes = qcom_apr::voice(APP);
        let mut endpoints = [
            Endpoint::new(&AUDIO, &mut []),
            Endpoint::new(&routes, &mut []),
        ];
        let mut wire = [0; 1024];
        let mut router = Router::new(Remote::Audio, &mut endpoints, &mut wire).map_err(kind)?;
        let mut voice_buf = [0; 768];
        let mut table = s.alloc(128, 128);
        let mut windows = [Window::new(s.alloc(8192, 4096), Role::Exchange).map_err(kind)?];
        let mut voice = Controller::new(
            APP,
            VOIP,
            cfg(),
            &mut voice_buf,
            Some(&mut table),
            &mut windows,
        )
        .map_err(kind)?;
        let mut audio_buf = [0; 512];
        let mut events = [None; 4];
        let mut audio =
            q6audio::Controller::new(q6audio::Config::LINUX, &mut audio_buf, &mut events)
                .map_err(kind)?;
        let mut memory = Mapping::new(s.alloc(4096, 4096), Service::Asm).map_err(kind)?;
        let mut previous = None;
        fixture::restart(s, plan, apr::AUDIO_CHANNEL, async |fresh, link| {
            if let Some((ticket, command, _, _)) = previous {
                assert!(fresh);
                // The replacement transport has identical APR addresses. No
                // client receives an out-of-band reset callback first.
                assert!(matches!(
                    router.port(s, link, 0),
                    Err(qcom_apr::Error::Gone)
                ));
                router.start(s).map_err(kind)?;
                let mut p = router.port(s, link, 0).map_err(kind)?;
                assert!(matches!(
                    audio.bind(&mut p).try_finish(s, ticket),
                    Err(q6audio::Error::Gone)
                ));
                let mut p = router.port(s, link, 1).map_err(kind)?;
                assert!(matches!(
                    voice.bind(&mut p, sink).step(s),
                    Err(q6voice::Error::Gone)
                ));
                assert_eq!(voice.state(), State::Failed);
                assert_eq!(voice.pending(), Some(command));
                assert!(voice.session().shared && voice.local(0).is_err());
                assert_eq!(audio.interrupted(), Some(ticket));
                assert_eq!(audio.pending(), None);
                assert_eq!(audio.owned(), 1);
                assert!(memory.local().is_err());
                assert!(memory.recover(s, &audio).is_err());
                voice.after_reset(s);
                audio.after_reset(s).map_err(kind)?;
                memory.recover(s, &audio).map_err(kind)?;
                assert_eq!(audio.interrupted(), None);
                assert!(memory.local().is_ok());
                assert!(voice.local(0).is_ok());
                assert_eq!(voice.pending(), None);
                assert!(!voice.session().shared);
            }
            let mut voc = q6voice_model::Model::default();
            let mut avs = q6audio_model::Model::default();
            s.with_device(|m, _| {
                m.peer.respond_with_bus(move |cx, _, packet| {
                    let service = apr::Packet::parse(packet)
                        .unwrap()
                        .header
                        .destination
                        .service;
                    if Voice::parse(service).is_ok() {
                        voc.exchange(cx, packet)
                    } else {
                        avs.exchange(cx, packet)
                    }
                });
            });
            if !fresh {
                router.start(s).map_err(kind)?;
            }
            let sound = {
                let mut p = router.port(s, link, 0).map_err(kind)?;
                let mut c = audio.bind(&mut p);
                let fw = c.start(s).await.map_err(kind)?;
                assert_eq!(fw.cvp, cfg().cvp_api);
                if let Some((old, _, _, _)) = previous {
                    assert_ne!(old.generation, c.generation());
                    assert_eq!(
                        c.try_finish(s, old),
                        Err(q6audio::Error::Invalid(q6audio::Invalid::Ticket))
                    );
                }
                memory.map(s, &mut c).await.map_err(kind)?
            };
            let mut p = router.port(s, link, 1).map_err(kind)?;
            let mut c = voice.bind(&mut p, sink);
            c.start(s).await.map_err(kind)?;
            c.open(s).await.map_err(kind)?;
            let shared = c.map(s, 0).await.map_err(kind)?;
            c.shared(s, 0).await.map_err(kind)?;
            c.graph(s, GRAPH).await.map_err(kind)?;
            c.run(s, Options::LINUX).await.map_err(kind)?;
            let change = Command::Dtmf(true);
            if let Some((_, _, old_sound, old_shared)) = previous {
                // A fresh remote may allocate the exact same handle values.
                assert_eq!((sound, shared), (old_sound, old_shared));
                c.execute(s, change).await.map_err(kind)?;
                c.stop(s).await.map_err(kind)?;
                let mut p = router.port(s, link, 0).map_err(kind)?;
                let mut a = audio.bind(&mut p);
                a.command(s, &Query::State).await.map_err(kind)?;
                memory.unmap(s, &mut a).await.map_err(kind)?;
                audio.stop(s).map_err(kind)?;
                return router.stop(s).map_err(kind);
            }
            if !c.try_submit(s, change).map_err(kind)? {
                return Err(Kind::Device);
            }
            let cmd = voice.pending().unwrap();
            let mut p = router.port(s, link, 0).map_err(kind)?;
            let ticket = audio
                .bind(&mut p)
                .try_submit(s, &Query::State)
                .map_err(kind)?
                .ok_or(Kind::Device)?;
            previous = Some((ticket, cmd, sound, shared));
            Ok(())
        })
        .await
    });
    println!("CVD + AVS GLINK restart {accesses}");
    assert!(accesses > 120);
}

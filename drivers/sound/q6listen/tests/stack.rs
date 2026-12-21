//! AVCS service discovery and AFE microphone DMA share APR with LSM.
mod common;
use common::{BLOCK, LAB, OPEN, Pool, S, SOUND, cfg, host, model, sink};
use hw::{Kind, time::ms};
use ipc::Packet;
use q6::{Layout, afe, avcs, lsm::Media};
use q6listen::{Command, Input, Lab, Step};
use qcom_apr::{AUDIO, Controller as Router, Endpoint, Remote, Route, Slot};
use sim::{DMA_BASE, Sim};
struct Link<'a> {
    audio: q6audio_model::Port<'a>,
    listen: q6listen_model::Port<'a>,
}
impl Packet for Link<'_> {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        let p = apr::Packet::parse(bytes).map_err(|_| Kind::Invalid)?;
        if p.header.destination.service == apr::service::LSM {
            self.listen.try_send(bytes)
        } else {
            self.audio.try_send(bytes)
        }
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        if let Some(n) = self.listen.try_recv(dst)? {
            Ok(Some(n))
        } else {
            self.audio.try_recv(dst)
        }
    }
}
#[test]
fn keyword_survives_an_interleaved_avcs_query() {
    let s = host();
    let dsp = Sim::new(q6audio_model::Model::default(), DMA_BASE);
    let mut link = Link {
        audio: q6audio_model::Port(&dsp),
        listen: q6listen_model::Port(&s),
    };
    let mut message = [0; 128];
    let mut queued = [Slot::new(&mut message)];
    let listen = [Route::service(apr::service::LSM)];
    let mut endpoints = [
        Endpoint::new(&AUDIO, &mut []),
        Endpoint::new(&listen, &mut queued),
    ];
    let mut scratch = [0; 512];
    let mut router = Router::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    let mut audio_packet = [0; 512];
    let mut events = [None; 4];
    let mut audio =
        q6audio::Controller::new(q6audio::Config::LINUX, &mut audio_packet, &mut events).unwrap();
    let port = afe::Port::new(0xb031).unwrap();
    let mut mic = q6audio::FrontEnd::new(port);
    let mut pool = Pool::new(&s);
    s.run_within(ms(100), async {
        router.start(&s).unwrap();
        let api = audio
            .bind(&mut router.port(&s, &mut link, 0).unwrap())
            .start(&s)
            .await
            .unwrap();
        assert_eq!(api.lsm, 3);
        let mut policy = cfg();
        policy.api = api.lsm;
        policy.layout = Layout::Legacy;
        let mut ctl = pool.start(&s, policy);
        {
            let mut bus = router.port(&s, &mut link, 0).unwrap();
            let mut client = audio.bind(&mut bus);
            let config = afe::Config::linux(
                port,
                policy.layout,
                afe::Media {
                    rate: 16_000,
                    bits: 16,
                    channels: 1,
                    data: afe::Data::Pcm,
                },
                afe::Interface::CodecDma(1),
            );
            mic.configure(&s, &mut client, config).await.unwrap();
            mic.start(&s, &mut client).await.unwrap();
        }
        {
            let mut bus = router.port(&s, &mut link, 1).unwrap();
            let mut client = ctl.bind(&mut bus, sink);
            client.execute(&s, S, OPEN).await.unwrap();
            let input = Input {
                media: Some(Media::standard(16_000, 16, 1).unwrap()),
                variable: true,
                ..Input::port(port.id())
            };
            client.connect(&s, S, input).await.unwrap();
            let mut graph = model(0, 3);
            if let q6listen::Model::Graph {
                register,
                deregister,
                ..
            } = &mut graph
            {
                register.instance = 0;
                deregister.instance = 0;
            }
            client.load(&s, S, SOUND, graph, &[1; 218]).await.unwrap();
            client.lookahead(&s, S, Lab::LINUX).await.unwrap();
            client.execute(&s, S, Command::Map(LAB)).await.unwrap();
            client.execute(&s, S, Command::Start).await.unwrap();
        }
        assert!(dsp.with_device(|m, _| m.running.contains(&port.id())));
        s.with_device(|m, _| m.detect(S, 42, &[66]));
        audio
            .bind(&mut router.port(&s, &mut link, 0).unwrap())
            .command(&s, &avcs::Query::State)
            .await
            .unwrap();
        {
            let mut bus = router.port(&s, &mut link, 1).unwrap();
            let mut client = ctl.bind(&mut bus, sink);
            assert_eq!(client.step(&s), Ok(Step::Event));
            let ticket = client.try_read(&s, S, BLOCK).unwrap().unwrap();
            client.wait_read(&s, ticket).await.unwrap();
            let mut buffer = [0; 640];
            client.controller().copy(ticket, &mut buffer).unwrap();
            assert_eq!(buffer, [0x33; 640]);
            client.shutdown(&s, S).await.unwrap();
        }
        ctl.stop(&s).unwrap();
        mic.stop(
            &s,
            &mut audio.bind(&mut router.port(&s, &mut link, 0).unwrap()),
        )
        .await
        .unwrap();
        audio.stop(&s).unwrap();
        router.stop(&s).unwrap();
        assert!(s.with_device(|m, _| m.session(S).clean()));
    })
    .unwrap();
}

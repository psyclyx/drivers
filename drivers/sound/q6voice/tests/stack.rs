//! CVD shares a single APR link with the real AFE and AVCS clients.
//! QMI call setup and teardown stay separate from DSP routing.
mod common;
use common::{APP, GRAPH, cfg, sink};
use hw::{Kind, time::ms};
use ipc::Packet;
use q6::{
    Layout, afe,
    voice::{Command, Control, Service, opcode},
};
use q6voice::{Controller, Options, Step};
use qcom_apr::{AUDIO, Controller as Router, Endpoint, Remote, Slot};
use qcom_modem::accepted;
use qmi::voice as radio;
use sim::{Ctx, DMA_BASE, FlatRegs, Sim};
#[derive(Default)]
struct Link {
    audio: q6audio_model::Model,
    voice: q6voice_model::Model,
    context: Ctx,
}
impl Packet for Link {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        let req = apr::Packet::parse(data).map_err(|_| Kind::Invalid)?;
        if Service::parse(req.header.destination.service).is_ok() {
            self.voice.send(&mut self.context, data)
        } else {
            self.audio.send(&mut self.context, data)
        }
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        if let Some(n) = self.voice.receive(dst)? {
            Ok(Some(n))
        } else {
            self.audio.receive(dst)
        }
    }
}
#[test]
fn incoming_modem_call_with_live_codec_dma_and_an_interleaved_voice_event() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut link = Link::default();
    let mut network = qcom_modem_model::Model::<qcom_modem_model::Calls>::default();
    let mut calls = qcom_modem::Controller::new(
        qcom_modem::Calls::default(),
        [0; 128],
        [0; 512],
        qcom_modem::Timeouts::LINUX,
    )
    .unwrap();
    let mut queued = [0; 128];
    let mut backlog = [Slot::new(&mut queued)];
    let routes = qcom_apr::voice(APP);
    let mut endpoints = [
        Endpoint::new(&AUDIO, &mut []),
        Endpoint::new(&routes, &mut backlog),
    ];
    let mut scratch = [0; 512];
    let mut router = Router::new(Remote::Audio, &mut endpoints, &mut scratch).unwrap();
    let mut audio_packet = [0; 512];
    let mut events = [None; 4];
    let mut audio =
        q6audio::Controller::new(q6audio::Config::LINUX, &mut audio_packet, &mut events).unwrap();
    let mut ports = [GRAPH.device.rx, GRAPH.device.tx]
        .map(|id| q6audio::FrontEnd::new(afe::Port::new(id).unwrap()));
    s.run_within(ms(500), async {
        let indications = radio::Indications {
            calls: Some(true),
            ..Default::default()
        };
        accepted(
            calls
                .execute(&mut network, &s, radio::Register, indications, &mut |_| {})
                .await
                .unwrap(),
        )
        .unwrap();
        let id = network.incoming(radio::extended::VOIP).unwrap();
        calls.step(&mut network, &s, &mut |_| {}).unwrap();
        network.order = qcom_modem_model::Order::Early;
        accepted(
            calls
                .execute(
                    &mut network,
                    &s,
                    radio::Answer,
                    radio::Id { id },
                    &mut |_| {},
                )
                .await
                .unwrap(),
        )
        .unwrap();
        assert_eq!(calls.device().call(id).unwrap().state, radio::state::ACTIVE);
        router.start(&s).unwrap();
        let api = audio
            .bind(&mut router.port(&s, &mut link, 0).unwrap())
            .start(&s)
            .await
            .unwrap();
        let mut data = [0; 512];
        let mut config = cfg();
        config.cvp_api = api.cvp;
        let mut voice = Controller::control_only(APP, Control::VOLTE, config, &mut data).unwrap();
        {
            let mut transport = router.port(&s, &mut link, 1).unwrap();
            let mut client = voice.bind(&mut transport, sink);
            client.start(&s).await.unwrap();
            client.open(&s).await.unwrap();
        }
        link.voice.event(APP, Service::Stream, opcode::READY, &[]);
        {
            let mut transport = router.port(&s, &mut link, 0).unwrap();
            let mut client = audio.bind(&mut transport);
            for dev in &mut ports {
                let config = afe::Config::linux(
                    dev.port(),
                    Layout::Legacy,
                    afe::Media {
                        rate: GRAPH.tx.rate,
                        bits: 16,
                        channels: 1,
                        data: afe::Data::Pcm,
                    },
                    afe::Interface::CodecDma(1),
                );
                dev.configure(&s, &mut client, config).await.unwrap();
                dev.start(&s, &mut client).await.unwrap();
            }
        }
        assert!(
            ports
                .iter()
                .all(|dev| link.audio.running.contains(&dev.port().id()))
        );
        {
            let mut transport = router.port(&s, &mut link, 1).unwrap();
            let mut client = voice.bind(&mut transport, sink);
            assert_eq!(client.step(&s), Ok(Step::Event));
            assert_eq!(client.controller().ready(), Some(true));
            client.graph(&s, GRAPH).await.unwrap();
            client.run(&s, Options::LINUX).await.unwrap();
        }
        assert!(link.voice.session(APP).running());
        accepted(
            calls
                .execute(&mut network, &s, radio::End, radio::Id { id }, &mut |_| {})
                .await
                .unwrap(),
        )
        .unwrap();
        calls.step(&mut network, &s, &mut |_| {}).unwrap();
        assert_eq!(calls.device().ended().unwrap().id, id);
        voice
            .bind(&mut router.port(&s, &mut link, 1).unwrap(), sink)
            .stop(&s)
            .await
            .unwrap();
        {
            let mut transport = router.port(&s, &mut link, 0).unwrap();
            let mut client = audio.bind(&mut transport);
            for dev in &mut ports {
                dev.stop(&s, &mut client).await.unwrap();
            }
        }
        assert!(link.voice.session(APP).clean());
        assert_eq!(link.audio.running.len(), 0);
        audio.stop(&s).unwrap();
        router.stop(&s).unwrap();
        calls.stop(&s).unwrap();
    })
    .unwrap();
}
#[test]
fn host_ports_maintain_independent_session_state() {
    let s = common::host();
    let mut link = q6voice_model::Port(&s);
    let first = qcom_apr::voice(1);
    let second = qcom_apr::voice(2);
    let mut queue = [0; 128];
    let mut slots = [Slot::new(&mut queue)];
    let mut endpoints = [
        Endpoint::new(&first, &mut slots),
        Endpoint::new(&second, &mut []),
    ];
    let mut rx = [0; 512];
    let mut router = Router::new(Remote::Audio, &mut endpoints, &mut rx).unwrap();
    let mut a = [0; 256];
    let mut b = [0; 256];
    let mut one = Controller::control_only(1, Control::MODEM, cfg(), &mut a).unwrap();
    let mut two = Controller::control_only(2, Control::VOLTE, cfg(), &mut b).unwrap();
    s.run(async {
        router.start(&s).unwrap();
        for (index, session) in [&mut one, &mut two].into_iter().enumerate() {
            let mut endpoint = router.port(&s, &mut link, index).unwrap();
            let mut client = session.bind(&mut endpoint, sink);
            client.start(&s).await.unwrap();
            client.open(&s).await.unwrap();
        }
        {
            let mut ep = router.port(&s, &mut link, 0).unwrap();
            assert!(
                one.bind(&mut ep, sink)
                    .try_submit(&s, Command::Dtmf(true))
                    .unwrap()
            );
        }
        {
            let mut ep = router.port(&s, &mut link, 1).unwrap();
            two.bind(&mut ep, sink)
                .execute(&s, Command::Hd(true))
                .await
                .unwrap();
        }
        one.bind(&mut router.port(&s, &mut link, 0).unwrap(), sink)
            .finish(&s)
            .await
            .unwrap();
        assert!(one.session().dtmf && !one.session().hd && two.session().hd && !two.session().dtmf);
        for (index, session) in [&mut one, &mut two].into_iter().enumerate() {
            session
                .bind(&mut router.port(&s, &mut link, index).unwrap(), sink)
                .stop(&s)
                .await
                .unwrap();
        }
        router.stop(&s).unwrap();
    });
}

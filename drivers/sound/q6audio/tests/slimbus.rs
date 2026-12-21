//! AFE and ADM SlimBus routes plus global codec profiles.
mod common;
use common::{Memory, config, fmt, sim};
use hw::time::ms;
use q6::{
    Direction, Layout, adm,
    afe::{
        self,
        slimbus::{self, Detection, Field, Page, Profile, Slave, SlavePort},
    },
    asm::Performance,
};
use q6audio::{DeviceState, Error, Fault, FrontEnd, Processor};
use q6audio_model::Port;
const FIELD: Field = Field {
    address: 7,
    kind: 4,
    bits: 8,
    mask: 3,
    scale: 1,
};
const SLAVE: Slave = Slave {
    enumeration: [3, 4, 5, 6, 7, 8],
    rx: 12,
    tx: 2,
};
const ROUTE: SlavePort<'static> = SlavePort {
    device: 1,
    pgd: 5,
    interface: 7,
    bits: 16,
    data: afe::Data::Pcm,
    ports: &[7],
};
#[test]
fn playback_and_capture() {
    let s = sim();
    let mut memory = Memory::default();
    let mut c = memory.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    s.run_within(ms(100), async {
        for (dir, channels, rate) in [
            (Direction::Playback, &[190][..], 8000),
            (Direction::Capture, &[191], 16000),
            (Direction::Capture, &[192, 193], 48000),
            (Direction::Playback, &[194], 44100),
        ] {
            let p = slimbus::port(3, dir).unwrap();
            let mut fe = FrontEnd::new(p);
            let mut processor = Processor::new(p);
            let bits = 16;
            let media = afe::Media {
                rate,
                bits,
                channels: channels.len() as u16,
                data: afe::Data::Pcm,
            };
            let cfg = afe::Config::linux(
                p,
                config().layout,
                media,
                afe::Interface::Slimbus(0, channels),
            );
            fe.configure(&s, &mut client, cfg).await.unwrap();
            fe.start(&s, &mut client).await.unwrap();
            let (path, matrix) = match dir {
                Direction::Playback => (adm::Path::Playback, adm::Matrix::Rx),
                Direction::Capture => (adm::Path::Capture, adm::Matrix::Tx),
            };
            let mut map = fmt().channels;
            if channels.len() == 1 {
                map = q6::pcm::Channels::standard(1, false).unwrap();
            }
            let open = adm::Open::single(
                adm::Version::V8,
                path,
                Performance::LowLatency,
                0,
                adm::Endpoint {
                    port: p,
                    rate,
                    bits,
                    channels: map,
                },
            );
            let copp = processor.open(&s, &mut client, open).await.unwrap();
            client.route(&s, matrix, 2, &[&processor]).await.unwrap();
            s.with_device(|remote, _| {
                assert!(remote.running.contains(&p.id()));
                let data = &remote.configured[&p.id()];
                assert_eq!(&data[12..12 + channels.len()], channels);
                assert_eq!(&data[20..24], &rate.to_le_bytes());
                assert!(remote.routes.values().any(|v| v == &[copp.id()]));
            });
            client.route(&s, matrix, 2, &[]).await.unwrap();
            processor.close(&s, &mut client).await.unwrap();
            fe.stop(&s, &mut client).await.unwrap();
            assert_eq!(fe.state(), DeviceState::Stopped);
        }
    })
    .unwrap();
    c.stop(&s).unwrap();
}
#[test]
fn codec_batches_and_detection() {
    for layout in [Layout::Legacy, Layout::Instances] {
        let sim = sim();
        let mut memory = Memory::default();
        let mut controller = memory.attach(q6audio::Config { layout, ..config() });
        let mut link = Port(&sim);
        let mut client = controller.bind(&mut link);
        let port = slimbus::port(5, Direction::Capture).unwrap();
        let mut frontend = FrontEnd::new(port);
        let fields = [FIELD; 31];
        let profile = Profile {
            page: Some(Page {
                enable: true,
                processor: 2,
            }),
            fields: &fields,
            slave: SLAVE,
        };
        sim.run_within(ms(100), async {
            client.start(&sim).await.unwrap();
            let enable = afe::Extra::Detection(Detection::Audio, true);
            let failed = frontend.option(&sim, &mut client, enable).await;
            assert!(matches!(failed, Err(Error::Device(Fault::Status(_)))));
            client.slim_codec(&sim, profile, 512).await.unwrap();
            frontend
                .option(&sim, &mut client, afe::Extra::SlimSlave(ROUTE))
                .await
                .unwrap();
            frontend.option(&sim, &mut client, enable).await.unwrap();
            sim.with_device(|m, _| {
                assert_eq!(m.codec_fields.len(), 31);
                assert!(m.codec_initialized);
                assert!(m.detection.contains(&(port.id(), 1)));
            });
            frontend
                .option(
                    &sim,
                    &mut client,
                    afe::Extra::Detection(Detection::Audio, false),
                )
                .await
                .unwrap();
            sim.with_device(|m, _| assert_eq!(m.detection.len(), 0));
        })
        .unwrap();
        controller.stop(&sim).unwrap();
    }
}
#[test]
fn invalid_late_field_never_publishes() {
    let s = sim();
    let mut memory = Memory::default();
    let mut c = memory.start(&s);
    let mut link = Port(&s);
    let mut client = c.bind(&mut link);
    let mut fields = [FIELD; 30];
    fields[29].mask = 0;
    let profile = Profile {
        page: None,
        fields: &fields,
        slave: SLAVE,
    };
    let before = s.with_device(|m, _| m.accesses);
    assert!(s.run(client.slim_codec(&s, profile, 512)).is_err());
    assert!(s.run(client.slim_codec(&s, profile, 17)).is_err());
    s.with_device(|m, _| assert_eq!(m.accesses, before));
}

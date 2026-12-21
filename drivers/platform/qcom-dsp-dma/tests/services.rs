//! Loaned AVS mappings and FastRPC metadata with production clients.
use hw::{DmaBuffer, time::ms};
use iommu::{Access, Prot};
use iommu_model::{Channel, Space};
use qcom_dsp_dma::{Controller, Request, Slot, Window};
use sim::{DMA_BASE, Sim};

#[test]
fn audio_services_get_the_complete_tagged_range() {
    use q6::Service;
    use q6audio::{Config, Controller as Audio, Mapping};
    use q6audio_model::{Model, ModelConfig, Port};
    let h = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let window = Window::audio(0x4000, 8192, 0x2345, 0xff).unwrap();
    let mut d = Space::default();
    let mut channel = Channel::default();
    let mut slots = [Slot::EMPTY];
    let mut dma = Controller::new(&mut slots, &mut d, &mut channel, window).unwrap();
    dma.start(&h).unwrap();
    let ticket = dma
        .reserve(Request::contiguous(0x4000, Prot::RW), h.alloc(8192, 4096))
        .ok()
        .unwrap();
    h.run_within(ms(200), async {
        let installed = dma.map(&h, ticket).await.unwrap();
        assert_eq!(
            dma.domain().translate(0x4000, Access::Read),
            Some(DMA_BASE.0)
        );
        let mut packet = [0; 2048];
        let mut events = [None; 8];
        let mut audio = Audio::new(Config::LINUX, &mut packet, &mut events).unwrap();
        let mut port = Port(&h);
        let mut client = audio.bind(&mut port);
        client.start(&h).await.unwrap();
        for service in [
            Service::Core,
            Service::Afe,
            Service::Adm,
            Service::Asm,
            Service::Lsm,
        ] {
            let buffer = dma.port(ticket).unwrap().tagged().unwrap();
            let mut mapping = Mapping::new(buffer, service).unwrap();
            mapping.map(&h, &mut client).await.unwrap();
            h.with_device(|m, _| {
                assert_eq!(m.maps.len(), 1);
                let (id, ranges) = m.maps.values().next().unwrap();
                assert_eq!(*id, service.id());
                assert_eq!(ranges.as_slice(), [mapping.region()]);
                assert_eq!(ranges[0].address, 0x45_0000_4000);
                assert_eq!(ranges[0].address, installed.tagged.0);
                assert_eq!(ranges[0].bytes, installed.bytes);
            });
            mapping.unmap(&h, &mut client).await.unwrap();
            assert!(mapping.into_buffer().is_ok());
        }
        audio.stop(&h).unwrap();
        dma.unmap(&h, ticket).await.unwrap();
    })
    .unwrap();
    assert_eq!(dma.take(ticket).unwrap().bus_addr(), DMA_BASE);
    dma.stop(&h).unwrap();
}

#[test]
fn fastrpc_uses_the_bank_once_for_metadata_and_payload() {
    use qcom_fastrpc::{
        Access as Permit, Buffers, Config, Controller as Rpc, Domain, Identity, Input, Method,
        Operation, Output, Record, Region, Session, Slot as Job, Space as Address, Span,
    };
    use qcom_fastrpc_model::{Model, ModelConfig, Port};
    let context = Address::Bank(5);
    let peer = Model::new(ModelConfig {
        space: context,
        ..ModelConfig::default()
    });
    let h = Sim::new(peer, DMA_BASE);
    // The firmware model resolves untagged IOVAs on this same bus.
    // Install exact translations at those addresses, validating both views.
    let base = u32::try_from(DMA_BASE.0).unwrap();
    let window = Window::fastrpc(base, 8192, 0x35).unwrap();
    let mut d = Space::default();
    let mut channel = Channel::default();
    let mut slots = [const { Slot::EMPTY }; 2];
    let mut dma = Controller::new(&mut slots, &mut d, &mut channel, window).unwrap();
    dma.start(&h).unwrap();
    let metadata = dma
        .reserve(Request::contiguous(base, Prot::RW), h.alloc(4096, 4096))
        .ok()
        .unwrap();
    let payload = dma
        .reserve(
            Request::contiguous(base + 4096, Prot::RW),
            h.alloc(4096, 4096),
        )
        .ok()
        .unwrap();
    h.run_within(ms(100), async {
        let smq = dma.map(&h, metadata).await.unwrap();
        let shared = dma.map(&h, payload).await.unwrap();
        for m in [smq, shared] {
            assert_eq!(
                dma.domain().translate(m.iova.0, Access::Write),
                Some(m.iova.0)
            );
        }
        let [meta, data] = dma.ports([metadata, payload]).unwrap();
        let mut descriptors = [Record::EMPTY; 8];
        let jobs = &mut [Job::new(0, meta.iova().unwrap(), &mut descriptors)];
        let buffers = &mut [Region::new(0, data.iova().unwrap(), Some(8))];
        let identities = &mut [Session::new(Identity {
            client: 91,
            secondary: false,
            space: context,
            access: Permit {
                attach: true,
                static_process: false,
                dynamic: None,
                heap: false,
            },
        })];
        let mut client = Rpc::new(
            Buffers {
                sessions: identities,
                regions: buffers,
                slots: jobs,
            },
            Config::LINUX,
        )
        .unwrap();
        client.start(&h).unwrap();
        let inputs = [Input::Copy(b"tagged")];
        let outputs = [Output::Shared(Span {
            region: 0,
            offset: 8,
            bytes: 6,
        })];
        let echo = Method::new(41, 4, &inputs, &outputs);
        for op in [
            Operation::Attach(Domain::Root),
            Operation::Invoke(echo),
            Operation::Release,
        ] {
            let t = client.begin(0, 1, op).unwrap();
            client
                .wait(&mut Port(&h), &h, t)
                .await
                .unwrap()
                .result()
                .unwrap();
            if matches!(op, Operation::Invoke(_)) {
                let mut result = [0; 6];
                client.output(t, 0, &mut result).unwrap();
                assert_eq!(&result, b"tagged");
                h.with_device(|m, _| {
                    let job = m.history.last().unwrap();
                    assert_eq!(job.message.payload.address(), smq.tagged.0);
                    assert_eq!(job.records[1].page().unwrap().address(), shared.tagged.0);
                });
            }
            client.retire(t).unwrap();
        }
        client.stop(&h).unwrap();
        dma.unmap(&h, payload).await.unwrap();
        dma.unmap(&h, metadata).await.unwrap();
    })
    .unwrap();
    dma.take(metadata).unwrap();
    dma.take(payload).unwrap();
    dma.stop(&h).unwrap();
}

//! A fragmented service message references a separate DMA region.
use hw::{Barrier, Bound, BusAddr, ByteSource, DmaBuffer, Fence, time::ms};
use probe::Removal;
use qcom_glink_model::{Model, ModelConfig, fixture};
use sim::{DMA_BASE, Sim};
#[test]
fn protocol_responder_uses_host_dma_context() {
    let s = Sim::new(
        Model::new(ModelConfig {
            echo: false,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let plan = Removal::after(u64::MAX);
    s.run(fixture::exercise(&s, &plan, b"service", async |port| {
        let mut buffer = s.alloc(512, 64);
        buffer.write_u32_le(0, 17);
        buffer.sync_for_device(0, 512);
        s.fence(Fence::DmaWrite);
        s.with_device(|m, _| {
            m.peer.respond_with_bus(|cx, id, bytes| {
                assert_eq!(id, 1);
                assert_eq!(bytes.len(), 385);
                let address = BusAddr(bytes.u64_at(0));
                let input = cx.read_u32_le(address);
                cx.write_u32_le(address.offset(4), input + 1);
                Some(bytes[8..].to_vec())
            });
        });
        let mut request = [0x5c; 385];
        request[..8].copy_from_slice(&buffer.bus_addr().0.to_le_bytes());
        let timeout = Bound::new(ms(100), ms(1));
        ipc::send(port, &s, &request, timeout)
            .await
            .map_err(fixture::kind)?;
        let mut answer = [0; 377];
        let size = ipc::recv(port, &s, &mut answer, timeout)
            .await
            .map_err(fixture::kind)?;
        assert_eq!(size, answer.len());
        assert_eq!(answer, [0x5c; 377]);
        s.fence(Fence::DmaRead);
        buffer.sync_for_cpu(0, 512);
        assert_eq!(buffer.read_u32_le(4), 18);
        Ok(())
    }))
    .unwrap();
}
#[test]
fn reset_discards_inflight_replies_and_stale_credit() {
    let n = fixture::sweep(&async |s, plan| {
        // SMEM may follow a separate client allocation.
        let mut data = s.alloc(128, 64);
        data.write_u32_le(0, 53);
        data.sync_for_device(0, 128);
        fixture::restart(s, plan, b"epoch", async |fresh, port| {
            s.with_device(|m, _| {
                assert_eq!(m.peer.received.len(), 0);
                m.peer.respond_many(move |id, data| {
                    assert_eq!(id, 1);
                    assert_eq!(data.len(), 413);
                    let mut a = data.to_vec();
                    a[0] = if fresh { 2 } else { 1 };
                    if fresh { vec![a] } else { vec![a.clone(), a] }
                });
            });
            let timeout = Bound::new(ms(100), ms(1));
            let mut bytes = [3; 413];
            ipc::send(port, s, &bytes, timeout)
                .await
                .map_err(fixture::kind)?;
            if fresh {
                assert_eq!(
                    ipc::recv(port, s, &mut bytes, timeout)
                        .await
                        .map_err(fixture::kind)?,
                    413
                );
                assert_eq!((bytes[0], bytes[412]), (2, 3));
            }
            s.fence(Fence::DmaRead);
            data.sync_for_cpu(0, 128);
            assert_eq!(data.read_u32_le(0), 53);
            Ok(())
        })
        .await
    });
    eprintln!("GLINK restart accesses {n}");
    assert!(n > 60);
}

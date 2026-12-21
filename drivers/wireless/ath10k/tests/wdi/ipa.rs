//! Bind two real external IPA endpoints to the WLAN mappings. The
//! firmware model records index writes to its mapped transfer words.
use super::{HEADER, common::*, ignore, tx_header};
use ath10k::{
    target::FRAME,
    wdi::{CE_DOORBELL, Doorbells, wire},
};
use hw::{BusAddr, Mmio};
use qcom_gsi::{
    Prefetch, QueueState, Slot,
    offload::{Link, Peer},
    regs::{CH_C_CNTXT_2, CH_C_SCRATCH_2, EV_CH_E_CNTXT_2},
};
use qcom_ipa::{
    Buffer, Direction, Endpoint, Pipe, Rx, Tx,
    endpoint::Header,
    external::{External, WDI_AGGREGATION},
};
use qcom_ipa_model::{
    GSI,
    fixture::{self as f, DOWN, UP},
};

fn link(p: Pipe) -> Link {
    Link {
        channel: p.channel,
        event: p.channel,
        prefetch: Prefetch::Smart,
        threshold: 6,
    }
}

fn endpoints() -> [Pipe; 7] {
    let mut pipes = f::pipes();
    let mut rx = Endpoint::new(0, Direction::Transmit(Tx::BASIC));
    rx.header.length = wire::RX_HEADER as u8;
    let mut tx = Endpoint::new(
        0,
        Direction::Receive(Rx {
            aggregation: Some(WDI_AGGREGATION),
            ..Rx::BASIC
        }),
    );
    tx.header = Header {
        length: wire::TX_HEADER as u8,
        packet: Some(0),
        constant: wire::RX_HEADER as u8,
        ..Header::NONE
    };
    pipes[2] = Pipe::ap(UP, pipes[2].channel, rx).filtered();
    pipes[3] = Pipe::ap(DOWN, pipes[3].channel, tx);
    pipes
}

#[test]
fn assign_channels_route_both_doorbells_and_quiesce() {
    let (sim, mut wifi, data) = data_world(SETTINGS);
    let mut b = [0; FRAME];
    let mut offload = prepared(&sim, &data);
    let r = offload.resources();
    let aliases = r.shared(BusAddr(0x1_2000_0000 + CE_DOORBELL as u64));
    let peers = r.peers(aliases, 17).unwrap();
    let pipes = endpoints();
    let a = f::system(&pipes);
    let (mut core, mut gsi) = f::boot(&a, &pipes);
    let mut command_slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&a, &mut core, &mut gsi, &mut command_slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(a.alloc(512, 64))];
    let mut lan = f::start(&a, &mut core, &mut gsi, &mut slots, &mut pool);
    let mut tx = External::new(&core, DOWN, link(pipes[3]), Peer::Wifi(peers.tx)).unwrap();
    let mut rx = External::new(&core, UP, link(pipes[2]), Peer::Wifi(peers.rx)).unwrap();
    a.run(tx.connect(&a, &core, &mut gsi)).unwrap();
    a.run(rx.connect(&a, &core, &mut gsi)).unwrap();
    let base = BusAddr(0x5_0000_0000);
    let bells = Doorbells {
        tx: tx.doorbells(base).unwrap().transfer,
        rx: rx.doorbells(base).unwrap().transfer,
    };
    sim.run(offload.bind(&mut wifi, &sim, &data, bells, &mut b, ignore))
        .unwrap();
    a.run(tx.start(&a, &core, &mut gsi)).unwrap();
    a.run(rx.start(&a, &core, &mut gsi)).unwrap();
    sim.run(offload.enable(&mut wifi, &sim, &mut b, ignore))
        .unwrap();
    let metadata = core.metadata_offset(UP).unwrap() / 4;
    a.with_device(|m, _| {
        for (pipe, peer) in [(pipes[2], peers.rx), (pipes[3], peers.tx)] {
            let id = usize::from(pipe.channel);
            let tr = CH_C_CNTXT_2.at(id, 128);
            let ev = EV_CH_E_CNTXT_2.at(id, 128);
            for (reg, addr) in [(tr, peer.transfers.addr), (ev, peer.events.addr)] {
                assert_eq!(m.gsi.get(reg), addr.0 as u32);
                assert_eq!(m.gsi.get(reg.at(1, 4)), (addr.0 >> 32) as u32);
            }
        }
        let scratch = CH_C_SCRATCH_2.at(pipes[2].channel as usize, 128);
        assert_eq!(m.gsi.get(scratch), u32::from(metadata) << 16 | 17 << 5 | 8);
    });
    let writes = sim.with_device(|m, cx| {
        let template = tx_header(0, HEADER).unwrap();
        let frame = m.wdi_tx(cx, &template, &[1; 35]).unwrap();
        assert_eq!(m.wdi_rx(cx, 0, &frame).unwrap(), frame);
        let offload = m.wdi().unwrap();
        assert_eq!(offload.bells, [bells.tx, bells.rx]);
        offload.writes.clone()
    });
    assert_eq!(writes, [(bells.tx, 0), (bells.rx, 1)]);
    for (addr, value) in writes {
        let offset = GSI + (addr.0 - base.0) as usize;
        a.mmio().write32(offset, value);
        assert_eq!(a.mmio().read32(offset), value);
    }
    sim.run(offload.pause(&mut wifi, &sim, &mut b, ignore))
        .unwrap();
    for endpoint in [&mut rx, &mut tx] {
        a.run(endpoint.stop(&a, &core, &mut gsi)).unwrap();
        a.run(endpoint.release(&a, &mut gsi)).unwrap();
        assert_eq!(endpoint.state(), QueueState::Released);
    }
    wifi.quiesce(&sim).unwrap();
    assert_clean(&sim);
    sim.with_device(|m, _| m.reset());
    wifi.after_reset(&sim);
    offload.after_reset(&sim);
    a.run(core.quiesce(&a)).unwrap();
    a.run(gsi.release(&a, lan.queue_mut())).unwrap();
    while lan.cancelled().unwrap().is_some() {}
    a.run(gsi.release(&a, cmd.queue_mut())).unwrap();
    gsi.shutdown(&a).unwrap();
    core.shutdown(&a).unwrap();
    a.with_device(|m, _| assert_eq!(m.violations, Vec::<&str>::new()));
}

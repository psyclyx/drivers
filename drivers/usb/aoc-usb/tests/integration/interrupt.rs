//! Ambiguous ownership on a real AoC service queue.
use super::{AOC_BASE, IPC, Model, UsbPeer};
use aoc_usb::Direction::{Capture, Playback};
use hw::Fence;
use ipc::Packet;
use probe::{DmaOp, Record};
use sim::Sim;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Restart {
    None,
    Active,
    Mailbox,
    Cancelled,
}
impl Restart {
    pub(super) fn interrupt(self) -> bool {
        matches!(self, Self::Mailbox | Self::Cancelled)
    }
}

/// Verify the late remote consumer sees exactly the published descriptor,
/// even with no mailbox or response. Both loans must remain pinned.
pub(super) fn committed(
    s: &Sim<Model>,
    service: &google_aoc_model::Service,
    peer: &mut UsbPeer,
    from: usize,
) {
    let q = service.down;
    assert!(peer.rings[Playback as usize].is_some() && peer.rings[Capture as usize].is_none());
    let (counter, packet) = s.with_bus(|bus| {
        let mem = &mut bus.region_mut(AOC_BASE)[IPC..];
        let (tx, rx) = q.counts(mem);
        assert_eq!(tx, rx + 1);
        let packet = q.recv(mem).unwrap();
        assert!(q.recv(mem).is_none());
        (tx, packet)
    });
    assert!(peer.try_send(&packet).unwrap());
    assert!(peer.rings[Capture as usize].is_some());
    // Producer publication follows data cache maintenance. The service
    // also orders the xHCI ring before writing this AoC descriptor.
    let journal = s.records();
    let steps = &journal[from..];
    let counter_offset = IPC + q.header + 12;
    let payload = steps
        .iter()
        .position(|r| {
            r.record.dma().is_some_and(|d| {
                d.op == DmaOp::SyncForDevice
                    && d.base == AOC_BASE
                    && d.offset >= IPC + q.data
                    && d.len == packet.len() + 8
            })
        })
        .unwrap();
    let slot = steps[payload].record.dma().unwrap().offset;
    let write = steps[..payload]
        .iter()
        .position(|r| {
            r.record.dma().is_some_and(|d| {
                d.op == DmaOp::Write && d.base == AOC_BASE && d.offset == slot && d.len == 8
            })
        })
        .unwrap();
    let owner = steps
        .iter()
        .position(|r| {
            r.record.dma().is_some_and(|d| {
                d.op == DmaOp::Write
                    && d.base == AOC_BASE
                    && d.offset == counter_offset
                    && d.value == Some(u64::from(counter))
            })
        })
        .unwrap();
    let release = |r: &probe::Stamped| r.record == Record::Fence(Fence::DmaWrite);
    assert!(steps[..write].iter().any(release));
    assert!(steps[payload..owner].iter().any(release));
    let posted = steps[owner + 1].record.dma().unwrap();
    assert_eq!(
        (posted.op, posted.offset, posted.len),
        (DmaOp::SyncForDevice, counter_offset, 4)
    );
}

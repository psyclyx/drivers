//! Reconstruct each published descriptor and physical cache range. Both
//! FIFOs wrap, with consumer and producer completions handled independently.
use super::sps::{ENTRIES, LAYOUT, RECEIVE_BYTES};
use dma::bam::{DESCRIPTOR_BYTES, Descriptor, Pipe};
use hw::{BusAddr, Fence};
use probe::{Dma, DmaOp, Record, Stamped};
use slim_ngd_model::{BAM, ModelConfig};
use std::collections::VecDeque;

fn decode(d: &Dma) -> Descriptor {
    assert_eq!(d.len, DESCRIPTOR_BYTES);
    Descriptor::decode(d.value.unwrap().to_le_bytes())
}

pub(super) fn check(trace: &[Stamped], pipe: Pipe, ring: BusAddr, payload: BusAddr) -> usize {
    let pair = ModelConfig::default().pipes.unwrap();
    let consumer = pipe == Pipe::Consumer;
    let channel = LAYOUT.channel(if consumer { pair.tx } else { pair.rx });
    let mut pending = VecDeque::new();
    let mut retired = 0;
    let mut synced = None;
    for (i, row) in trace.iter().enumerate() {
        let Some(d) = row.record.dma() else {
            continue;
        };
        if d.base == payload && d.op == DmaOp::SyncForDevice {
            assert!(synced.replace((d.addr(), d.len)).is_none());
        }
        if d.base != ring {
            continue;
        }
        match d.op {
            DmaOp::Write => {
                let descriptor = decode(d);
                descriptor.validate(pipe).unwrap();
                let segment = descriptor.segment;
                assert_eq!(synced.take(), Some((segment.addr.0, segment.len as usize)));
                let sync = trace[i + 1].record.dma().unwrap();
                assert_eq!(
                    (sync.op, sync.addr(), sync.len),
                    (DmaOp::SyncForDevice, d.addr(), d.len)
                );
                assert_eq!(trace[i + 2].record, Record::Fence(Fence::DmaWrite));
                assert!(
                    matches!(trace[i+3].record, Record::Mmio(io) if io.is_write() && io.offset == BAM + channel.event.offset)
                );
                pending.push_back((d.addr(), descriptor));
            }
            DmaOp::SyncForCpu => {
                let (addr, descriptor) = pending.pop_front().unwrap();
                assert_eq!(d.addr(), addr);
                assert!(
                    matches!(trace[i-2].record, Record::Mmio(io) if !io.is_write() && io.offset == BAM + channel.cursor.offset)
                );
                assert_eq!(trace[i - 1].record, Record::Fence(Fence::DmaRead));
                let index = if consumer {
                    i + 1
                } else {
                    let posted = trace[i + 1].record.dma().unwrap();
                    assert_eq!((posted.op, posted.addr()), (DmaOp::Read, addr));
                    assert_eq!(decode(posted).segment, descriptor.segment);
                    i + 2
                };
                let cpu = trace[index].record.dma().unwrap();
                assert_eq!(
                    (cpu.op, cpu.addr(), cpu.len),
                    (
                        DmaOp::SyncForCpu,
                        descriptor.segment.addr.0,
                        descriptor.segment.len as usize
                    )
                );
                if !consumer {
                    assert_eq!(trace[index + 1].record, Record::Fence(Fence::DmaRead));
                    let read = trace[index + 2].record.dma().unwrap();
                    assert_eq!(
                        (read.op, read.addr(), read.len),
                        (DmaOp::Read, cpu.addr(), cpu.len)
                    );
                }
                retired += 1;
            }
            _ => {}
        }
    }
    assert!(retired > ENTRIES);
    assert!(synced.is_none());
    // Eight receive words stay posted until the producer pipe resets.
    assert_eq!(
        pending.len(),
        if consumer {
            0
        } else {
            RECEIVE_BYTES / slim_ngd::Receiver::Words.bytes()
        }
    );
    retired
}

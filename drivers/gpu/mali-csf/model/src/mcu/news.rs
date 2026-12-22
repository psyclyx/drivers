//! Events for the host, and their interrupts.

use super::{Mcu, News, at};
use crate::{Injection, chip::Chip, stream::Event};
use mali_csf::iface::{
    CS_ACK, CS_ACK_IRQ_MASK, CS_FATAL, CS_FATAL_INFO, CS_FAULT, CS_FAULT_INFO, CS_HEAP_ADDRESS,
    CS_HEAP_FRAG_END, CS_HEAP_VT_END, CS_HEAP_VT_START, CS_REQ, CSG_ACK, CSG_ACK_IRQ_MASK,
    CSG_IRQ_ACK, CSG_IRQ_REQ, CSG_REQ, CsReq, CsgReq,
};
use sim::Ctx;

impl Mcu {
    pub(super) fn group_event(&mut self, chip: &mut Chip, cx: &mut Ctx, group: usize, bit: u32) {
        self.news(
            chip,
            cx,
            News {
                group,
                queue: None,
                bit,
                words: Vec::new(),
            },
        );
    }

    pub(super) fn queue_event(
        &mut self,
        chip: &mut Chip,
        cx: &mut Ctx,
        g: usize,
        q: usize,
        event: Event,
    ) {
        let Some(&(_, out)) = self.layout.groups.get(g).and_then(|l| l.1.get(q)) else {
            return;
        };
        let split = |va: u32, v: u64| [(va, v as u32), (va + 4, (v >> 32) as u32)];
        let mut words = Vec::new();
        let bit = match event {
            Event::Fault(kind, info) => {
                words.push((at(out, CS_FAULT), kind.into()));
                words.extend(split(at(out, CS_FAULT_INFO), info));
                CsReq::FAULT
            }
            Event::Fatal(kind, info) => {
                words.push((at(out, CS_FATAL), kind.into()));
                words.extend(split(at(out, CS_FATAL_INFO), info));
                CsReq::FATAL
            }
            Event::TilerOom => {
                let (counts, address) = self.groups[g].queues[q].heap();
                words.push((at(out, CS_HEAP_VT_START), counts[0]));
                words.push((at(out, CS_HEAP_VT_END), counts[1]));
                words.push((at(out, CS_HEAP_FRAG_END), counts[2]));
                words.extend(split(at(out, CS_HEAP_ADDRESS), address));
                CsReq::TILER_OOM
            }
            Event::ProtectedPending => CsReq::PROTM_PEND,
            Event::Sync => {
                let now = cx.now();
                let queues = self.groups.iter_mut().flat_map(|g| &mut g.queues);
                queues.for_each(|q| q.sync_changed(now));
                self.group_event(chip, cx, g, CsgReq::SYNC_UPDATE.mask());
                return;
            }
        };
        let news = News {
            group: g,
            queue: Some(q),
            bit: bit.mask(),
            words,
        };
        self.news(chip, cx, news);
    }

    pub(super) fn news(&mut self, chip: &mut Chip, cx: &mut Ctx, news: News) {
        if chip.take(Injection::EventAtIrqClear) {
            self.held.push(news);
        } else {
            self.tell(chip, cx, &news);
        }
    }

    pub(super) fn tell(&self, chip: &mut Chip, cx: &mut Ctx, news: &News) {
        let (blocks, streams) = &self.layout.groups[news.group];
        let (req, ack, mask) = match news.queue {
            None => (
                at(blocks.0, CSG_REQ),
                at(blocks.1, CSG_ACK),
                at(blocks.0, CSG_ACK_IRQ_MASK),
            ),
            Some(q) => (
                at(streams[q].0, CS_REQ),
                at(streams[q].1, CS_ACK),
                at(streams[q].0, CS_ACK_IRQ_MASK),
            ),
        };
        for (va, v) in &news.words {
            Self::write32(chip, cx, *va, *v);
        }
        let old = Self::glance(chip, cx, ack);
        if (Self::glance(chip, cx, req) ^ old) & news.bit != 0 {
            // The last one is not acknowledged yet: they become one.
            return;
        }
        Self::write32(chip, cx, ack, old ^ news.bit);
        if Self::glance(chip, cx, mask) & news.bit != 0 {
            match news.queue {
                None => chip.job.raise(cx.now(), 1 << news.group),
                Some(q) => self.queue_irq(chip, cx, news.group, q),
            }
        }
    }

    /// Toggle the queue's bit in `CSG_IRQ_REQ`. If the host has not seen
    /// the last toggle there is no new interrupt.
    pub(super) fn queue_irq(&self, chip: &mut Chip, cx: &mut Ctx, g: usize, q: usize) {
        let (input, output) = self.layout.groups[g].0;
        let req = Self::glance(chip, cx, at(output, CSG_IRQ_REQ));
        let ack = Self::glance(chip, cx, at(input, CSG_IRQ_ACK));
        if (req ^ ack) >> q & 1 == 0 {
            Self::write32(chip, cx, at(output, CSG_IRQ_REQ), req ^ 1 << q);
            chip.job.raise(cx.now(), 1 << g);
        }
    }
}

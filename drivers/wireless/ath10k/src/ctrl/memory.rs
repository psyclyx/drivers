//! Validate independent WLAN-domain DMA owners before each publication.
//! These ranges are bus-visible. The host additionally keeps the backing
//! pages disjoint across distinct IOVAs, including IPA and CPU aliases.
use super::Controller;
use crate::{Result, error::MEMORY, htt};
use hw::{DmaBuffer, Mmio, Segment};

/// Half-open overlap without forming a potentially overflowing end.
#[inline]
pub(crate) const fn overlap(a: Segment, b: Segment) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    if a.addr.0 <= b.addr.0 {
        b.addr.0 - a.addr.0 < a.len as u64
    } else {
        a.addr.0 - b.addr.0 < b.len as u64
    }
}

fn intersects(slots: &[Segment], target: Segment) -> bool {
    slots.iter().any(|&other| overlap(other, target))
}

type Firmware = (Segment, htt::Format);
type Data = [Segment; 3];

#[derive(Default)]
pub(super) struct Bindings {
    firmware: Option<Firmware>,
    data: Option<Data>,
    config: Option<htt::Config>,
    offload: Option<[Segment; 8]>,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Reserve each owner's storage before programming the corresponding
    /// rings. An interrupted startup may only resume on the same mappings.
    pub(crate) fn reserve(
        &mut self,
        config: htt::Config,
        firmware: Option<Firmware>,
        data: Option<Data>,
    ) -> Result<()> {
        if !config.rx.valid_for(self.profile()) {
            return Err(crate::Invalid::Ring.into());
        }
        let b = &self.bindings;
        if b.config.is_some_and(|old| old != config)
            || matches!((b.firmware,firmware),(Some(old),Some(new)) if old!=new)
            || matches!((b.data,data),(Some(old),Some(new)) if old!=new)
        {
            return Err(MEMORY);
        }
        let firmware = firmware.or(b.firmware);
        let data = data.or(b.data);
        if let Some((arena, _)) = firmware
            && (self.queues.owns(arena) || data.as_ref().is_some_and(|m| intersects(m, arena)))
        {
            return Err(MEMORY);
        }
        if let Some(m) = data
            && m.iter().any(|&s| self.queues.owns(s))
        {
            return Err(MEMORY);
        }
        self.bindings.firmware = firmware;
        self.bindings.data = data;
        self.bindings.config = Some(config);
        Ok(())
    }
    /// Confirm that the caller kept the negotiated HTT bank and pool.
    pub(crate) fn check_data<const N: usize>(&self, data: &htt::Data<D, N>) -> Result<()> {
        if data.stale(self) {
            return Err(crate::error::STATE);
        }
        if self.bindings.data != Some(data.mappings())
            || self.bindings.config != Some(data.config())
        {
            return Err(MEMORY);
        }
        Ok(())
    }
    /// Check a transient payload against every persistent device-owned
    /// mapping before handing its address to firmware.
    pub(crate) fn check_payload(&self, s: Segment) -> Result<()> {
        let b = &self.bindings;
        if self.queues.owns(s)
            || b.firmware.is_some_and(|(arena, _)| overlap(s, arena))
            || b.data.as_ref().is_some_and(|m| intersects(m, s))
            || b.offload.as_ref().is_some_and(|m| intersects(m, s))
        {
            return Err(MEMORY);
        }
        Ok(())
    }
    /// Six reserved WDI allocations plus two GSI doorbells. The shared
    /// HTT receive slots already belong to the data-plane reservation.
    pub(crate) fn reserve_offload(&mut self, mappings: [Segment; 8]) -> Result<()> {
        if self.bindings.offload.is_some() {
            return Err(MEMORY);
        }
        for s in mappings {
            self.check_payload(s)?;
        }
        self.bindings.offload = Some(mappings);
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn overlap_handles_top_of_bus() {
    use hw::BusAddr;
    let a = Segment::new(BusAddr(kani::any()), kani::any());
    let b = Segment::new(BusAddr(kani::any()), kani::any());
    let start = u128::from(a.addr.0.max(b.addr.0));
    let end =
        (u128::from(a.addr.0) + u128::from(a.len)).min(u128::from(b.addr.0) + u128::from(b.len));
    assert_eq!(overlap(a, b), start < end);
    assert_eq!(overlap(a, b), overlap(b, a));
}

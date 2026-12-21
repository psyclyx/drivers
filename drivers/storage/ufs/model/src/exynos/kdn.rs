//! Cross-device binding for a real key-distribution service. Track only
//! confirmed changes, slot numbers and retention. The underlying mailbox
//! model independently handles the wire commands and DMA.
use super::ExynosModel;
use gsa::kdn::{Operation, Service, Update};
use hw::Hal;
use sim::Sim;

#[derive(Clone, Copy)]
enum Change {
    Configure,
    Restore,
    Program(u8),
    Evict(u8),
}

/// Couple the service to the modeled HSI2 monitor and FMP slot map.
pub struct Kdn<K> {
    service: K,
    host: Sim<ExynosModel>,
    retained: u16,
    pending: Option<Change>,
}

impl<K> Kdn<K> {
    /// Attach before powering the host. Start with no installed keys.
    pub fn new(host: &Sim<ExynosModel>, service: K) -> Self {
        host.with_device(|d, _| d.dma().slots = 0);
        Self {
            service,
            host: host.clone(),
            retained: 0,
            pending: None,
        }
    }

    /// Access the secure service to manage its wake or reset state.
    pub fn service(&mut self) -> &mut K {
        &mut self.service
    }

    fn acknowledge(&mut self) {
        self.host.with_device(|d, _| match self.pending.take() {
            Some(Change::Configure) => {
                d.kdn_status = 5;
            }
            Some(Change::Restore) => {
                let dma = d.dma();
                dma.restored = true;
                dma.slots = self.retained;
            }
            Some(Change::Program(slot)) => {
                self.retained |= 1 << slot;
                d.dma().slots |= 1 << slot;
            }
            Some(Change::Evict(slot)) => {
                self.retained &= !(1 << slot);
                d.dma().slots &= !(1 << slot);
            }
            None => {}
        });
    }
}

impl<K: Service> Service for Kdn<K> {
    type Error = K::Error;
    async fn kdn<H: Hal + ?Sized>(&mut self, h: &H, op: Operation<'_>) -> Result<(), Self::Error> {
        if !self.service.kdn_pending() {
            self.pending = match &op {
                Operation::Configure => Some(Change::Configure),
                Operation::Restore => Some(Change::Restore),
                Operation::Update(Update::Program(slot, _)) => Some(Change::Program(slot.index())),
                Operation::Update(Update::Evict(slot)) => Some(Change::Evict(slot.index())),
                Operation::Derive(..) => None,
            };
        }
        self.service.kdn(h, op).await?;
        self.acknowledge();
        Ok(())
    }

    fn kdn_pending(&self) -> bool {
        self.service.kdn_pending()
    }

    async fn finish_kdn<H: Hal + ?Sized>(&mut self, h: &H) -> Result<(), Self::Error> {
        self.service.finish_kdn(h).await?;
        self.acknowledge();
        Ok(())
    }
}

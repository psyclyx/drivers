//! Client channels over one shared-memory item.
use crate::{
    Fault, Invalid, Result,
    error::{signal, smem},
    ring::Ring,
    wire::{self, CLIENTS, Channel, DATA, HEADER, ITEM, MODEM, STAMP, TIME},
};
use hw::{Barrier, DmaBuffer, DmaBytes, Fence, Hal, Mmio, dma::View};
use ipc::Signals;
use qcom_smem::{Controller as Smem, Item, Target};
#[derive(Clone, Copy, Debug)]
struct Client {
    channel: Channel,
    open: bool,
}
/// A record taken from a ring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message {
    /// Record type. [`DATA`] or one agreed with the client.
    pub kind: u16,
    /// Data bytes.
    pub length: usize,
    /// Counter value of the sender, if a time record came first.
    pub ticks: Option<u64>,
}
/// The channels of one modem boot.
#[derive(Debug)]
pub struct Mailbox {
    item: Item,
    clients: [Option<Client>; CLIENTS],
    urgent: u32,
}
struct Access<'a, B: DmaBuffer + ?Sized> {
    view: View<'a, B>,
    ring: Ring,
}
impl<B: DmaBuffer + ?Sized> Access<'_, B> {
    fn load(&self, at: usize) -> Result<u32> {
        self.view.sync_for_cpu(at, 4);
        self.ring.index(self.view.read_u32_le(at))
    }
    fn store(&mut self, at: usize, value: u32) {
        self.view.write_u32_le(at, value);
        self.view.sync_for_device(at, 4);
    }
    /// Head and tail.
    fn indices(&self) -> Result<(u32, u32)> {
        Ok((self.load(self.ring.head())?, self.load(self.ring.tail())?))
    }
    fn copy_in(&self, index: u32, dst: &mut [u8]) {
        let (first, rest) = self.ring.split(index, dst.len() as u32);
        let at = self.ring.data();
        let (a, b) = dst.split_at_mut(first);
        self.view.sync_for_cpu(at + index as usize, first);
        self.view.read_bytes(at + index as usize, a);
        if rest != 0 {
            self.view.sync_for_cpu(at, rest);
            self.view.read_bytes(at, b);
        }
    }
    fn copy_out(&mut self, index: u32, src: &[u8]) -> u32 {
        let (first, rest) = self.ring.split(index, src.len() as u32);
        let at = self.ring.data();
        let (a, b) = src.split_at(first);
        self.view.write_bytes(at + index as usize, a);
        self.view.sync_for_device(at + index as usize, first);
        if rest != 0 {
            self.view.write_bytes(at, b);
            self.view.sync_for_device(at, rest);
        }
        self.ring.advance(index, src.len() as u32)
    }
}
impl Mailbox {
    /// Find the item and read the map. `None` means that the modem has not
    /// set it up yet, so try again later.
    /// linux: read_client_info_map.
    pub async fn attach<L: Mmio, B: DmaBuffer>(
        h: &(impl Hal + ?Sized),
        memory: &mut Smem<L, B>,
    ) -> Result<Option<Self>> {
        let Some(item) = memory
            .get(h, Target::Remote(MODEM), ITEM)
            .await
            .map_err(smem)?
        else {
            return Ok(None);
        };
        let view = memory.view(item).map_err(smem)?;
        if view.len() < wire::MAP {
            return Err(Fault::Map.into());
        }
        view.sync_for_cpu(0, wire::MAP);
        let Some(map) = wire::map(&DmaBytes(&view))? else {
            return Ok(None);
        };
        Ok(Some(Self {
            item,
            clients: map.map(|c| {
                c.map(|channel| Client {
                    channel,
                    open: false,
                })
            }),
            urgent: 0,
        }))
    }
    /// Channels the modem set up, in the order of their SMP2P lines.
    pub fn channels(&self) -> impl Iterator<Item = Channel> {
        self.clients.iter().flatten().map(|c| c.channel)
    }
    fn find(&mut self, id: u32) -> Result<&mut Client> {
        self.clients
            .iter_mut()
            .flatten()
            .find(|c| c.channel.id == id)
            .ok_or_else(|| Invalid::Client.into())
    }
    fn channel(&mut self, id: u32) -> Result<Channel> {
        let client = self.find(id)?;
        if !client.open {
            return Err(Invalid::State.into());
        }
        Ok(client.channel)
    }
    /// Take a channel. Records the modem already sent stay readable.
    /// linux: smem_mailbox_start.
    pub fn open(&mut self, id: u32) -> Result<()> {
        let client = self.find(id)?;
        if client.open {
            return Err(Invalid::State.into());
        }
        client.open = true;
        Ok(())
    }
    /// Return a channel. Drops unread records and withdraws those that the
    /// modem has not taken. linux: smem_mailbox_stop.
    pub fn close(
        &mut self,
        b: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        id: u32,
    ) -> Result<()> {
        let c = self.channel(id)?;
        for (ring, from, to) in [
            (c.incoming, c.incoming.head(), c.incoming.tail()),
            (c.outgoing, c.outgoing.tail(), c.outgoing.head()),
        ] {
            let mut access = self.access(memory, ring)?;
            let index = access.load(from)?;
            if access.load(to)? != index {
                access.store(to, index);
            }
        }
        b.fence(Fence::DmaWrite);
        self.find(id)?.open = false;
        Ok(())
    }
    fn access<'a, B: DmaBuffer>(&self, memory: &'a mut B, ring: Ring) -> Result<Access<'a, B>> {
        Ok(Access {
            view: self.item.view(memory).map_err(smem)?,
            ring,
        })
    }
    /// Unread bytes from the modem, headers included.
    pub fn pending(&mut self, memory: &mut impl DmaBuffer, id: u32) -> Result<usize> {
        let ring = self.channel(id)?.incoming;
        let (head, tail) = self.access(memory, ring)?.indices()?;
        Ok(ring.used(head, tail) as usize)
    }
    /// Send one record. `ticks` is the architected virtual counter. Returns
    /// the bytes still free, or `None` if the record does not fit now.
    /// linux: smem_mailbox_write. That one accepts a record which fills the
    /// last word, so the ring looks empty, and computes the free bytes from
    /// the size of the other ring.
    pub fn write(
        &mut self,
        b: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        id: u32,
        ticks: u64,
        data: &[u8],
    ) -> Result<Option<usize>> {
        let ring = self.channel(id)?.outgoing;
        let length = u16::try_from(HEADER + data.len()).map_err(|_| Invalid::Length)?;
        let total = wire::record(data.len()) as u32;
        if total > ring.limit() {
            return Err(Invalid::Length.into());
        }
        let mut access = self.access(memory, ring)?;
        let (head, tail) = access.indices()?;
        if total > ring.free(head, tail) {
            return Ok(None);
        }
        let mut lead = [0; STAMP + HEADER];
        lead[..2].copy_from_slice(&TIME.to_le_bytes());
        lead[2..4].copy_from_slice(&(STAMP as u16).to_le_bytes());
        lead[4..12].copy_from_slice(&ticks.to_le_bytes());
        lead[12..14].copy_from_slice(&DATA.to_le_bytes());
        lead[14..].copy_from_slice(&length.to_le_bytes());
        let mut at = access.copy_out(head, &lead);
        at = access.copy_out(at, data);
        let padding = total as usize - lead.len() - data.len();
        at = access.copy_out(at, &[0; 3][..padding]);
        // The modem may read the record as soon as it sees the index.
        b.fence(Fence::DmaWrite);
        access.store(ring.head(), at);
        b.fence(Fence::DmaWrite);
        Ok(Some(ring.free(at, tail) as usize))
    }
    /// Tell the modem that the last record of this client is urgent. Each
    /// call flips one SMP2P bit. A failed update can be repeated.
    pub fn ring<S: Signals + ?Sized>(
        &mut self,
        b: &(impl Barrier + ?Sized),
        port: &mut S,
        id: u32,
    ) -> Result<()> {
        self.channel(id)?;
        let mask = 1 << id;
        port.update(&b, mask, self.urgent ^ mask).map_err(signal)?;
        self.urgent ^= mask;
        Ok(())
    }
    /// Open clients behind a set of inbound SMP2P edges. The line of a client
    /// is its place in the map, not its number, and both edges count.
    /// linux: IRQ_NAMES and smem_read_ready.
    pub fn woken(&self, edges: u32) -> impl Iterator<Item = u32> {
        self.clients
            .iter()
            .enumerate()
            .filter(move |&(i, _)| edges & (1 << i) != 0)
            .filter_map(|(_, c)| c.as_ref())
            .filter(|c| c.open)
            .map(|c| c.channel.id)
    }
    /// Take the next record. `None` means that the ring is empty. A buffer
    /// that is too short leaves the record in place. A malformed record
    /// empties the ring, because the next one cannot be found.
    /// linux: smem_mailbox_read. That one skips a whole word after data that
    /// already ends on a word, unlike its writer. This follows the writer.
    pub fn read(
        &mut self,
        b: &(impl Barrier + ?Sized),
        memory: &mut impl DmaBuffer,
        id: u32,
        dst: &mut [u8],
    ) -> Result<Option<Message>> {
        let ring = self.channel(id)?.incoming;
        let mut access = self.access(memory, ring)?;
        let (head, mut at) = access.indices()?;
        b.fence(Fence::DmaRead);
        let mut ticks = None;
        loop {
            let left = ring.used(head, at) as usize;
            if left == 0 {
                // A time record alone waits for the record it belongs to.
                return Ok(None);
            }
            let mut header = [0; HEADER];
            access.copy_in(at, &mut header);
            let [k0, k1, l0, l1] = header;
            let kind = u16::from_le_bytes([k0, k1]);
            let size = usize::from(u16::from_le_bytes([l0, l1]));
            // Indices are whole words, so `left` covers the header.
            if size < HEADER || size.next_multiple_of(4) > left {
                break;
            }
            let length = size - HEADER;
            let body = ring.advance(at, HEADER as u32);
            let next = ring.advance(at, size.next_multiple_of(4) as u32);
            if kind == TIME {
                if size != STAMP {
                    break;
                }
                let mut stamp = [0; 8];
                access.copy_in(body, &mut stamp);
                ticks = Some(u64::from_le_bytes(stamp));
                at = next;
                continue;
            }
            access.copy_in(body, dst.get_mut(..length).ok_or(Invalid::Length)?);
            // The modem may reuse the space as soon as it sees the index.
            b.fence(Fence::Full);
            access.store(ring.tail(), next);
            b.fence(Fence::DmaWrite);
            return Ok(Some(Message {
                kind,
                length,
                ticks,
            }));
        }
        access.store(ring.tail(), head);
        b.fence(Fence::DmaWrite);
        Err(Fault::Record.into())
    }
}

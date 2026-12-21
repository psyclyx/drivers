//! Registered transport buffer and SCM arguments. linux:
//! invoke_cmd_handler, marshal_in_invoke_req, qcomtee_prepare_args.
use crate::{
    Error, Invalid, Result,
    error::{SIZE, STATE, input, message},
};
use hw::{Barrier, DmaBuffer, Fence, bytes::DmaBytes, dma::View};
use qtee::{Class, Kind, MAX_PER_KIND, Message, Object, Releases, Status};
use scm::{
    Arg::{ReadWrite, Value},
    Request,
    memory::Region,
    service::{INVOKE, INVOKE_CALLBACK, INVOKE_LEGACY},
};

const PAGE: usize = 4096;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Tx {
    Direct,
    Callback,
}

pub(super) struct Messages<D> {
    mem: D,
    split: usize,
    direct: Option<Message>,
    callback: Option<Message>,
}
pub(super) fn lengths(buffers: &[&[u8]]) -> Result<[u32; MAX_PER_KIND]> {
    if buffers.len() > MAX_PER_KIND {
        return Err(input(qtee::Error::Count));
    }
    let mut ret = [0; MAX_PER_KIND];
    for (n, b) in ret.iter_mut().zip(buffers) {
        *n = u32::try_from(b.len()).map_err(|_| SIZE)?;
    }
    Ok(ret)
}
pub(super) fn partition(base: u64, len: usize, split: usize) -> bool {
    base != 0
        && base.is_multiple_of(PAGE as u64)
        && split.is_multiple_of(PAGE)
        && len.is_multiple_of(PAGE)
        && split >= PAGE
        && split < len
        && u32::try_from(len).is_ok()
        && base.checked_add(len as u64).is_some()
}
fn write(
    mem: &mut impl DmaBuffer,
    start: usize,
    msg: &Message,
    class: Class,
    values: &[&[u8]],
) -> Result<()> {
    for (i, w) in msg.words().enumerate() {
        mem.write_u32_le(start + 4 * i, w);
    }
    for (i, value) in values.iter().enumerate() {
        let b = msg.buffer(class, i).map_err(input)?;
        mem.write_bytes(start + b.offset as usize, value);
    }
    Ok(())
}
impl<D: DmaBuffer> Messages<D> {
    pub(super) fn new(mem: D, split: usize) -> Result<Self> {
        if !partition(mem.bus_addr().0, mem.len(), split) {
            return Err(Error::Invalid(Invalid::Region));
        }
        Ok(Self {
            mem,
            split,
            direct: None,
            callback: None,
        })
    }
    pub(super) fn region(&self) -> Region {
        Region {
            base: self.mem.bus_addr().0,
            size: self.mem.len() as u64,
        }
    }
    pub(super) fn direct(&self) -> Result<&Message> {
        self.direct.as_ref().ok_or(STATE)
    }
    pub(super) fn callback(&self) -> Result<&Message> {
        self.callback.as_ref().ok_or(STATE)
    }
    pub(super) fn clear(&mut self, h: &(impl Barrier + ?Sized)) {
        self.direct = None;
        self.callback = None;
        self.mem.sync_for_cpu(0, self.mem.len());
        self.mem.zero(0, self.mem.len());
        self.mem.sync_for_device(0, self.mem.len());
        h.fence(Fence::DmaWrite);
    }
    pub(super) fn prepare(&mut self, msg: Message, values: &[&[u8]]) -> Result<()> {
        if msg.used() > self.split {
            return Err(SIZE);
        }
        self.mem.sync_for_cpu(0, self.mem.len());
        self.mem.zero(0, self.mem.len());
        write(&mut self.mem, 0, &msg, Class::Input, values)?;
        self.direct = Some(msg);
        self.callback = None;
        Ok(())
    }
    pub(super) fn publish(
        &self,
        h: &(impl Barrier + ?Sized),
        tx: Tx,
        legacy: bool,
    ) -> Result<Request> {
        let out = ReadWrite(self.mem.bus_addr_at(self.split));
        let len = Value((self.mem.len() - self.split) as u64);
        let request = match tx {
            Tx::Direct => {
                let n = self.direct()?.used().next_multiple_of(PAGE);
                self.mem.sync_for_device(0, self.mem.len());
                Request::new(
                    if legacy { INVOKE_LEGACY } else { INVOKE },
                    [ReadWrite(self.mem.bus_addr()), Value(n as u64), out, len],
                )
            }
            Tx::Callback => {
                self.callback()?;
                self.mem
                    .sync_for_device(self.split, self.mem.len() - self.split);
                Request::new(INVOKE_CALLBACK, [out, len])
            }
        };
        h.fence(Fence::DmaWrite);
        Ok(request)
    }
    pub(super) fn acquire(&self, h: &(impl Barrier + ?Sized)) {
        h.fence(Fence::DmaRead);
        self.mem.sync_for_cpu(0, self.mem.len());
    }
    pub(super) fn returned(&mut self) -> Result<()> {
        let reply = self
            .direct()?
            .read_reply(&DmaBytes(&self.mem))
            .map_err(message)?;
        self.direct = Some(reply);
        Ok(())
    }
    /// Fetch the callback, if any, before walking its independent
    /// asynchronous tail. Every handle is read exactly once.
    pub(super) fn receive(
        &mut self,
        callback: bool,
        mut release: impl FnMut(Object) -> Result<()>,
    ) -> Result<()> {
        let len = self.mem.len() - self.split;
        let view = View::new(&mut self.mem, self.split, len).ok_or(STATE)?;
        let src = DmaBytes(&view);
        self.callback = if callback {
            Some(Message::read(Kind::Callback, &src).map_err(message)?)
        } else {
            None
        };
        let offset = self.callback.as_ref().map_or(0, Message::used);
        for record in Releases::new(&src, offset).map_err(message)? {
            for id in record.map_err(message)?.objects() {
                release(id.map_err(message)?)?;
            }
        }
        Ok(())
    }
    pub(super) fn read(&self, class: Class, index: usize, dst: &mut [u8]) -> Result<usize> {
        let (msg, base) = match class {
            Class::Input => (self.callback()?, self.split),
            Class::Output => (self.direct()?, 0),
            _ => return Err(STATE),
        };
        let b = msg.buffer(class, index).map_err(input)?;
        let size = b.size as usize;
        let out = dst.get_mut(..size).ok_or(SIZE)?;
        self.mem.read_bytes(base + b.offset as usize, out);
        Ok(size)
    }
    pub(super) fn answer(
        &mut self,
        status: Status,
        values: &[&[u8]],
        ids: &[Object],
    ) -> Result<()> {
        let msg = self.callback.as_mut().ok_or(STATE)?;
        let mut reply = msg.clone();
        if status.success() {
            let sizes = lengths(values)?;
            reply.answer(&sizes[..values.len()], ids).map_err(input)?;
        } else {
            if !values.is_empty() || !ids.is_empty() {
                return Err(SIZE);
            }
            reply.reject(status).map_err(input)?;
        }
        // Discard previously consumed releases and clear all returned
        // payload capacity, including padding after short responses.
        let start = if msg.header().counts.count(Class::Output) == 0 {
            msg.used()
        } else {
            msg.buffer(Class::Output, 0).map_err(message)?.offset as usize
        };
        let at = self.split + start;
        self.mem.zero(at, self.mem.len() - at);
        write(&mut self.mem, self.split, &reply, Class::Output, values)?;
        *msg = reply;
        Ok(())
    }
    pub(super) fn into_buffers(self) -> D {
        self.mem
    }
}

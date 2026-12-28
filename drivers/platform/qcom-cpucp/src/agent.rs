//! One SCMI channel: a request, a doorbell and a polled reply.
use crate::{Error, Fault, Invalid, Result, Sender, Wait, mbox::CHANNELS, regs};
use hw::{
    Bound, Diag, Mmio, Sleep,
    time::{ms, us},
    wait,
};
use scmi::{Header, Refusal, shmem};

/// Waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// For the channel, before a request.
    pub free: Bound,
    /// For the reply.
    pub reply: Bound,
}
impl Timeouts {
    /// linux: transports/mailbox.c, `max_rx_timeout_ms`, and twice that in
    /// `shmem_tx_prepare()`. Linux spins. Here 5 us pass between looks.
    pub const LINUX: Self = Self {
        free: Bound::new(ms(60), us(5)),
        reply: Bound::new(ms(30), us(5)),
    };
}
/// The channel to one processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Mailbox channel of the requests.
    pub channel: u8,
    /// Bytes of the shared memory.
    pub bytes: usize,
    /// Waits.
    pub timeouts: Timeouts,
}
impl Config {
    /// CPUCP of the SM8850: vendor protocol.
    pub const CANOE_CPUCP: Self = Self {
        channel: 0,
        bytes: 0x200,
        timeouts: Timeouts::LINUX,
    };
    /// PDP0 of the SM8850: performance domains of the CPUs.
    pub const CANOE_PDP: Self = Self {
        channel: 0,
        bytes: 0x80,
        timeouts: Timeouts::LINUX,
    };
}

/// The request side of a channel. One request at a time, so it needs
/// `&mut`.
#[derive(Debug)]
pub struct Agent<M, T> {
    m: M,
    bell: Sender<T>,
    cfg: Config,
    token: u16,
}
impl<M: Mmio, T: Mmio> Agent<M, T> {
    /// The shared memory of the requests and the doorbells of the
    /// processor. Nothing is read or written.
    pub const fn new(m: M, bell: Sender<T>, cfg: Config) -> Self {
        Self {
            m,
            bell,
            cfg,
            token: 0,
        }
    }
    /// Words that a request can have.
    pub fn capacity(&self) -> usize {
        shmem::payload_words(self.cfg.bytes).min(121)
    }
    /// Send a command and wait for its reply. Returns the words written to
    /// `reply`. More words, as newer firmware may send, are dropped.
    ///
    /// If the future is dropped or the reply is late, the next call waits
    /// until the processor gives the channel back.
    // linux: do_xfer(), shmem_tx_prepare(), shmem_poll_done(),
    // shmem_fetch_response().
    pub async fn call<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        to: (u8, u8),
        request: &[u32],
        reply: &mut [u32],
    ) -> Result<usize> {
        let header = self.transfer(hal, to, request).await?;
        let room = 4 * reply.len();
        let put = |i: usize, word| reply[i] = word;
        Ok(self.fetch(header, room, put)? / 4)
    }
    /// [`Agent::call`] for a reply that need not end with a whole word.
    /// Returns the bytes written to `reply`.
    pub async fn call_bytes<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        to: (u8, u8),
        request: &[u32],
        reply: &mut [u8],
    ) -> Result<usize> {
        let header = self.transfer(hal, to, request).await?;
        let room = reply.len();
        let put = |i: usize, word: u32| {
            let four = reply[4 * i..].iter_mut().zip(word.to_le_bytes());
            four.for_each(|(to, b)| *to = b);
        };
        self.fetch(header, room, put)
    }
    // Send a command and wait until the channel comes back.
    async fn transfer<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        (protocol, message): (u8, u8),
        request: &[u32],
    ) -> Result<Header> {
        let Timeouts { free, reply: done } = self.cfg.timeouts;
        if !free.is_paced() || !done.is_paced() {
            return Err(Invalid::Timing.into());
        }
        if self.cfg.channel >= CHANNELS {
            return Err(Invalid::Channel(self.cfg.channel).into());
        }
        // The reply needs a status word, so an empty payload needs one too.
        if self.capacity() == 0 || request.len() > self.capacity() {
            return Err(Invalid::Request(request.len()).into());
        }
        self.owned(hal, Wait::Free, free, shmem::STATUS_FREE)
            .await?;
        self.token = (self.token + 1) % Header::TOKENS;
        let header = Header::command(protocol, message, self.token);
        self.m.write(regs::CHANNEL, 0);
        self.m.write(regs::FLAGS, 0);
        self.m.write(regs::LENGTH, shmem::length(request.len()));
        self.m.write(regs::HEADER, header.pack());
        for (i, word) in request.iter().enumerate() {
            self.m.write(regs::PAYLOAD.at(i, 4), *word);
        }
        // Linux sends a transfer number. The processor only needs the ring.
        self.bell
            .ring(self.cfg.channel, u32::from(self.token) + 1)?;
        let both = shmem::STATUS_FREE | shmem::STATUS_ERROR;
        let status = self.owned(hal, Wait::Reply, done, both).await?;
        if status & shmem::STATUS_ERROR != 0 {
            return Err(Fault::Channel.into());
        }
        Ok(header)
    }
    async fn owned<H: Sleep + Diag>(
        &self,
        hal: &H,
        what: Wait,
        bound: Bound,
        any: u32,
    ) -> Result<u32> {
        let look = || {
            let v = self.m.read(regs::CHANNEL);
            (v & any != 0).then_some(v)
        };
        match wait::until(hal, what, bound, look).await? {
            u32::MAX => Err(Error::Gone),
            v => Ok(v),
        }
    }
    // Hand the words that cover at most `room` bytes to `put`, and return
    // how many bytes of them count.
    fn fetch(&self, sent: Header, room: usize, mut put: impl FnMut(usize, u32)) -> Result<usize> {
        let header = self.m.read(regs::HEADER);
        let bytes = self.m.read(regs::LENGTH).saturating_sub(4) as usize;
        let status = self.m.read(regs::PAYLOAD);
        let fits = bytes >= 4 && bytes / 4 <= self.capacity();
        let n = bytes.min(4 * self.capacity()).saturating_sub(4).min(room);
        if fits {
            for i in 0..n.div_ceil(4) {
                put(i, self.m.read(regs::PAYLOAD.at(i + 1, 4)));
            }
        }
        // Any payload word can be all ones, also a refusal. The channel
        // status cannot.
        if self.m.read(regs::CHANNEL) == u32::MAX {
            return Err(Error::Gone);
        }
        if !fits || Header::unpack(header) != Some(sent) {
            return Err(Fault::Reply.into());
        }
        Refusal::check(status).map_err(Fault::Refused)?;
        Ok(n)
    }
}

/// An event from the processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Notice {
    /// Protocol, event number and kind.
    pub header: Header,
    /// Words written to the buffer.
    pub words: usize,
}
/// The channel in which the processor reports events.
#[derive(Debug)]
pub struct Inbox<M> {
    m: M,
    capacity: usize,
}
impl<M: Mmio> Inbox<M> {
    /// The shared memory of the events, `bytes` long.
    pub const fn new(m: M, bytes: usize) -> Self {
        let words = shmem::payload_words(bytes);
        Self {
            m,
            capacity: if words > 121 { 121 } else { words },
        }
    }
    /// Take the event after its channel rang, and give the memory back.
    /// `None` if there is none.
    // linux: rx_callback() in transports/mailbox.c, scmi_handle_notification,
    // shmem_clear_channel().
    pub fn take(&mut self, buf: &mut [u32]) -> Result<Option<Notice>> {
        let status = self.m.read(regs::CHANNEL);
        if status == u32::MAX {
            return Err(Error::Gone);
        }
        if status & shmem::STATUS_FREE != 0 {
            return Ok(None);
        }
        let header = self.m.read(regs::HEADER);
        let words = shmem::words(self.m.read(regs::LENGTH));
        let fits = words <= self.capacity;
        let n = if fits { words.min(buf.len()) } else { 0 };
        for (i, word) in buf[..n].iter_mut().enumerate() {
            *word = self.m.read(regs::PAYLOAD.at(i, 4));
        }
        if self.m.read(regs::CHANNEL) == u32::MAX {
            return Err(Error::Gone);
        }
        self.m.write(regs::CHANNEL, shmem::STATUS_FREE);
        match Header::unpack(header) {
            Some(header) if fits => Ok(Some(Notice { header, words: n })),
            _ => Err(Fault::Reply.into()),
        }
    }
}

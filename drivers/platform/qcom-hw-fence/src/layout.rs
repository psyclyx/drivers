//! Who uses the memory, and where everything is in it.
use crate::{Invalid, Result, Unsupported};
use hw::Bound;
use hw::time::ms;

/// One message (`struct msm_hw_fence_queue_payload`).
pub(crate) const PAYLOAD: usize = 64;
/// `struct msm_hw_fence_hfi_queue_table_header_v2`.
const TABLE_HEADER: usize = 64;
/// `struct msm_hw_fence_hfi_queue_header_v2`.
const QUEUE_HEADER: usize = 192;
/// `HW_FENCE_CTRL_QUEUE_ENTRIES`.
const CONTROL_ENTRIES: usize = 64;
/// A lock takes a cache line.
const LOCK: usize = 64;
/// `struct msm_hw_fence`.
pub(crate) const ENTRY: usize = 128;
/// `HW_FENCE_MAX_EVENTS` of 64 bytes. The SoCCP may log there.
const LOG: usize = 1000 * 64;
const PAGE: usize = 4096;
/// `MAX_CLIENT_QUEUE_MEM_SIZE`.
const CLIENT_MAX: usize = 0x10_0000;

/// Who takes part.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Client {
    /// The GPU's firmware.
    Gpu,
    /// A display controller path.
    Display(u8),
    /// The debug interface's. Memory is set aside for them, nothing more.
    Validation(u8),
    /// The camera's image processor.
    Ipe,
    /// Video.
    Vpu,
    /// The camera's front end.
    Ife,
}

impl Client {
    const fn kind(self) -> (usize, usize) {
        match self {
            Self::Gpu => (0, 0),
            Self::Display(i) => (1, i as usize),
            Self::Validation(i) => (2, i as usize),
            Self::Ipe => (3, 0),
            Self::Vpu => (4, 0),
            Self::Ife => (5, 0),
        }
    }

    /// linux: `hw_fence_clients_ipc_map_canoe`.
    pub(crate) const fn route(self) -> Route {
        let (id, signal, how) = match self {
            Self::Gpu => (4, 0, [true, false, false]),
            Self::Display(i) => (21, i as u32, [false, false, true]),
            Self::Validation(i) => (3, 21 + i as u32, [true, true, true]),
            Self::Ipe => (9, 0, [true, true, true]),
            Self::Vpu => (20, 0, [true, true, true]),
            Self::Ife => (12, 0, [false, false, true]),
        };
        Route {
            id,
            signal,
            queued: how[0],
            queued_late: how[1],
            rung_late: how[2],
        }
    }
}

/// How a client is told.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Route {
    /// Its number in the interrupt controller.
    pub(crate) id: u32,
    pub(crate) signal: u32,
    /// Through its receive queue (`update_rxq`).
    pub(crate) queued: bool,
    /// Also of a fence that was signalled before it asked
    /// (`signaled_update_rxq`).
    pub(crate) queued_late: bool,
    /// And interrupted for one (`signaled_send_ipc`).
    pub(crate) rung_late: bool,
}

/// One kind of client (`qcom,hw-fence-client-type-*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Share {
    /// How many there are.
    pub clients: u8,
    /// Whether they have a receive queue besides the transmit queue.
    pub receives: bool,
    /// Messages per queue.
    pub entries: u16,
    /// The hardware moves the write index itself. This side notes how far
    /// it has written in the watermark (`skip_txq_wr_idx`).
    pub watermark: bool,
}

impl Share {
    const fn queues(self) -> usize {
        1 + self.receives as usize
    }
    /// Bytes of one client's area.
    const fn bytes(self) -> usize {
        let headers = TABLE_HEADER + self.queues() * QUEUE_HEADER;
        (headers + self.queues() * self.entries as usize * PAYLOAD).next_multiple_of(PAGE)
    }
}

/// How long the SoCCP may take.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Until it has read the memory after a start
    /// (`HW_FENCE_SOCCP_INIT_TIMEOUT_MS`).
    pub boot: Bound,
    /// Until it has changed its power state
    /// (`HW_FENCE_SOCCP_POWER_VOTE_TIMEOUT_MS`).
    pub power: Bound,
}

/// What the device tree says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// `qcom,hw-fence-table-entries`.
    pub fences: u32,
    /// GPU, display, validation, IPE, VPU, IFE.
    pub shares: [Share; 6],
    /// How long to wait for answers.
    pub timeouts: Timeouts,
    /// How often to try a lock before the SoCCP counts as dead. It holds
    /// one for a few accesses.
    pub spins: u32,
}

impl Config {
    /// The SM8850's (`/soc/qcom,hw-fence`).
    pub const CANOE: Self = Self {
        fences: 0x2000,
        shares: [
            share(1, true, 0x320, false),
            share(6, true, 0x80, true),
            share(7, true, 0x320, false),
            share(1, true, 0x320, false),
            share(1, true, 0x320, false),
            share(1, false, 0x80, true),
        ],
        timeouts: Timeouts {
            boot: Bound::new(ms(200), ms(1)),
            power: Bound::new(ms(20), ms(1)),
        },
        spins: 1_000_000,
    };

    /// Bytes of shared memory.
    #[must_use]
    pub const fn bytes(&self) -> usize {
        (Layout::of(self).end + LOG).next_multiple_of(PAGE)
    }
}

const fn share(clients: u8, receives: bool, entries: u16, watermark: bool) -> Share {
    Share {
        clients,
        receives,
        entries,
        watermark,
    }
}

/// One queue. Offsets into the memory, sizes in bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Queue {
    pub(crate) header: usize,
    pub(crate) data: usize,
    pub(crate) bytes: usize,
    pub(crate) watermark: bool,
}

/// An area with a table header, one or two queue headers and as many queues.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Area {
    pub(crate) at: usize,
    pub(crate) len: usize,
    pub(crate) queues: usize,
    entries: usize,
    watermark: bool,
}

impl Area {
    /// linux: `init_hw_fences_queues()`
    pub(crate) const fn queue(&self, i: usize) -> Queue {
        let bytes = self.entries * PAYLOAD;
        let data = self.at + TABLE_HEADER + self.queues * QUEUE_HEADER;
        Queue {
            header: self.at + TABLE_HEADER + i * QUEUE_HEADER,
            data: data + i * bytes,
            bytes,
            watermark: self.watermark && i == 0,
        }
    }
    /// The table header, except the number of queues.
    pub(crate) const fn header(&self) -> [u32; 6] {
        let queues = self.queues as u32;
        let first = TABLE_HEADER as u32;
        [
            0,
            self.len as u32,
            first,
            QUEUE_HEADER as u32,
            queues,
            queues,
        ]
    }
}

/// Where everything is (`hw_fence_utils_reserve_mem()`).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Layout {
    pub(crate) shares: [Share; 6],
    pub(crate) fences: u32,
    locks: usize,
    table: usize,
    areas: usize,
    pub(crate) end: usize,
}

const CONTROL: usize = TABLE_HEADER + 2 * QUEUE_HEADER + 2 * CONTROL_ENTRIES * PAYLOAD;

impl Layout {
    pub(crate) const fn of(cfg: &Config) -> Self {
        let shares = cfg.shares;
        // Up to the last kind that receives, `rxq_clients_num`.
        let (mut all, mut locked, mut bytes) = (0, 0, 0);
        let mut i = 0;
        while i < shares.len() {
            all += shares[i].clients as usize;
            if shares[i].receives {
                locked = all;
            }
            bytes += shares[i].clients as usize * shares[i].bytes();
            i += 1;
        }
        let table = CONTROL + locked * LOCK;
        let areas = (table + cfg.fences as usize * ENTRY).next_multiple_of(PAGE);
        Self {
            shares,
            fences: cfg.fences,
            locks: CONTROL,
            table,
            areas,
            end: areas + bytes,
        }
    }

    /// What `hw_fence_utils_parse_dt_props()` refuses, and more clients or
    /// fences than a mask or a handle has bits for.
    pub(crate) fn check(cfg: &Config) -> Result<Self> {
        let clients: usize = cfg.shares.iter().map(|s| usize::from(s.clients)).sum();
        let sane = |s: &Share| s.entries > 1 && s.bytes() <= CLIENT_MAX;
        let ok = (1..=0x1_0000).contains(&cfg.fences)
            && clients < 64
            && cfg.shares.iter().all(sane)
            // A signal has a number below 32.
            && cfg.shares[1].clients <= 32
            && [0, 3, 4, 5].iter().all(|i| cfg.shares[*i].clients <= 1);
        if ok {
            Ok(Self::of(cfg))
        } else {
            Err(Invalid::Config.into())
        }
    }

    /// The client's number in masks and messages. 0 is the control queue.
    pub(crate) fn number(&self, client: Client) -> Result<u32> {
        let (kind, i) = client.kind();
        if i >= usize::from(self.shares[kind].clients) {
            return Err(Invalid::Client.into());
        }
        let before = &self.shares[..kind];
        let before: usize = before.iter().map(|s| usize::from(s.clients)).sum();
        Ok((1 + before + i) as u32)
    }

    /// The client with that number.
    pub(crate) fn client(&self, number: u32) -> Option<Client> {
        self.clients()
            .find(|c| self.number(*c).ok() == Some(number))
    }

    pub(crate) fn clients(&self) -> impl Iterator<Item = Client> + use<> {
        let shares = self.shares;
        (0..6u8).flat_map(move |kind| {
            (0..shares[usize::from(kind)].clients).map(move |i| match kind {
                0 => Client::Gpu,
                1 => Client::Display(i),
                2 => Client::Validation(i),
                3 => Client::Ipe,
                4 => Client::Vpu,
                _ => Client::Ife,
            })
        })
    }

    pub(crate) const fn control() -> Area {
        Area {
            at: 0,
            len: CONTROL,
            queues: 2,
            entries: CONTROL_ENTRIES,
            watermark: false,
        }
    }

    pub(crate) fn area(&self, client: Client) -> Result<Area> {
        self.number(client)?;
        let (kind, i) = client.kind();
        let share = &self.shares[kind];
        let each = |s: &Share| usize::from(s.clients) * s.bytes();
        let before: usize = self.shares[..kind].iter().map(each).sum();
        Ok(Area {
            at: self.areas + before + i * share.bytes(),
            len: share.bytes(),
            queues: share.queues(),
            entries: usize::from(share.entries),
            watermark: share.watermark,
        })
    }

    /// The lock of a client's receive queue.
    pub(crate) const fn lock(&self, number: u32) -> usize {
        self.locks + (number as usize - 1) * LOCK
    }

    pub(crate) fn locks(&self) -> impl Iterator<Item = usize> + use<> {
        (self.locks..self.table).step_by(LOCK)
    }

    pub(crate) const fn entry(&self, index: u32) -> usize {
        self.table + index as usize * ENTRY
    }

    /// linux: `_calculate_hash()`
    pub(crate) const fn first(&self, context: u64, seqno: u64) -> u32 {
        let odd = context.wrapping_add(context.wrapping_sub(1));
        let hash = seqno
            .wrapping_mul(4969)
            .wrapping_mul(odd)
            .wrapping_add(context.wrapping_mul(907));
        (hash % self.fences as u64) as u32
    }
}

/// Refuse the debug interface's clients.
pub(crate) fn supported(client: Client) -> Result<()> {
    if matches!(client, Client::Validation(_)) {
        return Err(Unsupported::Validation.into());
    }
    Ok(())
}

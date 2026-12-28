//! Command-plane memory initialization and updates. linux: ipa_mem_setup,
//! ipa_table_setup, ipa_table_hash_flush and ipa_table_reset.
use crate::{
    Area, Commands, Controller, Invalid, Result, State,
    command::memory,
    error::wire,
    memory::TABLES,
    regs::{FILT_ROUT_HASH_FLUSH, v5},
    row::Version,
};
use hw::{BusAddr, DmaBuffer, Hal, Mmio, lifecycle::enter};
use ipa::{
    Command, Table,
    command::{Init, Pipeline, Region, Write},
    rule::{self, Pointer, Rule},
};
/// Clear route and filter caches in both IP families on IPA 4.11.
pub const fn flush() -> Command {
    flush_for(Version::V4_11)
}
/// Clear route and filter caches. IPA 5.5 has one cache for both families.
pub const fn flush_for(version: Version) -> Command {
    let (reg, bits) = match version {
        Version::V4_11 => (FILT_ROUT_HASH_FLUSH, 0x1111),
        Version::V5_5 => (v5::FILT_ROUT_CACHE_FLUSH, v5::FLUSH),
    };
    Command::Register(Write {
        offset: reg.offset as u32,
        value: bits,
        mask: bits,
        pipeline: Pipeline::HPS,
    })
}
/// One pointer to an ordered rule list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Key {
    /// Classifier and family.
    pub table: Table,
    /// Select hashable table.
    pub hashed: bool,
    /// Physical endpoint for filter, route table ID otherwise.
    pub index: u8,
}

impl Key {
    /// Corresponding SRAM region.
    pub const fn area(self) -> Area {
        if self.hashed {
            Area::Hashed(self.table)
        } else {
            Area::Plain(self.table)
        }
    }
    /// Byte position in the table. Filter entries are densely packed
    /// following the endpoint bitmap.
    pub fn offset(self, mask: u32, routes: u8) -> Result<u16> {
        match self.table {
            Table::Filter(_) => rule::filter_offset(mask, self.index)
                .map(|n| n as u16)
                .ok_or(Invalid::Table.into()),
            Table::Route(_) if self.index < routes && routes <= 32 => Ok(u16::from(self.index) * 8),
            Table::Route(_) => Err(Invalid::Table.into()),
        }
    }
}
/// External rule memory. Keep the list pinned until the pointer has
/// been withdrawn, the hash cache invalidated and the pipeline drained.
#[derive(Debug)]
pub struct List<D> {
    version: Version,
    table: Table,
    buffer: D,
    bytes: usize,
}
impl<D: DmaBuffer> List<D> {
    /// Validate and encode the complete list in caller-provided temporary
    /// storage, then publish it to aligned system memory.
    pub fn build(table: Table, rules: &[Rule<'_>], scratch: &mut [u8], buffer: D) -> Result<Self> {
        let n = rule::list(table, rules, scratch).map_err(wire)?;
        Self::publish(Version::V4_11, table, &scratch[..n], buffer)
    }
    /// [`Self::build`] with the IPA 5.5 rule header.
    pub fn build_v5(
        table: Table,
        rules: &[rule::v5::Rule<'_>],
        scratch: &mut [u8],
        buffer: D,
    ) -> Result<Self> {
        let n = rule::v5::list(table, rules, scratch).map_err(wire)?;
        Self::publish(Version::V5_5, table, &scratch[..n], buffer)
    }
    pub(crate) fn publish(
        version: Version,
        table: Table,
        encoded: &[u8],
        mut buffer: D,
    ) -> Result<Self> {
        let bytes = encoded.len();
        let total = bytes
            .checked_next_multiple_of(rule::BLOCK)
            .ok_or(Invalid::Capacity)?;
        if buffer.len() < total
            || !buffer.bus_addr().is_aligned(rule::BLOCK as u64)
            || buffer.bus_addr().0.checked_add(total as u64).is_none()
        {
            return Err(Invalid::Buffer.into());
        }
        buffer.write_bytes(0, encoded);
        buffer.zero(bytes, total - bytes);
        buffer.sync_for_device(0, total);
        Ok(Self {
            version,
            table,
            buffer,
            bytes,
        })
    }
    /// Hardware table and family.
    pub const fn table(&self) -> Table {
        self.table
    }
    /// System pointer for the table header.
    pub fn pointer(&self) -> Pointer {
        Pointer::System(self.buffer.bus_addr())
    }
    /// Rule bytes including the terminator and excluding alignment padding.
    pub const fn bytes(&self) -> usize {
        self.bytes
    }
    /// Recover the mapping after all hardware references have retired.
    pub fn into_buffers(self) -> D {
        self.buffer
    }
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    pub(crate) fn check_command<G: Mmio, D: DmaBuffer>(
        &self,
        c: &Commands<'_, G, D>,
    ) -> Result<()> {
        if !matches!(
            self.state,
            State::Prepared | State::Initializing | State::Ready | State::Running | State::Quiesced
        ) {
            return Err(Invalid::State.into());
        }
        if c.channel() != self.config.pipe(self.config.command)?.channel
            || c.queue().state() != qcom_gsi::QueueState::Running
        {
            return Err(Invalid::Channel.into());
        }
        if c.pending() || self.drain.is_some() {
            return Err(Invalid::Busy.into());
        }
        self.alive()
    }
    /// Memory needed by [`Commands`] for local setup and table resets.
    pub fn scratch_size(&self) -> Result<usize> {
        let l = self.config.layout;
        let mut n = usize::from(l.headers()?.size).max(8 + 8 * usize::from(l.routes()?));
        for p in l.partitions {
            if matches!(
                p.area,
                Area::ApContexts
                    | Area::ModemContexts
                    | Area::Modem
                    | Area::Plain(Table::Filter(_))
            ) {
                n = n.max(usize::from(p.size));
            }
        }
        Ok(n)
    }
    fn target(&self, area: Area, system: BusAddr, size: u16) -> Result<Region> {
        Ok(Region {
            system,
            local: self.local(area, 0, size)?,
            size,
        })
    }
    fn root(&self, area: Area, system: BusAddr) -> Result<Region> {
        self.target(area, system, self.config.layout.get(area)?.size)
    }
    async fn clear_local<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
    ) -> Result<()> {
        let zero = self.scratch_size()?;
        let system = c.stage(zero, |d| d.zero(0, zero))?;
        let mut cmds = [Command::barrier(Pipeline::HPS); 4];
        let headers = self.config.layout.headers()?;
        cmds[0] = Command::LocalHeader(Region {
            system,
            local: headers
                .address(self.hardware()?.base, 0, headers.size)
                .ok_or(Invalid::Geometry)?,
            size: headers.size,
        });
        let mut n = 1;
        for area in [Area::ModemContexts, Area::ApContexts, Area::Modem] {
            if self.config.layout.find(area).is_some() {
                cmds[n] = memory(self.root(area, system)?, Pipeline::HPS);
                n += 1;
            }
        }
        c.execute(h, self.config.timeouts.transfer, &cmds[..n])
            .await?;
        self.m.write(
            self.row().LOCAL_PKT_PROC_CNTXT,
            u32::from(self.local(Area::ModemContexts, 0, 1)?),
        );
        Ok(())
    }
    async fn setup_lists<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
    ) -> Result<()> {
        let mask = self.config.filtered();
        let routes = usize::from(self.config.layout.routes()?);
        let n = mask.count_ones() as usize;
        let empty = c.empty().encode().map_err(wire)?;
        let count = routes.max(n);
        let bitmap = match self.version {
            Version::V4_11 => u64::from(mask) << 1,
            Version::V5_5 => rule::v5::bitmap(mask),
        };
        let base = c.stage(8 + 8 * count, |d| {
            d.write_u64_le(0, bitmap);
            for i in 1..=count {
                d.write_u64_le(i * 8, empty);
            }
        })?;
        let mut cmds = [Command::barrier(Pipeline::HPS); 4];
        for (i, table) in TABLES.into_iter().enumerate() {
            let (addr, size) = match table {
                Table::Route(_) => (base.offset(8), (8 * routes) as u16),
                Table::Filter(_) => (base, (8 + 8 * n) as u16),
            };
            cmds[i] = Command::Table(Init {
                table,
                hash: self.target(Area::Hashed(table), addr, size)?,
                plain: self.target(Area::Plain(table), addr, size)?,
            });
        }
        c.execute(h, self.config.timeouts.transfer, &cmds).await?;
        let used = (8 + 8 * n) as u16;
        let total = self
            .config
            .layout
            .get(Area::Plain(Table::Filter(ipa::Ip::V4)))?
            .size;
        if total == used {
            return Ok(());
        }
        let size = total - used;
        let system = c.stage(size as usize, |d| d.zero(0, size as usize))?;
        let mut i = 0;
        for table in [Table::Filter(ipa::Ip::V4), Table::Filter(ipa::Ip::V6)] {
            for area in [Area::Plain(table), Area::Hashed(table)] {
                cmds[i] = memory(
                    Region {
                        system,
                        size,
                        local: self.local(area, used, size)?,
                    },
                    Pipeline::HPS,
                );
                i += 1;
            }
        }
        c.execute(h, self.config.timeouts.transfer, &cmds).await
    }
    /// Initialize header and context memory, modem scratch and all eight
    /// routing and filter arrays. Only the command channel should be active.
    /// If a wait is interrupted, finish or reset that transaction first,
    /// then repeat this idempotent operation with the same command buffers.
    pub async fn initialize<G: Mmio, D: DmaBuffer>(
        &mut self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
    ) -> Result<()> {
        if !matches!(self.state, State::Prepared | State::Initializing) {
            return Err(Invalid::State.into());
        }
        self.check_command(c)?;
        if c.capacity() < self.scratch_size()? {
            return Err(Invalid::Capacity.into());
        }
        enter(h, &mut self.state, State::Initializing);
        self.clear_local(h, c).await?;
        self.setup_lists(h, c).await?;
        self.check_guards()?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Copy bytes into one named region without touching adjacent guards.
    /// Use [`Self::set_pointer`] for live classifier updates.
    pub async fn write<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        area: Area,
        at: u16,
        data: &[u8],
    ) -> Result<()> {
        self.check_command(c)?;
        let n = u16::try_from(data.len()).map_err(|_| Invalid::Capacity)?;
        let local = self.local(area, at, n)?;
        c.submit_write(h, local, data, Pipeline::FULL)?;
        c.finish(h, self.config.timeouts.transfer).await
    }
    /// Fetch one named region into command scratch. Use
    /// [`Commands::readback`] after completion.
    pub async fn read<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        area: Area,
        at: u16,
        size: u16,
        clear: bool,
    ) -> Result<()> {
        self.check_command(c)?;
        let local = self.local(area, at, size)?;
        c.submit_read(h, local, size, clear, Pipeline::FULL)?;
        c.finish(h, self.config.timeouts.transfer).await
    }
    /// Switch a single table to a prepared system or local list. Pass
    /// `None` to install the persistent empty list. The caller retains both
    /// mappings through a subsequent tagged pipeline drain.
    pub async fn set_pointer<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        key: Key,
        pointer: Option<Pointer>,
    ) -> Result<()> {
        self.check_command(c)?;
        let offset = key.offset(self.config.filtered(), self.config.layout.routes()?)?;
        let local = self.local(key.area(), offset, 8)?;
        let value = pointer
            .unwrap_or_else(|| c.empty())
            .encode()
            .map_err(wire)?;
        let system = c.stage(8, |d| d.write_u64_le(0, value))?;
        let commands = [
            memory(
                Region {
                    system,
                    local,
                    size: 8,
                },
                Pipeline::FULL,
            ),
            flush_for(self.version),
        ];
        c.execute(h, self.config.timeouts.transfer, &commands).await
    }
    /// Install a typed external list. The caller retains ownership.
    pub async fn install<G: Mmio, D: DmaBuffer, B: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        key: Key,
        list: &List<B>,
    ) -> Result<()> {
        if list.table() != key.table || list.version != self.version {
            return Err(Invalid::Table.into());
        }
        self.set_pointer(h, c, key, Some(list.pointer())).await
    }
    /// Clear only the specified execution environment's filters and, when
    /// requested, the reserved modem routes. Caller first halts its producers.
    pub async fn reset_tables<G: Mmio, D: DmaBuffer>(
        &self,
        h: &impl Hal,
        c: &mut Commands<'_, G, D>,
        ee: u8,
        modem_routes: bool,
    ) -> Result<()> {
        self.check_command(c)?;
        for p in self
            .config
            .pipes
            .iter()
            .filter(|p| p.filter && p.ee() == ee)
        {
            let cmds = self.clear_roots(c, Some(p.id))?;
            c.execute(h, self.config.timeouts.transfer, &cmds).await?;
        }
        if modem_routes && self.config.layout.modem_routes != 0 {
            let cmds = self.clear_roots(c, None)?;
            c.execute(h, self.config.timeouts.transfer, &cmds).await?;
        }
        c.execute(h, self.config.timeouts.transfer, &[flush_for(self.version)])
            .await
    }
    // A single cancellable batch updates both hash modes and both IP
    // versions of one producer or the entire reserved route prefix.
    pub(crate) fn clear_roots<G: Mmio, D: DmaBuffer>(
        &self,
        c: &mut Commands<'_, G, D>,
        filter: Option<u8>,
    ) -> Result<[Command; 4]> {
        let (at, size) = if let Some(id) = filter {
            let at = rule::filter_offset(self.config.filtered(), id).ok_or(Invalid::Table)?;
            (at as u16, 8)
        } else {
            (0, u16::from(self.config.layout.modem_routes) * 8)
        };
        let empty = c.empty().encode().map_err(wire)?;
        let system = c.stage(size as usize, |d| {
            for i in (0..size as usize).step_by(8) {
                d.write_u64_le(i, empty);
            }
        })?;
        let mut cmds = [Command::barrier(Pipeline::HPS); 4];
        let mut n = 0;
        for table in TABLES {
            if matches!(table, Table::Filter(_)) == filter.is_some() {
                for area in [Area::Plain(table), Area::Hashed(table)] {
                    let local = self.local(area, at, size)?;
                    cmds[n] = memory(
                        Region {
                            system,
                            local,
                            size,
                        },
                        Pipeline::FULL,
                    );
                    n += 1;
                }
            }
        }
        Ok(cmds)
    }
}

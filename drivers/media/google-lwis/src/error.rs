//! Register, program, DMA and interrupt failures.
hw::errors! {
    /// Observation of a programmed condition.
    pub enum Wait{
        /// Poll one register for an I/O entry.
        Poll(usize)=>"LWIS poll at entry {}",
        /// Frame or abort completion across all selected CSIS core paths.
        Capture=>"LWIS CSIS completion",
        /// Image, statistics and command DMA completion.
        Processing=>"LWIS processing completion",
    }
    /// Invalid descriptor, state or operation.
    pub enum Invalid{
        /// Invalid register block.
        Block(usize)=>"invalid LWIS register block {}",
        /// Unaligned or out-of-bounds offset.
        Offset(usize)=>"invalid LWIS offset {:#x}",
        /// A subword would cross a native word.
        Width=>"invalid LWIS access width",
        /// Attempt to mutate a probe or managed interrupt register.
        Reserved(usize)=>"LWIS register {:#x} is reserved",
        /// Read-only register block.
        ReadOnly(u8)=>"read-only LWIS register block {}",
        /// Invalid register batch size or range.
        Batch=>"invalid LWIS register batch",
        /// The caller's read descriptors or byte buffer are too small.
        Results=>"insufficient LWIS result storage",
        /// Zero polling cadence or excessive wait.
        Interval=>"invalid LWIS timing",
        /// An event-context program could sleep or exceed the requested budget.
        Context=>"invalid LWIS event-context program",
        /// No such enrolled DMA buffer.
        Buffer(usize)=>"invalid LWIS buffer {}",
        /// Invalid range or address overflow.
        Span=>"invalid LWIS DMA span",
        /// Device/CPU ownership or access mismatch.
        Ownership=>"invalid LWIS buffer ownership",
        /// Invalid register specification, event mapping or cascade.
        Bank(usize)=>"invalid LWIS IRQ bank {}",
        /// No such event or event assigned twice.
        Event(u32)=>"invalid LWIS hardware event {:#x}",
        /// Insufficient bank state or snapshot space.
        Storage=>"insufficient LWIS IRQ storage",
        /// Invalid lifecycle transition.
        State=>"invalid LWIS state",
        /// Active subscriptions remain.
        Busy=>"LWIS subscriptions are active",
        /// Missing, repeated or asymmetric power sequence.
        Sequence(usize)=>"invalid LWIS power sequence {}",
        /// A resource is out of range or ambiguous.
        Resource(usize)=>"invalid LWIS power resource {}",
        /// Client is out of range or has no vote to release.
        Client(u8)=>"invalid LWIS power client {}",
        /// A previous hardware request must be reconciled first.
        Pending=>"LWIS platform request in progress",
        /// Invalid or unavailable throughput or bandwidth vote.
        Vote=>"invalid LWIS performance request",
        /// Clock index outside the device's table.
        Clock(usize)=>"invalid LWIS clock {}",
        /// Empty, oversized, duplicate or unsorted cache partition table.
        Partitions=>"invalid LWIS cache partitions",
        /// Zero request or no matching free partition.
        Allocation(u64)=>"cannot reserve {} bytes of LWIS cache",
        /// Cache handle mismatch or generation wrap.
        Lease=>"invalid LWIS cache lease",
        /// Unsupported channel combination or path selection.
        Paths=>"invalid LWIS CSIS paths",
        /// The trigger would alias a supplied pointer or lacks a write.
        Trigger=>"invalid LWIS trigger program",
        /// Inconsistent processing stage, path or completion set.
        Pipeline=>"invalid LWIS processing operation",
        /// Command buffer or indirect address patches are inconsistent.
        Packet=>"invalid LWIS command packet",
    }
    /// Unsupported hardware features.
    pub enum Unsupported{
        /// A guard did not match the requested identity bits.
        Identity{block:usize,value:u64}=>"LWIS block {block} identity {value:#x}",
    }
    /// Device readback failures.
    pub enum Fault{
        /// A read assertion failed.
        Assertion{entry:usize,value:u64}=>"LWIS assertion {entry} returned {value:#x}",
        /// An IRQ mask change did not latch.
        Mask{bank:usize,value:u64}=>"LWIS mask {bank} returned {value:#x}",
        /// A power resource failed during transition.
        Resource{index:usize,kind:hw::Kind}=>"LWIS power resource {index} failed with {kind:?}",
        /// Initial power-up and unwind both failed.
        Rollback{initial:hw::Kind,release:hw::Kind}=>"LWIS power failed with {initial:?}, release failed with {release:?}",
        /// A clock provider failed.
        Clock(hw::Kind)=>"LWIS clock request failed with {:?}",
        /// A client requiring an exact clock saw a rounded or shared rate.
        ClockRate{requested:u32,actual:u64}=>"LWIS requested {requested} Hz and observed {actual} Hz",
        /// A throughput or bandwidth provider failed.
        Vote(hw::Kind)=>"LWIS performance request failed with {:?}",
        /// The system cache service failed.
        Cache(hw::Kind)=>"LWIS cache request failed with {:?}",
        /// Failed processing bank, fault bits and ambiguous terminal bits.
        Processing{bank:usize,causes:u32,lost:u32}=>"LWIS processing bank {bank}, causes {causes:#x}, ambiguous events {lost:#x}",
        /// A writer still has an enabled context or DMA gate.
        CaptureGate{offset:usize,value:u64}=>"LWIS capture gate {offset:#x} remained {value:#x}",
        /// Failed channel bitmap and shared elastic-buffer condition.
        Capture{channels:u32,full:bool}=>"LWIS CSIS fault in {channels:#x}, elastic buffer full {full}",
    }
}

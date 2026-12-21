//! One synthetic PBM directory with paged notifications.
use crate::{Engine, Events, refuse};
use qmi::{
    Header, Message, ServiceError, ServiceResult, code,
    packed::Sequence,
    pbm::{self, records as r},
    radio::{Empty, Method, Octets, Wide},
};
use std::collections::BTreeMap;

type Store = BTreeMap<u16, Vec<u8>>;
type Labels = BTreeMap<u8, Vec<u8>>;
/// Card directory fixture. Tests can change capacity, readiness, packet
/// boundaries and the sequence origin independently.
pub struct Phonebook {
    records: Store,
    groups: Labels,
    labels: Labels,
    subscription: Option<u8>,
    /// One supported phonebook.
    pub book: pbm::Phonebook,
    /// Largest one-based record index.
    pub capacity: u16,
    /// Current PBM status code.
    pub status: u8,
    /// Accepted event registrations.
    pub mask: u32,
    /// Rows per indication. Zero selects one row per packet.
    pub rows: u8,
    /// Sequence of the first packet of a read.
    pub sequence: u16,
    /// Synthetic device entries for directory queries.
    pub entries: Vec<Vec<u8>>,
}
impl Default for Phonebook {
    fn default() -> Self {
        Self {
            records: Store::new(),
            groups: Labels::new(),
            labels: Labels::new(),
            subscription: None,
            book: pbm::Phonebook {
                session: 0,
                kind: 1,
            },
            capacity: 32,
            status: 0,
            mask: 0,
            rows: 1,
            sequence: 1,
            entries: Vec::new(),
        }
    }
}
fn record(id: u16, payload: &[u8]) -> ServiceResult<r::Write<'_>> {
    let mut value = r::WriteRecord.request(Message {
        header: Header::request(1, r::WriteRecord::ID),
        payload,
    })?;
    value.entry.record.id = id;
    Ok(value)
}
fn labels(map: &Labels) -> ServiceResult<Vec<r::Label<'_>>> {
    map.iter()
        .map(|(&id, bytes)| {
            Ok(r::Label {
                id,
                name: r::Name::new(bytes).ok_or(ServiceError::Value(1))?,
            })
        })
        .collect()
}
impl Phonebook {
    fn capacity(&self) -> pbm::Capacity {
        pbm::Capacity {
            kind: self.book.kind,
            used: self.records.len() as u16,
            max: self.capacity,
            number: 255,
            name: 254,
        }
    }
    fn next(&self, start: u16, free: bool) -> Option<u16> {
        (1..=self.capacity).find(|&i| i > start && self.records.contains_key(&i) != free)
    }
    fn notify(&self, events: &mut Events, operation: u8, id: u16) -> ServiceResult<()> {
        if self.mask & r::CHANGES != 0 {
            events.post(
                r::Changed,
                r::Update {
                    change: r::Change {
                        phonebook: self.book,
                        operation,
                        id,
                    },
                },
            )?;
        }
        Ok(())
    }
    fn rows(&self, events: &mut Events, span: r::Span) -> ServiceResult<u16> {
        let selected = self
            .records
            .range(span.first..=span.last)
            .map(|(&id, bytes)| record(id, bytes))
            .collect::<ServiceResult<Vec<_>>>()?;
        for (i, chunk) in selected.chunks(usize::from(self.rows.max(1))).enumerate() {
            let mut records = Vec::new();
            let mut names = Vec::new();
            let mut numbers = Vec::new();
            let mut groups = Vec::new();
            let mut emails = Vec::new();
            for row in chunk {
                let id = row.entry.record.id;
                records.push(row.entry.record);
                if let Some(name) = row.second {
                    names.push(r::Alias { id, name });
                }
                if let Some(entries) = row.numbers {
                    numbers.push(r::Numbers { id, entries });
                }
                if let Some(g) = row.groups {
                    groups.push(r::Groups { id, groups: g });
                }
                if let Some(addresses) = row.emails {
                    emails.push(r::Emails { id, addresses });
                }
            }
            let batch = r::Batch {
                sequence: self.sequence.wrapping_add(i as u16),
                phonebook: self.book,
                records: Sequence::new(&records),
            };
            events.post(
                r::Records,
                r::Rows {
                    batch,
                    names: (!names.is_empty()).then(|| Sequence::new(&names)),
                    numbers: (!numbers.is_empty()).then(|| Sequence::new(&numbers)),
                    groups: (!groups.is_empty()).then(|| Sequence::new(&groups)),
                    emails: (!emails.is_empty()).then(|| Sequence::new(&emails)),
                    visibility: None,
                },
            )?;
        }
        Ok(selected.len() as u16)
    }
    fn edit(
        &mut self,
        group: bool,
        mut v: r::Edit<'_>,
        events: &mut Events,
    ) -> ServiceResult<Option<r::LabelId>> {
        if self.book.session != v.session {
            return Ok(None);
        }
        let (store, flag) = if group {
            (&mut self.groups, r::GROUPS)
        } else {
            v.operation = v.operation.checked_add(1).ok_or(ServiceError::Value(1))?;
            (&mut self.labels, r::LABELS)
        };
        if v.operation == 1 && v.label.id == 0 {
            let Some(id) = (1..=u8::MAX).find(|i| !store.contains_key(i)) else {
                return Ok(None);
            };
            v.label.id = id;
        }
        let id = v.label.id;
        let occupied = store.contains_key(&id);
        match v.operation {
            1 if !occupied => {
                store.insert(id, v.label.name.bytes().to_vec());
            }
            2 if occupied => {
                store.insert(id, v.label.name.bytes().to_vec());
            }
            3 if occupied => {
                store.remove(&id);
            }
            _ => return Ok(None),
        }
        if self.mask & flag != 0 {
            let data = r::LabelEvent {
                edit: v,
                extended: None,
            };
            if group {
                events.post(r::GroupChanged, data)?;
            } else {
                events.post(r::LabelChanged, data)?;
            }
        }
        Ok(Some(r::LabelId {
            session: v.session,
            id,
        }))
    }
    fn catalog(
        &self,
        map: &Labels,
        request: Header,
        dst: &mut [u8],
        group: bool,
    ) -> ServiceResult<usize> {
        let list = labels(map)?;
        let sessions = [r::Catalog {
            session: self.book.session,
            labels: Sequence::new(&list),
        }];
        let data = r::Catalogs {
            sessions: Some(Sequence::new(&sessions)),
        };
        if group {
            r::GetGroups.success(dst, request, data)
        } else {
            r::GetLabels.success(dst, request, data)
        }
    }
}
impl Engine for Phonebook {
    type Client = qcom_modem::Phonebook;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        events: &mut Events,
    ) -> ServiceResult<usize> {
        let capacity;
        let books;
        let entries: Vec<_>;
        let mut ids = Vec::new();
        if msg.header.id == r::GetGroups::ID {
            r::GetGroups.request(msg)?;
            return self.catalog(&self.groups, msg.header, dst, true);
        }
        if msg.header.id == r::GetLabels::ID {
            r::GetLabels.request(msg)?;
            return self.catalog(&self.labels, msg.header, dst, false);
        }
        exchange!(msg, dst;
            pbm::Register => |v| {
                self.mask = v.mask;
                pbm::Registered {
                    mask: Some(self.mask),
                }
            },
            pbm::GetCapabilities => |v| {
                if v.phonebook != self.book {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                pbm::Capabilities {
                    basic: Some(pbm::Basic {
                        session: self.book.session,
                        capacity: self.capacity(),
                    }),
                    ..Default::default()
                }
            },
            pbm::GetAll => |_| {
                capacity = [self.capacity()];
                books = [pbm::Books {
                    session: self.book.session,
                    books: Sequence::new(&capacity),
                }];
                pbm::All {
                    books: Some(Sequence::new(&books)),
                    ..Default::default()
                }
            },
            pbm::GetEmergency => |_| {
                entries = self.entries.iter().map(|v| Octets(v.as_slice())).collect();
                pbm::Emergency {
                    fixed: Some(Sequence::new(&entries)),
                    ..Default::default()
                }
            },
            r::Read => |v| {
                if v.span.phonebook != self.book || v.span.first > v.span.last {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                if self.status != 0 {
                    return refuse(dst, msg.header, code::INCOMPATIBLE_STATE);
                }
                r::Count {
                    count: Some(self.rows(events, v.span)?),
                }
            },
            r::WriteRecord => |v| {
                if v.entry.phonebook != self.book || v.entry.record.id > self.capacity {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                if self.status != 0 {
                    return refuse(dst, msg.header, code::INCOMPATIBLE_STATE);
                }
                let id = if v.entry.record.id == 0 {
                    let Some(free) = self.next(0, true) else {
                        return refuse(dst, msg.header, code::NO_MEMORY);
                    };
                    free
                } else {
                    v.entry.record.id
                };
                let old = self.records.insert(id, msg.payload.to_vec());
                self.notify(events, if old.is_some() { 2 } else { 1 }, id)?;
                r::Identifier { id: Some(id) }
            },
            r::Delete => |v| {
                if self.status != 0 {
                    return refuse(dst, msg.header, code::INCOMPATIBLE_STATE);
                }
                if v.key.phonebook != self.book || self.records.remove(&v.key.id).is_none() {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                self.notify(events, 3, v.key.id)?;
                r::Identifier { id: Some(v.key.id) }
            },
            r::Find => |v| {
                if v.phonebook != self.book {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                for (&id, bytes) in &self.records {
                    let row = record(id, bytes)?.entry.record;
                    if v.number.is_none_or(|n| n.0 == row.number.digits.0)
                        && v.name.is_none_or(|name| name == row.name)
                    {
                        ids.push(id);
                    }
                }
                r::Matches {
                    ids: Some(Wide(Sequence::new(&ids))),
                }
            },
            r::GetState => |v| {
                if v.phonebook != self.book {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                r::State {
                    status: Some(r::Status {
                        phonebook: self.book,
                        value: self.status,
                    }),
                }
            },
            r::Next => |v| {
                if v.key.phonebook != self.book {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                r::Identifier {
                    id: self.next(v.key.id, false),
                }
            },
            r::NextFree => |v| {
                if v.key.phonebook != self.book {
                    return refuse(dst, msg.header, code::INVALID_ID);
                }
                r::Identifier {
                    id: self.next(v.key.id, true),
                }
            },
            r::SetGroup => |v| {
                let Some(label) = self.edit(true, v.edit, events)? else {
                    return refuse(dst, msg.header, code::INVALID_ID);
                };
                r::Edited { label: Some(label) }
            },
            r::SetLabel => |v| {
                let Some(edit) = v.edit else {
                    return refuse(dst, msg.header, code::MALFORMED_MSG);
                };
                let Some(label) = self.edit(false, edit, events)? else {
                    return refuse(dst, msg.header, code::INVALID_ID);
                };
                r::Edited { label: Some(label) }
            },
            r::Bind => |v| {
                self.subscription = v.subscription;
                self.mask = 0;
                Empty
            },
            r::GetSubscription => |_| r::Subscription {
                subscription: self.subscription,
            },
        )
    }
}

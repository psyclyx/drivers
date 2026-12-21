//! Keep the tag, field type and meaning together. A complete datagram is
//! first checked for duplicate or unsupported mandatory tags. One more
//! pass decodes all recognized fields irrespective of wire order.

macro_rules! structure {
    ($(#[$attr:meta])* $name:ident $(<$lt:lifetime>)? {
        $($field:ident : $ty:ty => $doc:literal),+ $(,)?
    }) => {
        $(#[$attr])*
        #[derive(Clone,Copy)]
        pub struct $name $(<$lt>)? {
            $(#[doc=$doc] pub $field:$ty,)+
        }
        impl<'a> $crate::packed::Element<'a> for $name $(<$lt>)? {
            fn read(r:&mut $crate::packed::Reader<'a>) -> $crate::ServiceResult<Self> {
                Ok(Self { $($field:<$ty as $crate::packed::Element>::read(r)?,)+ })
            }
            fn write(&self,w:&mut $crate::packed::Writer<'_>)->$crate::ServiceResult<()> {
                $( $crate::packed::Element::write(&self.$field,w)?; )+
                Ok(())
            }
        }
    };
}
pub(crate) use structure;

macro_rules! fields {
    ($(#[$attr:meta])* $name:ident $(<$lt:lifetime>)? {
        required { $($key:literal $needed:ident : $value:ty => $reqdoc:literal),* $(,)? }
        optional { $($tag:literal $field:ident : $ty:ty => $doc:literal),* $(,)? }
    }) => {
        $(#[$attr])*
        #[derive(Clone,Copy)]
        pub struct $name $(<$lt>)? {
            $(#[doc=$reqdoc] pub $needed:$value,)*
            $(#[doc=$doc] pub $field:Option<$ty>,)*
        }
        impl<'a> $crate::radio::Fields<'a> for $name $(<$lt>)? {
            fn read(m:$crate::Message<'a>, extra:&[u8]) -> $crate::ServiceResult<Self>{
                m.validate(extra,&[$($key,)*$($tag,)*])?;
                $(let mut $needed=None;)*
                $(let mut $field=None;)*
                for tlv in m.tlvs(){
                    let tlv=tlv?;
                    match tlv.tag {
                        $($key => $needed=Some($crate::packed::read(tlv.value,$key)?),)*
                        $($tag => $field=Some($crate::packed::read(tlv.value,$tag)?),)*
                        _=>(),
                    }
                }
                Ok(Self{
                    $($needed:$needed.ok_or($crate::Error::Missing($key))?,)*
                    $($field,)*
                })
            }
            fn put(self,w:&mut $crate::Builder<'_>) -> $crate::ServiceResult<()> {
                $($crate::packed::write(w,$key,&self.$needed)?;)*
                $(if let Some(v)=self.$field { $crate::packed::write(w,$tag,&v)?; })*
                Ok(())
            }
        }
    };
}
pub(crate) use fields;
macro_rules! methods {
    ($service:expr, $lt:lifetime; $(
        $(#[$attr:meta])* $name:ident $id:literal ($input:ty => $output:ty)
    )+) => { $(
        $(#[$attr])*
        #[derive(Clone,Copy,Debug)]
        pub struct $name;
        impl $crate::radio::Method for $name {
            const SERVICE:u32=$service;
            const ID:u16=$id;
            type Input<$lt>=$input;
            type Output<$lt>=$output;
        }
    )+ };
}
pub(crate) use methods;
macro_rules! notices {
    ($service:expr, $lt:lifetime; $(
        $(#[$attr:meta])* $name:ident $id:literal ($data:ty)
    )+) => { $(
        $(#[$attr])*
        #[derive(Clone,Copy,Debug)]
        pub struct $name;
        impl $crate::radio::Notice for $name {
            const SERVICE:u32=$service;
            const ID:u16=$id;
            type Data<$lt>=$data;
        }
    )+ };
}
pub(crate) use notices;

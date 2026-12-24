//! `no_std`, zero-alloc tri-protocol control-plane core for Behringer S32
//! (SoundGrid DSPro StageGrid 4000 v2, AES67/PTPv2, AES50/Aux, Smart Dual-Port, Web UI).

#![no_std]

pub mod aes50_aux;
pub mod app;
pub mod config;
pub mod fpga;
pub mod gain;
pub mod identity;
pub mod lag;
pub mod leds;
pub mod net;
pub mod phantom;
pub mod preamp;
pub mod ptp;
pub mod regs;
pub mod sched;
pub mod servo;
pub mod smart_port;
pub mod timebase;
pub mod web;

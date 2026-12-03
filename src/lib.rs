//! # tsn-digital-twin
//!
//! A CNC-side digital twin of the testbed's TTTech IEEE 802.1Qbv switches.
//!
//! The CNC knows each port's gate control list, cycle time and base time, so it can *compute*
//! when every gate should open. Exactly when it *does* open on the CNC's timeline depends on
//! the switch's clock, which drifts against the CNC's despite PTP. The twin closes that gap:
//!
//! * [`package`] / [`gcl`] load the schedule the CNC deployed, rounded to the hardware tick
//!   exactly as `deploy-GCL/configure_gcl.py` uploads it;
//! * [`probe`] reads what each switch really runs (OperControlList, ConfigChangeTime, gate
//!   enable) plus its clock and PTP state;
//! * [`clock`] tracks each switch's offset and frequency drift against the CNC with a Kalman
//!   filter, continuously updated from those reads;
//! * [`replay`] predicts which time-triggered frame each port transmits inside each window;
//! * [`twin`] combines them to answer "which gate window is open on port X at CNC time t, what
//!   frame is on the wire, and how sure are we".

pub mod clock;
pub mod compare;
pub mod gcl;
pub mod omnet;
pub mod package;
pub mod probe;
pub mod replay;
pub mod time;
pub mod twin;

pub use twin::NetworkTwin;

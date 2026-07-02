//! `rotor-rs` — a branchless, scalar-generic Rust port of
//! [RotorPy](https://github.com/spencerfolk/rotorpy)'s single-vehicle
//! quadrotor dynamics.
//!
//! Write the physics once against [`scalar::Scalar`]; instantiate with `f64`
//! today and a SIMD/array lane type later to batch for free (see [`simd`]).
//! Validated by differential ("golden") testing against Python RotorPy —
//! see `tests/golden.rs` and the vendored fixtures.
//!
//! What's here: rigid-body quadrotor dynamics with aerodynamic drag and
//! first-order motor lag ([`multirotor`]), the `cmd_motor_thrusts` and
//! `cmd_ctbr` control abstractions ([`control`]), SO(3) attitude utilities
//! ([`so3`]), classical controllers (geometric SE(3) tracking in [`se3`],
//! an NMPC in [`nmpc`]), smooth flat-output reference generators
//! ([`references`]), and zero runtime dependencies throughout — the crate
//! compiles unmodified to WebAssembly.
//!
//! What's deliberately *not* here: planners, learned models, racing courses,
//! and demo bindings — those live with the applications that need them
//! (originally the [drone-jepa](https://github.com/Papayasalade/drone-jepa)
//! project this crate was extracted from).

pub mod control;
pub mod linalg;
pub mod multirotor;
pub mod nmpc;
pub mod params;
pub mod references;
pub mod rng;
pub mod scalar;
pub mod se3;
pub mod simd;
pub mod so3;
pub mod state;

pub use control::{Ctbr, CtbrCmd, ControlLaw, RotorForce};
pub use linalg::{Mat3, Mat4, Quat, Vec3};
pub use multirotor::{clip_speeds, integrate, Multirotor};
pub use nmpc::Nmpc;
pub use params::{QuadParams, QuadParamsInput, GRAVITY, NUM_ROTORS};
pub use references::{FourierRef, GpRef};
pub use scalar::Scalar;
pub use se3::{FlatRef, Se3Control};
pub use state::{State, STATE_LEN};

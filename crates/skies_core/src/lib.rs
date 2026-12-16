//! Cozy Skies core: the headless flight simulation (atmosphere, surface aerodynamics, engine,
//! landing gear, rigid-body integration), the procedural terrain and the airfield layout.
//! No graphics or platform dependencies, so tests and the `flightlab` tool run without a window.
pub mod aero;
pub mod aircraft;
pub mod airfield;
pub mod atmosphere;
pub mod control;
pub mod engine;
pub mod gear;
pub mod lab;
pub mod noise;
pub mod params;
pub mod planet;
pub mod rng;
pub mod ship;
pub mod universe;
pub mod sim;
pub mod terrain;
pub mod traffic;

pub use glam;

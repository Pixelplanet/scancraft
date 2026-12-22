//! A simulator for the POP 4's laser line modes: it draws the infrared image pair of Cross Lines
//! and Single Line for shapes known exactly, feeds it to the real laser code and scores the
//! points against the truth. Development only; nothing in the app uses it. See `README.md`.

pub mod check;
pub mod measure;
pub mod pass;
pub mod patches;
pub mod plain;
pub mod realism;
pub mod render;
pub mod report;
pub mod rig;
pub mod run;
pub mod scene;
pub mod score;
pub mod sheets;
pub mod trace;
pub mod truth;

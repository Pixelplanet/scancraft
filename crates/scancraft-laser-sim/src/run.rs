//! One simulated frame from the scene to its score.

use crate::render::{draw, finish, pattern_of, sensor_frame, Clean, Exposure, Optics};
use crate::rig::{SimRig, HEIGHT, WIDTH};
use crate::scene::Scene;
use crate::score::{Judge, Score};
use crate::sheets::{Lights, Shot};
use crate::trace::{depth_source, trace, Trace};
use crate::truth::lit_points;
use scancraft_laser::metro::MetroModel;
use scancraft_laser::steger;

/// The scanner: its cameras, its true light sheets and the model the code under test is given.
pub struct Scanner {
    pub rig: SimRig,
    pub lights: Lights,
    pub model: MetroModel,
}

impl Scanner {
    /// The scanner of a recorded pass.
    pub fn of(pass: &crate::pass::Pass) -> Self {
        let rig = SimRig::new(pass.calibration.clone());
        let (lights, _) = Lights::fit(&pass.model, &rig);
        Self { rig, lights, model: pass.model.clone() }
    }

    /// A scanner like the POP 4 from public numbers, for tests without a recording.
    pub fn nominal() -> Self {
        let rig = SimRig::new(crate::rig::nominal_calibration());
        let lights = crate::rig::nominal_lights();
        let model = crate::rig::model_of(&rig, &lights);
        Self { rig, lights, model }
    }

    pub fn draw(&self, scene: &Scene, shot: Shot, optics: &Optics, fill: f64) -> [Clean; 2] {
        draw(&self.rig, scene, self.lights.of(shot), optics, fill)
    }

    /// Runs the real laser code on a frame buffer.
    pub fn trace(&self, shot: Shot, buffer: &[u8]) -> Trace {
        let mut depth = depth_source(pattern_of(shot), &self.model);
        trace(&mut depth, &sensor_frame(&self.rig, shot, buffer, 1)).expect("a laser frame")
    }

    /// Scores the code's result for a buffer made from `clean`.
    pub fn judge(&self, scene: &Scene, clean: &[Clean; 2], shot: Shot, buffer: &[u8]) -> (Trace, Score) {
        let t = self.trace(shot, buffer);
        let p = steger::StegerParams::default();
        let centres = [&buffer[..WIDTH * HEIGHT], &buffer[WIDTH * HEIGHT..]].map(|b| steger::extract(b, WIDTH, HEIGHT, &p, 0));
        let sheets = self.lights.of(shot);
        let lit = lit_points(&self.rig, scene, sheets, Some(clean));
        let judge = Judge { rig: &self.rig, scene, sheets, shot, clean, model: &self.model };
        let score = judge.score(lit, &t, &centres);
        (t, score)
    }

    /// Draws, exposes and scores one frame.
    pub fn frame(&self, scene: &Scene, optics: &Optics, exposure: &Exposure) -> (Trace, Score) {
        let clean = self.draw(scene, exposure.shot, optics, exposure.fill);
        let buffer = finish(&clean, optics, exposure);
        self.judge(scene, &clean, exposure.shot, &buffer)
    }
}

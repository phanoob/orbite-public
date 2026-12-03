//! Caméra orbitale avec transitions douces.

use glam::camera::rh::{proj::directx, view};
use glam::{Mat4, Vec3};

#[derive(Clone, Copy, PartialEq)]
pub struct Pose {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
}

pub struct Camera {
    pub cur: Pose,
    pub goal: Pose,
    pub fov_y: f32,
    pub ortho: bool,
    /// Rayon de la sphère englobante du modèle (pour les plans de coupe).
    pub radius: f32,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum View {
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
    Iso,
}

impl View {
    pub fn from_name(name: &str) -> Option<View> {
        Some(match name {
            "iso" => View::Iso,
            "face" => View::Front,
            "arriere" => View::Back,
            "droite" => View::Right,
            "gauche" => View::Left,
            "dessus" => View::Top,
            "dessous" => View::Bottom,
            _ => return None,
        })
    }
}

impl Default for Camera {
    fn default() -> Self {
        let p = Pose {
            target: Vec3::ZERO,
            yaw: 0.6,
            pitch: 0.45,
            distance: 3.0,
        };
        Self {
            cur: p,
            goal: p,
            fov_y: 35f32.to_radians(),
            ortho: false,
            radius: 1.0,
        }
    }
}

impl Camera {
    pub fn eye(&self) -> Vec3 {
        let p = &self.cur;
        p.target + p.distance * dir(p.yaw, p.pitch)
    }

    pub fn basis(&self) -> (Vec3, Vec3, Vec3) {
        let fwd = -dir(self.cur.yaw, self.cur.pitch);
        let right = fwd.cross(Vec3::Y).normalize_or(Vec3::X);
        let up = right.cross(fwd);
        (fwd, right, up)
    }

    pub fn view(&self) -> Mat4 {
        let (_, _, up) = self.basis();
        view::look_at_mat4(self.eye(), self.cur.target, up)
    }

    pub fn proj(&self, aspect: f32) -> Mat4 {
        let d = self.cur.distance;
        let r = self.radius.max(1e-6);
        let near = (d - r * 3.0).max(d * 0.002).max(1e-5);
        let far = d + r * 30.0;
        if self.ortho {
            let h = d * (self.fov_y * 0.5).tan();
            directx::orthographic(-h * aspect, h * aspect, -h, h, -far, far)
        } else {
            directx::perspective(self.fov_y, aspect, near, far)
        }
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.goal.yaw -= dx * 0.008;
        self.goal.pitch = (self.goal.pitch + dy * 0.008).clamp(-1.5605, 1.5605);
        self.cur.yaw = self.goal.yaw;
        self.cur.pitch = self.goal.pitch;
    }

    pub fn pan(&mut self, dx: f32, dy: f32, viewport_h: f32) {
        let (_, right, up) = self.basis();
        let scale = 2.0 * self.cur.distance * (self.fov_y * 0.5).tan() / viewport_h.max(1.0);
        let delta = (-right * dx + up * dy) * scale;
        self.goal.target += delta;
        self.cur.target += delta;
    }

    pub fn zoom(&mut self, amount: f32) {
        let f = (-amount * 0.0018).exp();
        self.goal.distance =
            (self.goal.distance * f).clamp(self.radius * 0.02, self.radius * 200.0);
    }

    pub fn frame(&mut self, center: Vec3, radius: f32) {
        self.radius = radius.max(1e-6);
        self.goal.target = center;
        self.goal.distance = self.radius / (self.fov_y * 0.5).sin() * 0.92;
    }

    pub fn set_view(&mut self, v: View) {
        let (yaw, pitch) = match v {
            View::Front => (0.0, 0.0),
            View::Back => (std::f32::consts::PI, 0.0),
            View::Right => (std::f32::consts::FRAC_PI_2, 0.0),
            View::Left => (-std::f32::consts::FRAC_PI_2, 0.0),
            View::Top => (0.0, 1.5605),
            View::Bottom => (0.0, -1.5605),
            View::Iso => (std::f32::consts::FRAC_PI_4, 0.6155),
        };
        self.turn_to(yaw, pitch);
    }

    /// Place l'œil du côté de `dir` (repère de la scène), en gardant la cible.
    pub fn look_from(&mut self, dir: Vec3) {
        let d = dir.normalize_or(Vec3::Z);
        self.turn_to(d.x.atan2(d.z), d.y.clamp(-1.0, 1.0).asin().clamp(-1.5605, 1.5605));
    }

    fn turn_to(&mut self, yaw: f32, pitch: f32) {
        // Tourner par le chemin le plus court
        let tau = std::f32::consts::TAU;
        let mut y = yaw;
        while y - self.cur.yaw > std::f32::consts::PI {
            y -= tau;
        }
        while self.cur.yaw - y > std::f32::consts::PI {
            y += tau;
        }
        self.goal.yaw = y;
        self.goal.pitch = pitch;
    }

    /// Avance l'animation ; renvoie vrai tant qu'elle n'est pas finie.
    pub fn update(&mut self, dt: f32) -> bool {
        let k = 1.0 - (-dt * 14.0).exp();
        let g = self.goal;
        let c = &mut self.cur;
        c.target = c.target.lerp(g.target, k);
        c.yaw += (g.yaw - c.yaw) * k;
        c.pitch += (g.pitch - c.pitch) * k;
        c.distance += (g.distance - c.distance) * k;
        let done = (c.target - g.target).length() < self.radius * 1e-4
            && (c.yaw - g.yaw).abs() < 1e-4
            && (c.pitch - g.pitch).abs() < 1e-4
            && (c.distance - g.distance).abs() < g.distance * 1e-4;
        if done {
            *c = g;
        }
        !done
    }
}

fn dir(yaw: f32, pitch: f32) -> Vec3 {
    Vec3::new(
        pitch.cos() * yaw.sin(),
        pitch.sin(),
        pitch.cos() * yaw.cos(),
    )
}

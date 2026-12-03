use core::ops::{Add, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl V3 {
    pub const ZERO: V3 = V3 { x: 0.0, y: 0.0, z: 0.0 };
    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        V3 { x, y, z }
    }
    pub fn dot(self, o: V3) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn cross(self, o: V3) -> V3 {
        V3::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }
    pub fn norm(self) -> f32 {
        libm::sqrtf(self.dot(self))
    }
    pub fn normalized(self) -> V3 {
        let n = self.norm();
        if n < 1e-9 {
            V3::new(0.0, 0.0, 1.0)
        } else {
            self * (1.0 / n)
        }
    }
    /// Component-wise product.
    pub fn hadamard(self, o: V3) -> V3 {
        V3::new(self.x * o.x, self.y * o.y, self.z * o.z)
    }
    pub fn clamp_norm(self, max: f32) -> V3 {
        let n = self.norm();
        if n > max && n > 0.0 {
            self * (max / n)
        } else {
            self
        }
    }
}

impl Add for V3 {
    type Output = V3;
    fn add(self, o: V3) -> V3 {
        V3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl Sub for V3 {
    type Output = V3;
    fn sub(self, o: V3) -> V3 {
        V3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl Mul<f32> for V3 {
    type Output = V3;
    fn mul(self, s: f32) -> V3 {
        V3::new(self.x * s, self.y * s, self.z * s)
    }
}
impl Neg for V3 {
    type Output = V3;
    fn neg(self) -> V3 {
        V3::new(-self.x, -self.y, -self.z)
    }
}

/// Unit quaternion rotating body-frame vectors into the world frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    pub w: f32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Quat {
    pub const IDENTITY: Quat = Quat { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };

    pub fn vec(self) -> V3 {
        V3::new(self.x, self.y, self.z)
    }
    pub fn conj(self) -> Quat {
        Quat { w: self.w, x: -self.x, y: -self.y, z: -self.z }
    }
    pub fn hamilton(self, o: Quat) -> Quat {
        Quat {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
    pub fn normalized(self) -> Quat {
        let n = libm::sqrtf(self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z);
        if n < 1e-9 {
            Quat::IDENTITY
        } else {
            let s = 1.0 / n;
            Quat { w: self.w * s, x: self.x * s, y: self.y * s, z: self.z * s }
        }
    }
    /// Rotate a body-frame vector into the world frame.
    pub fn rotate(self, v: V3) -> V3 {
        let q = self.vec();
        let t = q.cross(v) * 2.0;
        v + t * self.w + q.cross(t)
    }
    /// Rotate a world-frame vector into the body frame.
    pub fn rotate_inv(self, v: V3) -> V3 {
        self.conj().rotate(v)
    }
    /// Advance by a body-frame angular velocity over `dt`.
    pub fn integrate(self, omega_body: V3, dt: f32) -> Quat {
        let dq = self.hamilton(Quat { w: 0.0, x: omega_body.x, y: omega_body.y, z: omega_body.z });
        Quat {
            w: self.w + 0.5 * dq.w * dt,
            x: self.x + 0.5 * dq.x * dt,
            y: self.y + 0.5 * dq.y * dt,
            z: self.z + 0.5 * dq.z * dt,
        }
        .normalized()
    }
    /// Build from the body axes expressed in the world frame (columns of the rotation matrix).
    pub fn from_axes(xb: V3, yb: V3, zb: V3) -> Quat {
        let (r00, r01, r02) = (xb.x, yb.x, zb.x);
        let (r10, r11, r12) = (xb.y, yb.y, zb.y);
        let (r20, r21, r22) = (xb.z, yb.z, zb.z);
        let tr = r00 + r11 + r22;
        let q = if tr > 0.0 {
            let s = libm::sqrtf(tr + 1.0) * 2.0;
            Quat { w: 0.25 * s, x: (r21 - r12) / s, y: (r02 - r20) / s, z: (r10 - r01) / s }
        } else if r00 > r11 && r00 > r22 {
            let s = libm::sqrtf(1.0 + r00 - r11 - r22) * 2.0;
            Quat { w: (r21 - r12) / s, x: 0.25 * s, y: (r01 + r10) / s, z: (r02 + r20) / s }
        } else if r11 > r22 {
            let s = libm::sqrtf(1.0 + r11 - r00 - r22) * 2.0;
            Quat { w: (r02 - r20) / s, x: (r01 + r10) / s, y: 0.25 * s, z: (r12 + r21) / s }
        } else {
            let s = libm::sqrtf(1.0 + r22 - r00 - r11) * 2.0;
            Quat { w: (r10 - r01) / s, x: (r02 + r20) / s, y: (r12 + r21) / s, z: 0.25 * s }
        };
        q.normalized()
    }
    /// Angle between the body z axis and world z (tilt), radians.
    pub fn tilt(self) -> f32 {
        let zb = self.rotate(V3::new(0.0, 0.0, 1.0));
        libm::acosf(zb.z.clamp(-1.0, 1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotate_roundtrip() {
        let q = Quat { w: 0.9, x: 0.1, y: -0.2, z: 0.3 }.normalized();
        let v = V3::new(1.0, 2.0, 3.0);
        let r = q.rotate_inv(q.rotate(v));
        assert!((r - v).norm() < 1e-5);
    }

    #[test]
    fn from_axes_matches_rotate() {
        let q = Quat { w: 0.8, x: 0.3, y: -0.4, z: 0.2 }.normalized();
        let xb = q.rotate(V3::new(1.0, 0.0, 0.0));
        let yb = q.rotate(V3::new(0.0, 1.0, 0.0));
        let zb = q.rotate(V3::new(0.0, 0.0, 1.0));
        let q2 = Quat::from_axes(xb, yb, zb);
        let v = V3::new(0.3, -1.0, 2.0);
        assert!((q.rotate(v) - q2.rotate(v)).norm() < 1e-5);
    }
}

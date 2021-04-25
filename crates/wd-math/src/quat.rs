//! Attitude quaternions, Euler ZYX aerospace angles, and 3x3 inertia/rotation matrices.

use crate::vec::DVec3;
use crate::{wrap_pi, MathError};
use serde::{Deserialize, Serialize};

/// Aerospace Euler angles in radians (intrinsic ZYX: yaw -> pitch -> roll).
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct EulerAngles {
    /// Bank angle (positive right wing down), radians.
    pub roll: f64,
    /// Pitch angle (positive nose up), radians.
    pub pitch: f64,
    /// Heading angle (positive clockwise from North / East of North), radians.
    pub yaw: f64,
}

impl EulerAngles {
    pub const fn new(roll: f64, pitch: f64, yaw: f64) -> Self {
        Self { roll, pitch, yaw }
    }

    pub fn from_deg(roll_deg: f64, pitch_deg: f64, yaw_deg: f64) -> Self {
        Self {
            roll: roll_deg.to_radians(),
            pitch: pitch_deg.to_radians(),
            yaw: yaw_deg.to_radians(),
        }
    }
}

/// Double-precision unit quaternion representing rotation from body frame (FRD) to local NED frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DQuat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for DQuat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl DQuat {
    pub const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    #[inline]
    pub const fn new(w: f64, x: f64, y: f64, z: f64) -> Self {
        Self { w, x, y, z }
    }

    #[inline]
    pub fn norm_sq(self) -> f64 {
        self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z
    }

    #[inline]
    pub fn normalized(self) -> Self {
        let n = self.norm_sq().sqrt();
        if n > 1e-12 {
            Self::new(self.w / n, self.x / n, self.y / n, self.z / n)
        } else {
            Self::IDENTITY
        }
    }

    #[inline]
    pub fn conjugate(self) -> Self {
        Self::new(self.w, -self.x, -self.y, -self.z)
    }

    #[inline]
    pub fn mul_quat(self, rhs: Self) -> Self {
        Self {
            w: self.w * rhs.w - self.x * rhs.x - self.y * rhs.y - self.z * rhs.z,
            x: self.w * rhs.x + self.x * rhs.w + self.y * rhs.z - self.z * rhs.y,
            y: self.w * rhs.y - self.x * rhs.z + self.y * rhs.w + self.z * rhs.x,
            z: self.w * rhs.z + self.x * rhs.y - self.y * rhs.x + self.z * rhs.w,
        }
    }

    /// Constructs body-to-NED quaternion from intrinsic ZYX Euler angles (yaw, pitch, roll).
    pub fn from_euler(e: EulerAngles) -> Self {
        let (sr, cr) = (0.5 * e.roll).sin_cos();
        let (sp, cp) = (0.5 * e.pitch).sin_cos();
        let (sy, cy) = (0.5 * e.yaw).sin_cos();

        Self {
            w: cr * cp * cy + sr * sp * sy,
            x: sr * cp * cy - cr * sp * sy,
            y: cr * sp * cy + sr * cp * sy,
            z: cr * cp * sy - sr * sp * cy,
        }
        .normalized()
    }

    /// Extracts aerospace ZYX Euler angles (roll, pitch, yaw) with gimbal-lock protection.
    pub fn to_euler(self) -> EulerAngles {
        let q = self.normalized();
        let sinp = 2.0 * (q.w * q.y - q.z * q.x);
        let pitch = if sinp.abs() >= 1.0 - 1e-9 {
            (std::f64::consts::FRAC_PI_2).copysign(sinp)
        } else {
            sinp.asin()
        };

        let roll = if sinp.abs() >= 1.0 - 1e-7 {
            0.0
        } else {
            let sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
            let cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
            sinr_cosp.atan2(cosr_cosp)
        };

        let yaw = if sinp.abs() >= 1.0 - 1e-7 {
            let siny = 2.0 * (q.x * q.y - q.w * q.z);
            let cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
            wrap_pi(siny.atan2(cosy))
        } else {
            let siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
            let cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
            wrap_pi(siny_cosp.atan2(cosy_cosp))
        };

        EulerAngles { roll, pitch, yaw }
    }

    /// Rotates a vector from body frame to NED world frame: v_ned = q * v_body * q*.
    #[inline]
    pub fn rotate_body_to_world(self, v: DVec3) -> DVec3 {
        let qv = DVec3::new(self.x, self.y, self.z);
        let t = 2.0 * qv.cross(v);
        v + t * self.w + qv.cross(t)
    }

    /// Rotates a vector from NED world frame to body frame: v_body = q* * v_ned * q.
    #[inline]
    pub fn rotate_world_to_body(self, v: DVec3) -> DVec3 {
        self.conjugate().rotate_body_to_world(v)
    }

    /// Computes quaternion time derivative dq/dt = 0.5 * q * (0, p, q, r) where omega_body is (p, q, r) rad/s.
    #[inline]
    pub fn derivative(self, omega_body: DVec3) -> Self {
        let omega_q = Self::new(0.0, omega_body.x, omega_body.y, omega_body.z);
        let p = self.mul_quat(omega_q);
        Self::new(0.5 * p.w, 0.5 * p.x, 0.5 * p.y, 0.5 * p.z)
    }

    /// Spherical linear interpolation between two attitude quaternions.
    pub fn slerp(self, mut rhs: Self, t: f64) -> Self {
        let mut dot = self.w * rhs.w + self.x * rhs.x + self.y * rhs.y + self.z * rhs.z;
        if dot < 0.0 {
            dot = -dot;
            rhs = Self::new(-rhs.w, -rhs.x, -rhs.y, -rhs.z);
        }
        if dot > 0.9995 {
            return Self::new(
                self.w + t * (rhs.w - self.w),
                self.x + t * (rhs.x - self.x),
                self.y + t * (rhs.y - self.y),
                self.z + t * (rhs.z - self.z),
            )
            .normalized();
        }
        let theta_0 = dot.clamp(-1.0, 1.0).acos();
        let theta = theta_0 * t;
        let sin_theta = theta.sin();
        let sin_theta_0 = theta_0.sin();
        let s0 = theta.cos() - dot * sin_theta / sin_theta_0;
        let s1 = sin_theta / sin_theta_0;
        Self::new(
            s0 * self.w + s1 * rhs.w,
            s0 * self.x + s1 * rhs.x,
            s0 * self.y + s1 * rhs.y,
            s0 * self.z + s1 * rhs.z,
        )
        .normalized()
    }

    pub fn from_axis_angle(axis: DVec3, angle_rad: f64) -> Self {
        let u = axis.normalized();
        let (s, c) = (0.5 * angle_rad).sin_cos();
        Self::new(c, u.x * s, u.y * s, u.z * s).normalized()
    }

    pub fn to_dcm(self) -> DMat3 {
        let q = self.normalized();
        let xx = q.x * q.x;
        let yy = q.y * q.y;
        let zz = q.z * q.z;
        let xy = q.x * q.y;
        let xz = q.x * q.z;
        let yz = q.y * q.z;
        let wx = q.w * q.x;
        let wy = q.w * q.y;
        let wz = q.w * q.z;

        DMat3 {
            m: [
                [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
                [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
                [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
            ],
        }
    }
}

/// 3x3 double-precision matrix for inertia tensors and direction cosine matrices.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DMat3 {
    pub m: [[f64; 3]; 3],
}

impl Default for DMat3 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl DMat3 {
    pub const IDENTITY: Self = Self {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    };

    /// Builds symmetric aircraft inertia matrix in body FRD frame (with Ixz product of inertia).
    pub const fn from_inertia(ixx: f64, iyy: f64, izz: f64, ixz: f64) -> Self {
        Self {
            m: [[ixx, 0.0, -ixz], [0.0, iyy, 0.0], [-ixz, 0.0, izz]],
        }
    }

    #[inline]
    pub fn mul_vec(self, v: DVec3) -> DVec3 {
        DVec3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }

    pub fn determinant(self) -> f64 {
        let a = self.m;
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    }

    pub fn try_inverse(self) -> Result<Self, MathError> {
        let det = self.determinant();
        if !det.is_finite() || det.abs() < 1e-12 {
            return Err(MathError::DegenerateInput {
                context: "DMat3::try_inverse",
            });
        }
        let inv_det = 1.0 / det;
        let a = self.m;
        Ok(Self {
            m: [
                [
                    (a[1][1] * a[2][2] - a[1][2] * a[2][1]) * inv_det,
                    (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * inv_det,
                    (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * inv_det,
                ],
                [
                    (a[1][2] * a[2][0] - a[1][0] * a[2][2]) * inv_det,
                    (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * inv_det,
                    (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * inv_det,
                ],
                [
                    (a[1][0] * a[2][1] - a[1][1] * a[2][0]) * inv_det,
                    (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * inv_det,
                    (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * inv_det,
                ],
            ],
        })
    }
}

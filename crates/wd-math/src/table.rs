//! Validated 1D and 2D aerodynamic and propulsion lookup tables.

use crate::MathError;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ExtrapolationMode {
    #[default]
    Clamp,
    Linear,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Table1D {
    pub name: String,
    pub xs: Vec<f64>,
    pub ys: Vec<f64>,
    pub extrap: ExtrapolationMode,
}

impl Table1D {
    pub fn new(
        name: impl Into<String>,
        xs: Vec<f64>,
        ys: Vec<f64>,
        extrap: ExtrapolationMode,
    ) -> Result<Self, MathError> {
        let tbl = Self {
            name: name.into(),
            xs,
            ys,
            extrap,
        };
        tbl.validate()?;
        Ok(tbl)
    }

    pub fn validate(&self) -> Result<(), MathError> {
        if self.xs.is_empty() {
            return Err(MathError::EmptyTable { name: "Table1D" });
        }
        if self.xs.len() != self.ys.len() {
            return Err(MathError::DimensionMismatch {
                name: "Table1D",
                expected: self.xs.len(),
                actual: self.ys.len(),
            });
        }
        for i in 0..self.xs.len() {
            if !self.xs[i].is_finite() || !self.ys[i].is_finite() {
                return Err(MathError::NonFinite {
                    context: "Table1D::validate",
                });
            }
            if i > 0 && self.xs[i] <= self.xs[i - 1] {
                return Err(MathError::UnsortedBreakpoints {
                    name: "Table1D",
                    index: i,
                });
            }
        }
        Ok(())
    }

    pub fn eval(&self, x: f64) -> f64 {
        let n = self.xs.len();
        if n == 1 {
            return self.ys[0];
        }
        if x <= self.xs[0] {
            return match self.extrap {
                ExtrapolationMode::Clamp => self.ys[0],
                ExtrapolationMode::Linear => {
                    let slope = (self.ys[1] - self.ys[0]) / (self.xs[1] - self.xs[0]);
                    self.ys[0] + slope * (x - self.xs[0])
                }
            };
        }
        if x >= self.xs[n - 1] {
            return match self.extrap {
                ExtrapolationMode::Clamp => self.ys[n - 1],
                ExtrapolationMode::Linear => {
                    let slope = (self.ys[n - 1] - self.ys[n - 2]) / (self.xs[n - 1] - self.xs[n - 2]);
                    self.ys[n - 1] + slope * (x - self.xs[n - 1])
                }
            };
        }
        let idx = self.xs.partition_point(|&v| v <= x).saturating_sub(1).min(n - 2);
        let t = (x - self.xs[idx]) / (self.xs[idx + 1] - self.xs[idx]);
        self.ys[idx] + t * (self.ys[idx + 1] - self.ys[idx])
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Table2D {
    pub name: String,
    pub xs: Vec<f64>,
    pub ys: Vec<f64>,
    /// Row-major `values[ix * ys.len() + iy]`.
    pub values: Vec<f64>,
    pub extrap: ExtrapolationMode,
}

impl Table2D {
    pub fn new(
        name: impl Into<String>,
        xs: Vec<f64>,
        ys: Vec<f64>,
        values: Vec<f64>,
        extrap: ExtrapolationMode,
    ) -> Result<Self, MathError> {
        let tbl = Self {
            name: name.into(),
            xs,
            ys,
            values,
            extrap,
        };
        tbl.validate()?;
        Ok(tbl)
    }

    pub fn validate(&self) -> Result<(), MathError> {
        if self.xs.is_empty() || self.ys.is_empty() {
            return Err(MathError::EmptyTable { name: "Table2D" });
        }
        let expected = self.xs.len() * self.ys.len();
        if self.values.len() != expected {
            return Err(MathError::DimensionMismatch {
                name: "Table2D",
                expected,
                actual: self.values.len(),
            });
        }
        for i in 0..self.xs.len() {
            if !self.xs[i].is_finite() {
                return Err(MathError::NonFinite { context: "Table2D::xs" });
            }
            if i > 0 && self.xs[i] <= self.xs[i - 1] {
                return Err(MathError::UnsortedBreakpoints { name: "Table2D::xs", index: i });
            }
        }
        for j in 0..self.ys.len() {
            if !self.ys[j].is_finite() {
                return Err(MathError::NonFinite { context: "Table2D::ys" });
            }
            if j > 0 && self.ys[j] <= self.ys[j - 1] {
                return Err(MathError::UnsortedBreakpoints { name: "Table2D::ys", index: j });
            }
        }
        for &v in &self.values {
            if !v.is_finite() {
                return Err(MathError::NonFinite {
                    context: "Table2D::values",
                });
            }
        }
        Ok(())
    }

    pub fn eval(&self, x: f64, y: f64) -> f64 {
        let nx = self.xs.len();
        let ny = self.ys.len();
        let xc = if self.extrap == ExtrapolationMode::Clamp {
            x.clamp(self.xs[0], self.xs[nx - 1])
        } else {
            x
        };
        let yc = if self.extrap == ExtrapolationMode::Clamp {
            y.clamp(self.ys[0], self.ys[ny - 1])
        } else {
            y
        };

        let ix = if nx == 1 {
            0
        } else {
            self.xs.partition_point(|&v| v <= xc).saturating_sub(1).min(nx - 2)
        };
        let iy = if ny == 1 {
            0
        } else {
            self.ys.partition_point(|&v| v <= yc).saturating_sub(1).min(ny - 2)
        };

        let tx = if nx == 1 {
            0.0
        } else {
            (xc - self.xs[ix]) / (self.xs[ix + 1] - self.xs[ix])
        };
        let ty = if ny == 1 {
            0.0
        } else {
            (yc - self.ys[iy]) / (self.ys[iy + 1] - self.ys[iy])
        };

        let ix1 = (ix + 1).min(nx - 1);
        let iy1 = (iy + 1).min(ny - 1);
        let v00 = self.values[ix * ny + iy];
        let v01 = self.values[ix * ny + iy1];
        let v10 = self.values[ix1 * ny + iy];
        let v11 = self.values[ix1 * ny + iy1];

        let v0 = v00 + ty * (v01 - v00);
        let v1 = v10 + ty * (v11 - v10);
        v0 + tx * (v1 - v0)
    }
}

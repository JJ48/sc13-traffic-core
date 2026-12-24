//! Small geometry helpers for the generator: points, cubic Béziers, arc length.

use std::ops::{Add, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct P2 {
    pub x: f64,
    pub y: f64,
}

impl std::ops::Add for P2 {
    type Output = P2;
    fn add(self, o: P2) -> P2 {
        P2::new(self.x + o.x, self.y + o.y)
    }
}

impl std::ops::Sub for P2 {
    type Output = P2;
    fn sub(self, o: P2) -> P2 {
        P2::new(self.x - o.x, self.y - o.y)
    }
}

impl P2 {
    pub const fn new(x: f64, y: f64) -> Self {
        P2 { x, y }
    }
    pub fn scale(self, k: f64) -> P2 {
        P2::new(self.x * k, self.y * k)
    }
    pub fn len(self) -> f64 {
        self.x.hypot(self.y)
    }
    pub fn norm(self) -> P2 {
        let l = self.len();
        if l > 0.0 {
            self.scale(1.0 / l)
        } else {
            self
        }
    }
    /// The right-hand normal of a direction (traffic drives on the right): `(dy, -dx)`.
    pub fn right(self) -> P2 {
        P2::new(self.y, -self.x)
    }
    pub fn dot(self, o: P2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    pub fn cross(self, o: P2) -> f64 {
        self.x * o.y - self.y * o.x
    }
    pub fn dist(self, o: P2) -> f64 {
        self.sub(o).len()
    }
    pub fn heading(self) -> f64 {
        self.y.atan2(self.x)
    }
}

/// A cubic Bézier with 4 control points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bezier(pub [P2; 4]);

impl Bezier {
    /// A straight line, control points at thirds.
    pub fn line(a: P2, b: P2) -> Self {
        let d = b.sub(a);
        Bezier([a, a.add(d.scale(1.0 / 3.0)), a.add(d.scale(2.0 / 3.0)), b])
    }

    /// From `a` leaving in direction `da` to `b` arriving in direction `db`.
    pub fn hermite(a: P2, da: P2, b: P2, db: P2) -> Self {
        let k = a.dist(b) / 3.0;
        Bezier([a, a.add(da.norm().scale(k)), b.sub(db.norm().scale(k)), b])
    }

    pub fn at(&self, t: f64) -> P2 {
        let [p0, p1, p2, p3] = self.0;
        let u = 1.0 - t;
        p0.scale(u * u * u)
            .add(p1.scale(3.0 * u * u * t))
            .add(p2.scale(3.0 * u * t * t))
            .add(p3.scale(t * t * t))
    }

    pub fn tangent(&self, t: f64) -> P2 {
        let [p0, p1, p2, p3] = self.0;
        let u = 1.0 - t;
        p1.sub(p0)
            .scale(3.0 * u * u)
            .add(p2.sub(p1).scale(6.0 * u * t))
            .add(p3.sub(p2).scale(3.0 * t * t))
    }

    /// Arc length by a 64-piece polyline.
    pub fn length(&self) -> f64 {
        let mut l = 0.0;
        let mut prev = self.at(0.0);
        for i in 1..=64 {
            let p = self.at(i as f64 / 64.0);
            l += p.dist(prev);
            prev = p;
        }
        l
    }

    /// `n + 1` points at `t = 0, 1/n, … 1`.
    pub fn polyline(&self, n: usize) -> Vec<P2> {
        (0..=n).map(|i| self.at(i as f64 / n as f64)).collect()
    }

    /// The same curve offset sideways by `d` to the right (approximate: offsets the control
    /// points along the end normals; exact for straight lines).
    pub fn offset_right(&self, d: f64) -> Bezier {
        let n0 = self.tangent(0.0).norm().right().scale(d);
        let n3 = self.tangent(1.0).norm().right().scale(d);
        let [p0, p1, p2, p3] = self.0;
        Bezier([p0.add(n0), p1.add(n0), p2.add(n3), p3.add(n3)])
    }

    /// The part between `t0` and `t1`, as a new Bézier (de Casteljau split twice).
    pub fn sub(&self, t0: f64, t1: f64) -> Bezier {
        let right = self.split(t0).1;
        let s = if t0 < 1.0 {
            (t1 - t0) / (1.0 - t0)
        } else {
            0.0
        };
        right.split(s).0
    }

    pub fn split(&self, t: f64) -> (Bezier, Bezier) {
        let [p0, p1, p2, p3] = self.0;
        let lerp = |a: P2, b: P2| a.add(b.sub(a).scale(t));
        let a = lerp(p0, p1);
        let b = lerp(p1, p2);
        let c = lerp(p2, p3);
        let d = lerp(a, b);
        let e = lerp(b, c);
        let f = lerp(d, e);
        (Bezier([p0, a, d, f]), Bezier([f, e, c, p3]))
    }

    pub fn reversed(&self) -> Bezier {
        let [a, b, c, d] = self.0;
        Bezier([d, c, b, a])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_length_and_offset() {
        let b = Bezier::line(P2::new(0.0, 0.0), P2::new(100.0, 0.0));
        assert!((b.length() - 100.0).abs() < 1e-9);
        let o = b.offset_right(3.5);
        assert!((o.at(0.5).y + 3.5).abs() < 1e-9, "right of +x is -y");
    }

    #[test]
    fn sub_keeps_ends() {
        let b = Bezier::hermite(
            P2::new(0.0, 0.0),
            P2::new(1.0, 0.0),
            P2::new(10.0, 10.0),
            P2::new(0.0, 1.0),
        );
        let s = b.sub(0.2, 0.7);
        assert!(s.at(0.0).dist(b.at(0.2)) < 1e-9);
        assert!(s.at(1.0).dist(b.at(0.7)) < 1e-9);
    }
}

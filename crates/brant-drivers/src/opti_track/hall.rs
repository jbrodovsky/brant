//! How the axes of motion capture lie in a hall.

use core::f64::consts::{FRAC_PI_2, PI};

use strapdown::nalgebra::{Quaternion, UnitQuaternion, Vector3};
use strapdown::uom::si::angle::radian;
use strapdown::uom::si::f64::Angle;
use strapdown::{Body, Ecef, Geodetic, Ltp, Position, Rot, TangentPlane, Vec3};

/// Above this share of the forward axis that points up or down, a vehicle has no heading worth the name. That is 80 degrees.
const STEEPEST: f64 = 0.985;

/// Which of Motive's axes points up: *Up Axis* in its settings for streaming.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Up {
    /// The y-axis, as Motive has it unless it is changed.
    Y,
    /// The z-axis.
    Z,
}

/// How Motive's axes lie in the hall.
#[derive(Clone, Copy, Debug)]
pub struct Hall {
    plane: TangentPlane,
    /// From Motive's axes to north, east and down.
    turn: UnitQuaternion<f64>,
    /// From Motive's axes to forward, right and down of a vehicle that points along the x-axis.
    level: UnitQuaternion<f64>,
}

impl Hall {
    /// A hall in which Motive's origin is at `origin` on the Earth, and its x-axis points to `x_axis`, from north towards east.
    ///
    /// If nothing in the hall depends on the true north, choose it as you like, and stay with it. A magnetometer does depend on it.
    /// The place on the Earth counts for gravity, so the nearest kilometre is good enough. Its height is that above the ellipsoid.
    pub fn new(origin: Geodetic, x_axis: Angle, up: Up) -> Self {
        Self::on_plane(TangentPlane::new(origin), x_axis, up)
    }

    /// A hall that is nowhere on the Earth, for a vehicle that navigates in a local frame. Motive's origin is that of the frame, and
    /// its x-axis points to `x_axis`, from the frame's north towards its east.
    pub fn local(x_axis: Angle, up: Up) -> Self {
        Self::on_plane(TangentPlane::local(), x_axis, up)
    }

    fn on_plane(plane: TangentPlane, x_axis: Angle, up: Up) -> Self {
        let level = match up {
            Up::Y => -FRAC_PI_2,
            Up::Z => PI,
        };
        let level = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), level);
        Self {
            plane,
            turn: UnitQuaternion::from_axis_angle(&Vector3::z_axis(), x_axis.get::<radian>()) * level,
            level,
        }
    }

    /// From the origin to a point that Motive has seen, in metres along its axes.
    pub(super) fn place(&self, point: [f32; 3]) -> Option<Vec3<Ltp, Position>> {
        let place = self.turn * Vector3::from(point.map(f64::from));
        let is_finite = place.iter().all(|number| number.is_finite());
        is_finite.then_some(Vec3::from_si(place))
    }

    /// How the vehicle is turned if Motive says that its rigid body is turned like this. The real part comes last.
    pub(super) fn attitude(&self, turned: [f32; 4]) -> Option<Rot<Body, Ltp>> {
        let [x, y, z, w] = turned.map(f64::from);
        let turned = UnitQuaternion::try_new(Quaternion::new(w, x, y, z), 0.5)?;
        let is_finite = turned.coords.iter().all(|number| number.is_finite());
        is_finite.then(|| Rot::from_raw(self.turn * turned * self.level.inverse()))
    }

    /// The same place as an estimator takes it: on the Earth, or in the local frame.
    pub(super) fn for_estimator(&self, place: &Vec3<Ltp, Position>) -> Vec3<Ecef, Position> {
        self.plane.to_ecef(place)
    }
}

/// Where the forward axis points, from north towards east.
pub(super) fn heading(attitude: Rot<Body, Ltp>) -> Option<Angle> {
    let forward = attitude.raw() * Vector3::x();
    let is_steep = forward.z.abs() > STEEPEST;
    (!is_steep).then(|| Angle::new::<radian>(libm::atan2(forward.y, forward.x)))
}

#[cfg(test)]
mod tests {
    use super::{Hall, Up, heading};
    use strapdown::uom::si::angle::degree;
    use strapdown::uom::si::f64::{Angle, Length};
    use strapdown::uom::si::length::meter;
    use strapdown::{Geodetic, LatitudeLongitude};

    fn hall(x_axis: f64, up: Up) -> Hall {
        let place = LatitudeLongitude {
            latitude: Angle::new::<degree>(45.0),
            longitude: Angle::new::<degree>(10.0),
        };
        let origin = Geodetic::new(place, Length::new::<meter>(100.0)).unwrap();
        Hall::new(origin, Angle::new::<degree>(x_axis), up)
    }

    fn assert_near(found: &[f64], expected: &[f64]) {
        let is_near = found.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-6);
        assert!(is_near, "{found:?} instead of {expected:?}");
    }

    /// Worked out by hand, with the axes drawn on paper.
    #[test]
    fn places_are_where_they_should_be() {
        // Seen from above, with y up, z is to the right of x. With z up, y is to its left.
        for (x_axis, up, point, north_east_down) in [
            (0.0, Up::Y, [1.0, 2.0, 3.0], [1.0, 3.0, -2.0]),
            (90.0, Up::Y, [1.0, 2.0, 3.0], [-3.0, 1.0, -2.0]),
            (0.0, Up::Z, [1.0, 2.0, 3.0], [1.0, -2.0, -3.0]),
            (90.0, Up::Z, [1.0, 2.0, 3.0], [2.0, 1.0, -3.0]),
        ] {
            let place = hall(x_axis, up).place(point).unwrap();
            assert_near(place.get::<meter>().as_slice(), &north_east_down);
        }
    }

    /// A quarter turn to the left, as seen from above, is positive about the axis that points up.
    #[test]
    fn a_turn_to_the_left_lowers_the_heading() {
        let half = 0.5_f32.sqrt();
        for (up, left) in [(Up::Y, [0.0, half, 0.0, half]), (Up::Z, [0.0, 0.0, half, half])] {
            let hall = hall(120.0, up);
            for (turned, expected) in [([0.0, 0.0, 0.0, 1.0], 120.0), (left, 30.0)] {
                let attitude = hall.attitude(turned).unwrap();
                assert_near(&[heading(attitude).unwrap().get::<degree>()], &[expected]);
                let angles = attitude.roll_pitch_heading();
                assert_near(&[angles.roll.get::<degree>(), angles.pitch.get::<degree>()], &[0.0; 2]);
            }
        }
    }

    /// The nose goes up with a turn from x towards the axis that points up.
    #[test]
    fn a_nose_that_goes_up_is_a_positive_pitch() {
        let (sin, cos) = 10.0_f32.to_radians().sin_cos();
        for (up, turned) in [(Up::Y, [0.0, 0.0, sin, cos]), (Up::Z, [0.0, -sin, 0.0, cos])] {
            let angles = hall(0.0, up).attitude(turned).unwrap().roll_pitch_heading();
            assert!((angles.pitch.get::<degree>() - 20.0).abs() < 1e-4, "{up:?}: {angles:?}");
        }
    }

    #[test]
    fn numbers_that_cannot_be_give_nothing() {
        let hall = hall(0.0, Up::Y);
        assert!(hall.place([0.0, f32::NAN, 0.0]).is_none());
        assert!(hall.attitude([0.0; 4]).is_none());
        assert!(hall.attitude([f32::NAN, 0.0, 0.0, 1.0]).is_none());
        // Straight up.
        let half = 0.5_f32.sqrt();
        assert!(heading(hall.attitude([0.0, 0.0, half, half]).unwrap()).is_none());
    }
}

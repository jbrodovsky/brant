//! How a flat square is seen in a picture.

use strapdown::nalgebra::{Matrix3, SMatrix, SVector, Vector2, Vector3};

/// Takes points of a plane to where they are seen.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Homography(Matrix3<f64>);

impl Homography {
    /// The one that takes each of the first points to the second.
    pub(crate) fn between(points: &[(Vector2<f64>, Vector2<f64>); 4]) -> Option<Self> {
        let mut rows = SMatrix::<f64, 8, 8>::zeros();
        let mut sides = SVector::<f64, 8>::zeros();
        let equations = points.iter().flat_map(|(from, to)| {
            let (x, y) = (from.x, from.y);
            [
                ([x, y, 1.0, 0.0, 0.0, 0.0, -x * to.x, -y * to.x], to.x),
                ([0.0, 0.0, 0.0, x, y, 1.0, -x * to.y, -y * to.y], to.y),
            ]
        });
        for (row, (numbers, side)) in equations.enumerate() {
            rows.row_mut(row).copy_from(&SVector::from(numbers).transpose());
            *sides.get_mut(row)? = side;
        }
        let [a, b, c, d, e, f, g, h]: [f64; 8] = rows.lu().solve(&sides)?.into();
        Some(Self(Matrix3::new(a, b, c, d, e, f, g, h, 1.0)))
    }

    /// Where a point of the plane is seen.
    pub(crate) fn see(&self, point: Vector2<f64>) -> Vector2<f64> {
        let seen = self.0 * Vector3::new(point.x, point.y, 1.0);
        seen.xy() / seen.z
    }

    pub(crate) const fn matrix(&self) -> &Matrix3<f64> {
        &self.0
    }
}

#[cfg(test)]
mod tests {
    use super::Homography;
    use strapdown::nalgebra::Vector2;

    #[test]
    fn it_takes_the_corners_where_they_belong() {
        let from = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let to = [(10.0, 12.0), (60.0, 20.0), (55.0, 70.0), (5.0, 50.0)];
        let mut points = [(Vector2::zeros(), Vector2::zeros()); 4];
        for ((pair, from), to) in points.iter_mut().zip(from).zip(to) {
            *pair = (Vector2::new(from.0, from.1), Vector2::new(to.0, to.1));
        }
        let homography = Homography::between(&points).unwrap();
        for (from, to) in points {
            assert!((homography.see(from) - to).norm() < 1e-9);
        }
        // Four points in one place aren't a square.
        assert!(Homography::between(&[points[0]; 4]).is_none());
    }
}

//! The statistics that the rules need.

/// The mean, or `None` without numbers.
pub(crate) fn mean(numbers: &[f64]) -> Option<f64> {
    (!numbers.is_empty()).then(|| numbers.iter().sum::<f64>() / numbers.len() as f64)
}

/// The standard deviation, or `None` with fewer than two numbers.
pub(crate) fn deviation(numbers: &[f64]) -> Option<f64> {
    let mean = mean(numbers).filter(|_| numbers.len() > 1)?;
    let squares: f64 = numbers.iter().map(|number| (number - mean) * (number - mean)).sum();
    Some(libm::sqrt(squares / numbers.len() as f64))
}

/// The number that so many `percent` of all numbers are below, or `None` without numbers. The median has 50 percent of
/// them below it.
pub(crate) fn percentile(numbers: &[f64], percent: usize) -> Option<f64> {
    let mut sorted = numbers.to_vec();
    sorted.sort_by(f64::total_cmp);
    let last = sorted.len().checked_sub(1)?;
    sorted
        .get(last.saturating_mul(percent).saturating_add(50) / 100)
        .copied()
}

/// How far from its `middle` half of the numbers are.
pub(crate) fn usual_distance(numbers: &[f64], middle: f64) -> Option<f64> {
    let distances: Vec<f64> = numbers.iter().map(|number| (number - middle).abs()).collect();
    percentile(&distances, 50)
}

/// How much each number tells of the next one: 0 for noise, and close to 1 for what changes slowly.
pub(crate) fn autocorrelation(numbers: &[f64]) -> Option<f64> {
    let mean = mean(numbers)?;
    let square: f64 = numbers.iter().map(|number| (number - mean) * (number - mean)).sum();
    let products: f64 = numbers
        .iter()
        .zip(numbers.iter().skip(1))
        .map(|(one, next)| (one - mean) * (next - mean))
        .sum();
    (square > 0.0).then(|| products / square)
}

/// A straight line through points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Fit {
    /// How much y grows for each unit of x.
    pub(crate) slope: f64,
    /// Where the line is at x = 0.
    pub(crate) offset: f64,
    /// How well the points fit, from -1 to 1. At 0, y doesn't depend on x.
    pub(crate) correlation: f64,
}

/// The line that is closest to `points`, or `None` if x or y is the same for all.
pub(crate) fn fit(points: &[(f64, f64)]) -> Option<Fit> {
    let (x, y): (Vec<f64>, Vec<f64>) = points.iter().copied().unzip();
    let (x_mean, y_mean) = (mean(&x)?, mean(&y)?);
    let (x_deviation, y_deviation) = (deviation(&x)?, deviation(&y)?);
    let products: Vec<f64> = points.iter().map(|(x, y)| (x - x_mean) * (y - y_mean)).collect();
    let covariance = mean(&products)?;
    (x_deviation > 0.0 && y_deviation > 0.0).then(|| {
        let slope = covariance / (x_deviation * x_deviation);
        Fit {
            slope,
            offset: y_mean - slope * x_mean,
            correlation: covariance / (x_deviation * y_deviation),
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn middle_and_spread() {
        let numbers = [1.0, 2.0, 3.0, 4.0, 100.0];
        assert_eq!(mean(&numbers), Some(22.0));
        assert_eq!(percentile(&numbers, 50), Some(3.0));
        assert_eq!(usual_distance(&numbers, 3.0), Some(1.0));
        assert_eq!(deviation(&[1.0, 3.0]), Some(1.0));
    }

    #[test]
    fn nothing_from_nothing() {
        assert_eq!(mean(&[]), None);
        assert_eq!(percentile(&[], 50), None);
        assert_eq!(deviation(&[1.0]), None);
        assert_eq!(autocorrelation(&[2.0, 2.0]), None);
        assert_eq!(fit(&[(1.0, 2.0), (1.0, 3.0)]), None);
    }

    #[test]
    fn slow_changes_depend_on_the_last_number() {
        let slow: Vec<f64> = (0..200).map(|step| libm::sin(f64::from(step) / 20.0)).collect();
        let quick: Vec<f64> = (0..200).map(|step| f64::from(step % 2)).collect();
        assert!(autocorrelation(&slow).unwrap() > 0.95);
        assert!(autocorrelation(&quick).unwrap() < -0.95);
    }

    #[test]
    fn a_line_is_found() {
        let line = fit(&[(0.0, 1.0), (1.0, 3.0), (2.0, 5.0)]).unwrap();
        assert!((line.slope - 2.0).abs() < 1e-12 && (line.offset - 1.0).abs() < 1e-12);
        assert!((line.correlation - 1.0).abs() < 1e-12);
    }
}

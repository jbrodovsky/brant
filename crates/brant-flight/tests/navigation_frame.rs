//! What a navigation frame makes of a position, on the Earth and nowhere on it.

// Says that the helpers are test code too, so that Clippy lets them unwrap.
#![cfg(test)]

use brant_flight::NavigationFrame;
use strapdown::nalgebra::Vector3;
use strapdown::uom::si::f64::{Angle, Length};
use strapdown::uom::si::{angle, length};
use strapdown::{Ecef, Geodetic, LatitudeLongitude, NavError, Position, Rot, TangentPlane, Vec3, earth_rate};

fn place() -> Geodetic {
    let place = LatitudeLongitude {
        latitude: Angle::new::<angle::degree>(45.0),
        longitude: Angle::new::<angle::degree>(10.0),
    };
    Geodetic::new(place, Length::new::<length::meter>(100.0)).unwrap()
}

/// In a room, 3 m north, 4 m west and 2 m up.
fn in_a_room() -> Vec3<Ecef, Position> {
    Vec3::from_si(Vector3::new(3.0, -4.0, -2.0))
}

#[test]
fn on_the_earth_it_says_what_strapdown_says() {
    let frame = NavigationFrame::default();
    assert_eq!(frame, NavigationFrame::Geodetic);
    let position = place().to_ecef();
    let found = Geodetic::from_ecef(&position).unwrap();
    assert_eq!(frame.plane_at(&position), Ok(TangentPlane::new(found)));
    assert_eq!(frame.height_of(&position), Ok(found.height()));
    assert_eq!(frame.ned_to_ecef(&position), Ok(found.ned_to_ecef()));
    assert_eq!(frame.earth_rate(), earth_rate());
}

#[test]
fn in_a_local_frame_the_numbers_are_the_coordinates() {
    let frame = NavigationFrame::Local;
    let plane = frame.plane_at(&in_a_room()).unwrap();
    assert!(plane.is_local());
    assert_eq!(plane.to_local(&in_a_room()), Vec3::zeros());
    let further_north = in_a_room() + Vec3::from_si(Vector3::x());
    assert_eq!(*plane.to_local(&further_north).si(), Vector3::x());
    assert_eq!(frame.height_of(&in_a_room()), Ok(Length::new::<length::meter>(2.0)));
    assert_eq!(
        frame.ned_to_ecef(&in_a_room()),
        Ok(Rot::from_raw(*Rot::<Ecef, Ecef>::identity().raw()))
    );
    assert_eq!(frame.earth_rate(), Vec3::zeros());
}

/// A map can have its origin far away. That is no place on the Earth either.
#[test]
fn a_local_position_is_never_taken_for_a_place() {
    let far = Vec3::from_si(Vector3::new(6_000_000.0, 2_000_000.0, -7.0));
    assert_eq!(
        NavigationFrame::Local.height_of(&far),
        Ok(Length::new::<length::meter>(7.0))
    );
    assert!(NavigationFrame::Local.plane_at(&far).unwrap().is_local());
    // Nor is one in a room, by a flight that is on the Earth.
    let geodetic = NavigationFrame::Geodetic;
    assert_eq!(geodetic.plane_at(&in_a_room()), Err(NavError::NearEarthCentre));
    assert_eq!(geodetic.height_of(&in_a_room()), Err(NavError::NearEarthCentre));
    assert_eq!(geodetic.ned_to_ecef(&in_a_room()), Err(NavError::NearEarthCentre));
}

#[test]
fn a_position_that_is_no_number_is_refused_in_both() {
    let nowhere = Vec3::from_si(Vector3::new(0.0, f64::NAN, 0.0));
    let error = NavError::NonFinite { what: "position" };
    for frame in [NavigationFrame::Geodetic, NavigationFrame::Local] {
        assert_eq!(frame.plane_at(&nowhere), Err(error));
        assert_eq!(frame.height_of(&nowhere), Err(error));
        assert_eq!(frame.ned_to_ecef(&nowhere), Err(error));
    }
}

#[test]
fn a_plane_says_which_frame_it_is_in() {
    let on_the_earth = TangentPlane::new(place());
    assert_eq!(NavigationFrame::of(&on_the_earth), NavigationFrame::Geodetic);
    // Its origin is the same, and only the plane knows that it is nowhere.
    let same_numbers = TangentPlane::local_at(place().to_ecef()).unwrap();
    for local in [TangentPlane::local(), same_numbers] {
        assert_eq!(NavigationFrame::of(&local), NavigationFrame::Local);
    }
}

//! The settings of the vehicle that a ground station can read, and set while the vehicle is disarmed.

use brant::mavlink::mavlink::dialects::common::{
    MavMessage, MavParamError, PARAM_REQUEST_LIST_DATA, PARAM_REQUEST_READ_DATA, PARAM_SET_DATA, PARAM_VALUE_DATA,
};
use brant::mavlink::{MOST_PARAMETERS, Parameter, ParameterRefusal, ParametersError, Settings, VehicleKind};

use crate::peer::Peer;

const LOOKAHEAD: Parameter = Parameter {
    name: "GUID_LOOKAHEAD",
    value: 12.5,
    can_be_set: true,
};
const FIXED: Parameter = Parameter {
    name: "FIXED",
    value: 3.0,
    can_be_set: false,
};

fn with_parameters(mut peer: Peer) -> Peer {
    peer.adapter.set_parameters(&[LOOKAHEAD, FIXED]).unwrap();
    peer
}

fn values(heard: &[MavMessage]) -> Vec<&PARAM_VALUE_DATA> {
    heard
        .iter()
        .map(|message| match message {
            MavMessage::PARAM_VALUE(value) => value,
            other => panic!("{other:?}"),
        })
        .collect()
}

fn the_error(heard: &[MavMessage]) -> MavParamError {
    let [MavMessage::PARAM_ERROR(error)] = heard else {
        panic!("{heard:?}");
    };
    error.error
}

fn set(peer: &mut Peer, name: &str, param_value: f32) {
    peer.send(&MavMessage::PARAM_SET(PARAM_SET_DATA {
        param_value,
        target_system: 1,
        target_component: 1,
        param_id: name.into(),
        ..PARAM_SET_DATA::default()
    }));
}

fn read(peer: &mut Peer, param_index: i16, name: &str) {
    peer.send(&MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
        param_index,
        target_system: 1,
        target_component: 1,
        param_id: name.into(),
    }));
}

#[test]
fn the_list_has_the_system_id_first_and_then_the_settings() {
    let mut peer = with_parameters(Peer::beside_a_flying_vehicle());
    peer.send(&MavMessage::PARAM_REQUEST_LIST(PARAM_REQUEST_LIST_DATA {
        target_system: 1,
        target_component: 1,
    }));
    let heard = peer.at_the_ground();
    let said: Vec<_> = values(&heard)
        .iter()
        .map(|value| {
            (
                value.param_id.to_str().unwrap().to_owned(),
                value.param_value,
                value.param_index,
                value.param_count,
            )
        })
        .collect();
    assert_eq!(
        said,
        [
            ("MAV_SYS_ID".to_owned(), 1.0, 0, 3),
            ("GUID_LOOKAHEAD".to_owned(), 12.5, 1, 3),
            ("FIXED".to_owned(), 3.0, 2, 3),
        ]
    );
}

#[test]
fn a_setting_is_read_by_its_name_or_its_index() {
    let mut peer = with_parameters(Peer::beside_a_flying_vehicle());
    read(&mut peer, -1, "GUID_LOOKAHEAD");
    read(&mut peer, 2, "");
    let heard = peer.at_the_ground();
    let names: Vec<_> = values(&heard)
        .iter()
        .map(|value| (value.param_id.to_str().unwrap().to_owned(), value.param_index))
        .collect();
    assert_eq!(names, [("GUID_LOOKAHEAD".to_owned(), 1), ("FIXED".to_owned(), 2)]);

    read(&mut peer, 3, "");
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST
    );
}

#[test]
fn a_disarmed_vehicle_is_asked_and_its_answer_is_passed_on() {
    let mut peer = with_parameters(Peer::beside_a_ready_vehicle());
    set(&mut peer, "GUID_LOOKAHEAD", 20.0);
    assert_eq!(peer.at_the_ground(), [], "nothing is said before the vehicle has it");
    let [wish] = peer.wishes[..] else {
        panic!("{:?}", peer.wishes);
    };
    assert_eq!((wish.name, wish.value), ("GUID_LOOKAHEAD", 20.0));

    peer.accept(&wish, 20.0);
    let heard = peer.at_the_ground();
    let [value] = values(&heard)[..] else {
        panic!("{heard:?}");
    };
    assert_eq!((value.param_value, value.param_index, value.param_count), (20.0, 1, 3));

    read(&mut peer, 1, "");
    let heard = peer.at_the_ground();
    assert_eq!(values(&heard)[0].param_value, 20.0, "it is remembered");
}

#[test]
fn a_value_that_the_vehicle_refuses_is_out_of_range_and_the_old_one_stays() {
    let mut peer = with_parameters(Peer::beside_a_ready_vehicle());
    set(&mut peer, "GUID_LOOKAHEAD", -1.0);
    let wish = peer.wishes[0];
    peer.refuse(&wish, ParameterRefusal::Value);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE
    );
    // The adapter hears of an arming a moment after the vehicle knows.
    peer.refuse(&wish, ParameterRefusal::NotNow);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED
    );
    read(&mut peer, 1, "");
    let heard = peer.at_the_ground();
    assert_eq!(values(&heard)[0].param_value, 12.5);
}

#[test]
fn nothing_is_set_while_the_vehicle_is_armed() {
    let mut peer = with_parameters(Peer::beside_a_flying_vehicle());
    set(&mut peer, "GUID_LOOKAHEAD", 20.0);
    assert_eq!(peer.wishes, []);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED
    );
}

#[test]
fn nothing_is_set_before_the_vehicle_is_heard_and_after_it_has_fallen_silent() {
    let mut peer = with_parameters(Peer::new(Settings::new(VehicleKind::Multirotor)));
    set(&mut peer, "GUID_LOOKAHEAD", 20.0);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED
    );
    let mut peer = with_parameters(Peer::beside_a_ready_vehicle());
    peer.wait_in_silence(10.0);
    peer.forget();
    set(&mut peer, "GUID_LOOKAHEAD", 20.0);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_PERMISSION_DENIED
    );
    assert_eq!(peer.wishes, []);
}

#[test]
fn an_answer_is_for_the_parameter_with_the_name_of_the_wish() {
    let mut peer = with_parameters(Peer::beside_a_ready_vehicle());
    set(&mut peer, "GUID_LOOKAHEAD", 20.0);
    let wish = peer.wishes[0];
    peer.adapter.set_parameters(&[FIXED, LOOKAHEAD]).unwrap();
    peer.accept(&wish, f32::NAN);
    assert_eq!(peer.at_the_ground(), [], "MAVLink can't say this value");
    peer.accept(&wish, 20.0);
    let heard = peer.at_the_ground();
    assert_eq!(
        (values(&heard)[0].param_value, values(&heard)[0].param_index),
        (20.0, 2)
    );

    peer.adapter.set_parameters(&[FIXED]).unwrap();
    peer.accept(&wish, 20.0);
    assert_eq!(peer.at_the_ground(), [], "it is gone");
    read(&mut peer, 1, "");
    assert_eq!(values(&peer.at_the_ground())[0].param_value, 3.0);
}

#[test]
fn what_cannot_be_set_and_what_is_no_number_is_refused_without_asking() {
    let mut peer = with_parameters(Peer::beside_a_ready_vehicle());
    set(&mut peer, "FIXED", 4.0);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_READ_ONLY
    );
    set(&mut peer, "GUID_LOOKAHEAD", f32::NAN);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_VALUE_OUT_OF_RANGE
    );
    set(&mut peer, "NOT_THERE", 4.0);
    assert_eq!(
        the_error(&peer.at_the_ground()),
        MavParamError::MAV_PARAM_ERROR_DOES_NOT_EXIST
    );
    assert_eq!(peer.wishes, []);
}

#[test]
fn a_list_that_cannot_be_said_over_mavlink_is_refused() {
    let named = |name| Parameter { name, ..LOOKAHEAD };
    let mut peer = Peer::beside_a_vehicle();
    let mut set = |parameters: &[Parameter]| peer.adapter.set_parameters(parameters);
    assert_eq!(set(&[named("")]), Err(ParametersError::Name("")));
    let long = "SEVENTEEN_LETTERS";
    assert_eq!(set(&[named(long)]), Err(ParametersError::Name(long)));
    assert_eq!(set(&[named("MAV_SYS_ID")]), Err(ParametersError::Name("MAV_SYS_ID")));
    assert_eq!(
        set(&[LOOKAHEAD, LOOKAHEAD]),
        Err(ParametersError::Name("GUID_LOOKAHEAD"))
    );
    let not_a_number = Parameter {
        value: f32::INFINITY,
        ..LOOKAHEAD
    };
    assert_eq!(set(&[not_a_number]), Err(ParametersError::Value("GUID_LOOKAHEAD")));
    assert_eq!(set(&[FIXED; MOST_PARAMETERS + 1]), Err(ParametersError::TooMany));
    assert_eq!(set(&[LOOKAHEAD]), Ok(()));
}

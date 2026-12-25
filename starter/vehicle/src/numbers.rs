//! What the vehicle is. These are the numbers of PX4's x500, a quadrotor of 2 kg. Put yours in their place.
//!
//! The simulator and the autopilot both take them from here.

/// The whole vehicle with its battery, in kg. Weigh it.
pub const MASS_KG: f64 = 2.0;
/// The inertia about the forward, right and down axes, in kg m^2. From the CAD model, or from how fast it swings when it
/// hangs on two strings.
pub const INERTIA_KG_M2: [f64; 3] = [0.0217, 0.0217, 0.0400];

/// How far each rotor is in front of or behind the centre of mass, and just as far to its right or left, in metres. For
/// an X frame, that is the distance between two motors on a diagonal, over 2.83.
pub const ROTOR_OFFSET_M: f64 = 0.174;
/// How far the rotors are above the centre of mass, in metres.
pub const ROTOR_HEIGHT_M: f64 = 0.06;
/// The highest speed of a rotor, in rad/s. Like the next two, from the test table of the motor and propeller.
pub const MAX_ROTOR_SPEED_RAD_S: f64 = 1000.0;
/// The thrust of one rotor at that speed, in newtons. All four should lift twice the weight.
pub const MAX_ROTOR_THRUST_N: f64 = 8.549;
/// The torque of a rotor about its axis over its thrust, in metres.
pub const TORQUE_PER_THRUST_M: f64 = 0.016;
/// The drag of one rotor at the highest speed over the airspeed, in N per m/s. If you don't know it, leave it.
pub const MAX_DRAG_PER_AIRSPEED: f64 = 0.080_642_8;
/// How long a rotor takes to get about two thirds of the way to a higher speed, and to a lower one, in seconds. Only the
/// simulator needs it.
pub const ROTOR_TIMES_S: [f64; 2] = [0.0125, 0.025];

/// The feet, from the centre of mass: to the front and back, to each side, and down, in metres.
pub const FEET_M: [f64; 3] = [0.125, 0.132, 0.227];

/// How quickly the vehicle corrects its velocity, in seconds. **This is the one number to tune:** the others that say how
/// the vehicle reacts follow from it, in [`autopilot`](crate::autopilot). `just tune` tries several.
pub const VELOCITY_TIME_S: f64 = 0.3;

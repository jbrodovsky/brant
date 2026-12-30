//! The Otter, a boat, and how it goes on a mission.

use brant_flight::{
    ControlFault, LostLimits, PathLaws, PidSteering, PropellerBoat, PropellerBoatPilot, PropellerSpeeds, otter,
};
use brant_mavlink::VehicleKind;
use brant_world::{Body, Current, Footprint, MovingWater, Surroundings, WavesTowards};
use strapdown::nalgebra::SVector;
use strapdown::uom::si::f64::{Angle, Length, Time, Velocity};
use strapdown::uom::si::{angle, length, time, velocity};
use strapdown::{HealthLimits, LinearVelocity, Micros, Ned, TangentPlane, Vec3};
use strapdown_physics::{
    Boat, BoatActuators, Earth, Environment, FlightDynamics, Seed, Simulator, SimulatorConfig, Water, Waves, Wind,
};

use super::error::{FlightError, Section};
use super::flight_record::ActuatorSettings;
use super::imu_failure::ImuFailures;
use super::local::{LocalFrame, LocalNavigation, LocalSite, LocalStyle};
use super::mission::{self, FenceOrigin, Orders, Setup, Site};
use super::mission_total::Medium;
use super::mission_vehicle::{Hold, MissionVehicle};
use super::navigation::EstimatorSetup;
use super::sources::Sources;
use super::summary::FlightSummary;
use super::vehicle::MissionStyle;
use super::world::{Outages, Start, date, stated};
use super::{sensors, take_part, warning_for};
use crate::around::{self, Around};
use crate::config::{BoatKind, CurrentConfig, SailConfig, SensorsConfig, StartConfig, WaterSource, WavesConfig};
use crate::extension::{Extension, RunStart, Table};
use crate::participation::Participation;
use strapdown_cli::magnetic_field::earth_magnetic_field;

/// The fastest that the Otter can go through the water and still steer, in m/s.
const FASTEST: f64 = 2.8;

/// The boat of Maritime Robotics.
#[derive(Debug)]
pub(super) struct Otter;

impl MissionVehicle for Otter {
    type World = Simulator<Boat, 2>;
    type Pilot = PropellerBoatPilot;
    type Law = PidSteering;

    const HOLD: Hold = Hold::Mooring;

    fn mission_style() -> MissionStyle {
        MissionStyle {
            speed: otter::manoeuvres().line_speed,
            landing_area: Length::default(),
            circles: false,
            medium: Medium::Water,
        }
    }

    /// It is 2 m long and 1.08 m wide.
    fn body() -> Body {
        let metres = Length::new::<length::meter>;
        Body {
            footprint: Footprint::Box {
                ahead: metres(1.0),
                aside: metres(0.54),
            },
            below: metres(0.3),
            above: metres(0.8),
        }
    }

    fn pilot() -> Result<PropellerBoatPilot, ControlFault> {
        PropellerBoatPilot::new(PropellerBoat::new(&otter::properties())?, otter::manoeuvres())
    }

    fn actuators_off() -> PropellerSpeeds {
        PropellerSpeeds::default()
    }

    fn path_laws(speed: Velocity) -> Result<PathLaws, ControlFault> {
        otter::path_laws(speed)
    }

    fn lost() -> LostLimits {
        otter::lost()
    }

    /// Its speed is that over the ground.
    fn ground_speed(speed: Velocity, _: Velocity) -> Velocity {
        speed
    }

    fn for_world(actuators: &PropellerSpeeds) -> BoatActuators {
        let PropellerSpeeds { left, right } = *actuators;
        BoatActuators { left, right }
    }

    fn for_log(actuators: &PropellerSpeeds) -> ActuatorSettings {
        ActuatorSettings::PropellerBoat(*actuators)
    }
}

/// Sails as `config` says.
pub(crate) fn run(config: &SailConfig) -> Result<FlightSummary, FlightError> {
    run_as(config, Participation::default())
}

/// [`run`], with an `extension` that takes part.
pub(crate) fn run_extended(
    config: &SailConfig,
    extension: &dyn Extension,
    table: Table,
) -> Result<FlightSummary, FlightError> {
    let plane = match &config.local_frame {
        Some(_) => TangentPlane::local(),
        None => Start::on_the_water(&start_of(config)?)?.plane,
    };
    let start = RunStart {
        seed: config.source.seed,
        plane,
    };
    run_as(config, take_part(extension, table, &start)?)
}

fn run_as(config: &SailConfig, participation: Participation) -> Result<FlightSummary, FlightError> {
    match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::fly::<Otter>(setup(config)?, orders(config)?, participation),
    }
}

/// Refuses what [`run`] would refuse. Nothing is written.
pub(crate) fn check(config: &SailConfig) -> Result<(), FlightError> {
    match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::check::<Otter>(&setup(config)?, orders(config)?),
    }
}

/// How long the trip takes and how large its log gets, if it is a long one.
pub(crate) fn warning(config: &SailConfig) -> Result<Option<String>, FlightError> {
    let still = Velocity::default();
    let (origin, speed) = if config.local_frame.is_some() {
        (FenceOrigin::OfTheFrame, otter::harbour_manoeuvres().line_speed)
    } else {
        let start = Start::on_the_water(&start_of(config)?)?;
        (FenceOrigin::At(start.place), Otter::mission_style().speed)
    };
    let expected: Time = match config.vehicle.kind {
        BoatKind::TwoPropellers => mission::expected::<Otter>(origin, speed, still, orders(config)?)?,
    };
    Ok(warning_for("trip", expected, &config.output))
}

/// The mission file, or the ground station.
pub(super) fn orders(config: &SailConfig) -> Result<Orders<'_>, FlightError> {
    let is_local = config.local_frame.is_some();
    mission::orders(
        config.mission.as_ref(),
        config.mavlink.as_ref(),
        is_local,
        VehicleKind::Boat,
    )
}

/// Where the boat is moored on the Earth.
fn start_of(config: &SailConfig) -> Result<StartConfig, FlightError> {
    let outages = [("gnss_outage", config.source.gnss_outage)];
    stated(config.source.start, || {
        LocalFrame::would_take(&config.estimator, &config.arming, config.sensors.as_ref(), &outages)
    })
}

pub(super) fn setup(config: &SailConfig) -> Result<Setup<'_, Otter>, FlightError> {
    if let Some(frame) = &config.local_frame {
        return setup_in_a_harbour(config, &LocalFrame::new(frame)?);
    }
    let start = Start::on_the_water(&start_of(config)?)?;
    let surroundings = surroundings(&config.source)?;
    let water = water(
        &surroundings,
        config.source.seed,
        start.plane,
        &Water::sea(start.place.height()),
    )?;
    let current = water.current.norm();
    check_current(current, Otter::mission_style().speed)?;
    let on_board = config.sensors_on_board();
    sensors::check_for_mission(&on_board, false)?;
    let suite = sensors::suite(&on_board, Sources::All, config.source.seed)?;
    let source = Section::new("[source]");
    let magnetic_field = earth_magnetic_field(&start.place.to_ecef(), date(config.source.date)?)
        .map_err(|error| source.refuse(error))?;
    let calm = Environment {
        earth: Earth::wgs84(),
        wind: Wind::Calm,
        magnetic_field,
    };
    let (below, stopped) = (start.below(), SVector::zeros());
    let boat = Boat::otter().map_err(|error| source.refuse(error))?;
    let moored = FlightDynamics::afloat(boat, calm, water.clone(), below, start.course, stopped, Micros(0))
        .map_err(|error| source.refuse(error))?
        .moored();
    let world = Simulator::new(moored, suite, BoatActuators::default(), SimulatorConfig::default())
        .map_err(|error| source.refuse(error))?;
    let around = Around {
        surroundings,
        plane: start.plane,
        ground: start.place.height(),
        body: Otter::body(),
        water: Some(water),
    };
    Ok(Setup {
        site: Site::OnTheEarth(start),
        world,
        around,
        law: otter::steering().map_err(|fault| Section::new("[vehicle]").refuse(fault))?,
        sources: Sources::All,
        outages: Outages::new(config.source.gnss_outage, None)?,
        imu_failures: ImuFailures::default(),
        wind_speed: current,
        estimator: estimator_setup(config, on_board),
        arming: &config.arming,
        guidance: &config.guidance,
        output: &config.output,
    })
}

/// The same where there is no Earth.
fn setup_in_a_harbour<'a>(config: &'a SailConfig, frame: &LocalFrame) -> Result<Setup<'a, Otter>, FlightError> {
    LocalFrame::check_outages(&[("gnss_outage", config.source.gnss_outage)])?;
    let vehicle = Section::new("[vehicle]");
    let on_board = config.sensors_on_board();
    frame.check_afloat(&on_board)?;
    let surroundings = surroundings(&config.source)?;
    let water = water(
        &surroundings,
        config.source.seed,
        TangentPlane::local(),
        &Water::fresh(frame.ground),
    )?;
    let current = water.current.norm();
    let style = harbour_style().map_err(|fault| vehicle.refuse(fault))?;
    check_current(current, style.speed)?;
    let calm = Environment {
        earth: Earth::local(),
        wind: Wind::Calm,
        magnetic_field: Vec3::zeros(),
    };
    let section = Section::new("[navigation]");
    let boat = Boat::otter().map_err(|error| section.refuse(error))?;
    let stopped = SVector::zeros();
    let moored = FlightDynamics::afloat(
        boat,
        calm,
        water.clone(),
        frame.place(),
        frame.heading,
        stopped,
        Micros(0),
    )
    .map_err(|error| section.refuse(error))?
    .moored();
    let suite = frame.suite(&on_board, config.source.seed)?;
    let world = Simulator::new(moored, suite, BoatActuators::default(), SimulatorConfig::default())
        .map_err(|error| section.refuse(error))?;
    let site = LocalSite::new(frame, world.state(), style).map_err(|error| section.refuse(error))?;
    Ok(Setup {
        site: Site::Local(Box::new(site)),
        world,
        around: Around {
            surroundings,
            plane: TangentPlane::local(),
            ground: Length::default(),
            body: Otter::body(),
            water: Some(water),
        },
        law: otter::steering().map_err(|fault| vehicle.refuse(fault))?,
        sources: Sources::All,
        outages: frame.outages(),
        imu_failures: ImuFailures::default(),
        wind_speed: current,
        estimator: estimator_setup(config, on_board),
        arming: &config.arming,
        guidance: &config.guidance,
        output: &config.output,
    })
}

fn estimator_setup(config: &SailConfig, sensors: SensorsConfig) -> EstimatorSetup<'_> {
    EstimatorSetup {
        config: &config.estimator,
        for_every_imu: &config.for_every_imu,
        sensors,
        date: config.source.date,
    }
}

fn harbour_style() -> Result<LocalStyle<PropellerBoatPilot>, ControlFault> {
    let manoeuvres = otter::harbour_manoeuvres();
    let boat = PropellerBoat::new(&otter::properties())?;
    Ok(LocalStyle {
        speed: manoeuvres.line_speed,
        pilot: PropellerBoatPilot::new(boat, manoeuvres)?,
        health: HealthLimits::default(),
        lost: otter::harbour_lost(),
        return_height: Length::default(),
        navigation: LocalNavigation::OnWater,
    })
}

/// What is around the boat, with the current and the waves of the `source`, whichever file says them.
fn surroundings(source: &WaterSource) -> Result<Surroundings, FlightError> {
    let section = Section::new("[source]");
    let mut surroundings = around::read(source.surroundings.as_deref())
        .map_err(|error| section.refuse(format!("surroundings: {error}")))?;
    let is_stated = source.waves.is_some() || source.current != CurrentConfig::default();
    if surroundings.water.is_some() && is_stated {
        let problem = "surroundings: the file has a `[water]` too, so leave out `current` and `waves` here";
        return Err(section.refuse(problem));
    }
    surroundings.water.get_or_insert_with(|| water_of(source));
    Ok(surroundings)
}

fn water_of(source: &WaterSource) -> MovingWater {
    let CurrentConfig {
        to_north_m_s,
        to_east_m_s,
    } = source.current;
    MovingWater {
        current: Current {
            to_north_m_s,
            to_east_m_s,
        },
        waves: source.waves.map(
            |WavesConfig {
                 height_m,
                 period_s,
                 towards_deg,
             }| WavesTowards {
                height_m,
                period_s,
                towards_deg,
            },
        ),
    }
}

/// This `water` with the current and the waves of the `surroundings`, which begin at the origin of the `plane`.
fn water(surroundings: &Surroundings, seed: u64, plane: TangentPlane, water: &Water) -> Result<Water, FlightError> {
    let MovingWater { current, waves } = surroundings.water.unwrap_or_default();
    let section = Section::new("[source.current]");
    let current: Vec3<Ned, LinearVelocity> = Vec3::north_east_down::<velocity::meter_per_second>(
        section.finite("to_north_m_s", current.to_north_m_s)?,
        section.finite("to_east_m_s", current.to_east_m_s)?,
        0.0,
    );
    let waves = waves.map(|config| self::waves(config, plane, seed)).transpose()?;
    Ok(Water {
        current,
        waves,
        ..water.clone()
    })
}

fn waves(config: WavesTowards, plane: TangentPlane, seed: u64) -> Result<Waves, FlightError> {
    let section = Section::new("[source.waves]");
    let WavesTowards {
        height_m,
        period_s,
        towards_deg,
    } = config;
    let towards = Angle::new::<angle::degree>(section.within("towards_deg", towards_deg, &(-360.0..=360.0))?);
    let height = Length::new::<length::meter>(section.zero_or_more("height_m", height_m)?);
    let period = Time::new::<time::second>(section.more_than_zero("period_s", period_s)?);
    Waves::on_plane(plane, towards, height, period, Seed::single(seed)).map_err(|error| section.refuse(error))
}

/// Refuses a current against which the boat can't keep the `speed` of its missions.
fn check_current(current: Velocity, speed: Velocity) -> Result<(), FlightError> {
    let number = |speed: Velocity| speed.get::<velocity::meter_per_second>();
    let (current, speed) = (number(current), number(speed));
    if current + speed <= FASTEST {
        return Ok(());
    }
    Err(Section::new("[source.current]").refuse(format!(
        "it flows at {current:.1} m/s. The boat goes {FASTEST:.1} m/s through the water at most, and its missions need \
         {speed:.1} m/s over the ground against it"
    )))
}

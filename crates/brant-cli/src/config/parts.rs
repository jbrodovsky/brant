//! Sensors of one's own: a config names a file of parts, and then a part of it as one of strapdown's catalogue.

use std::borrow::Cow;
use std::fmt::{self, Display};
use std::fs;
use std::marker::PhantomData;
use std::path::{Path, PathBuf};

use serde::de::value::{MapAccessDeserializer, StrDeserializer};
use serde::de::{DeserializeOwned, Error, MapAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};
use strapdown_cli::parts::{BaroSection, GnssSection, ImuPart, ImuSection, MagSection, Parts};
use strapdown_cli::replay::OwnStates;
use strapdown_physics::ImuModel;
use toml::de::{DeTable, DeValue, ValueDeserializer};
use toml::{Spanned, Table, Value};

use super::{BaroModel, ConfigError, GnssModel, MagModel, text_of};
use crate::extension::BlockKind;

/// The key of a config that names the file.
const KEY: &str = "parts";

/// What a config file has for the [extension](crate::extension) of the program.
#[derive(Default)]
pub(super) struct OfTheExtension {
    /// Its table.
    pub table: Option<Table>,
    /// The states that one of its blocks makes.
    pub own_states: Option<OwnStates>,
}

/// What is to be otherwise than in a config file, before it is read.
#[derive(Clone, Copy)]
enum Change<'a> {
    Nothing,
    /// A `number` is under this `key`.
    Number {
        key: &'a str,
        number: &'a str,
    },
    /// The table of this `name` is taken out, and that of one of the `blocks`.
    Without {
        name: &'a str,
        blocks: &'a [BlockKind],
    },
}

/// Reads the config file at `path`, with the parts from the file that its `parts` names.
pub(super) fn read_file<C: DeserializeOwned>(path: &Path) -> Result<C, ConfigError> {
    read_changed(path, &text_of(path)?, Change::Nothing).map(|(config, _)| config)
}

/// The same, and takes out the table of this `name`, if there is one, and that of the one block of `[estimator.blocks]` that is one of
/// `blocks`.
pub(super) fn read_file_and<C: DeserializeOwned>(
    path: &Path,
    name: &str,
    blocks: &[BlockKind],
) -> Result<(C, OfTheExtension), ConfigError> {
    read_changed(path, &text_of(path)?, Change::Without { name, blocks })
}

/// Takes the table `key` out.
fn take_table(table: &mut DeTable<'_>, key: &str) -> Result<Option<Table>, toml::de::Error> {
    let taken = table.remove(key);
    taken
        .map(|taken| Table::deserialize(ValueDeserializer::from(taken)))
        .transpose()
}

/// Takes the tables of these `blocks` out of `[estimator.blocks]`, and makes the states of the only one.
fn take_block(config: &mut DeTable<'_>, blocks: &[BlockKind]) -> Result<Option<OwnStates>, toml::de::Error> {
    let within = config.get_mut("estimator").and_then(table_mut);
    let Some(chosen) = within.and_then(|estimator| table_mut(estimator.get_mut("blocks")?)) else {
        return Ok(None);
    };
    let mut own: Option<(&str, OwnStates)> = None;
    for block in blocks {
        let key = block.key();
        let about_it = |cause: &dyn Display| {
            let cause = cause.to_string();
            Error::custom(format!("[estimator.blocks.{key}]: {}", cause.trim_end()))
        };
        let Some(settings) = take_table(chosen, key).map_err(|cause| about_it(&cause))? else {
            continue;
        };
        if let Some((other, _)) = own {
            let refusal = format!("a filter has room for one block of one's own, and `{other}` is one too");
            return Err(about_it(&refusal));
        }
        own = Some((key, block.states(settings).map_err(|cause| about_it(&cause))?));
    }
    Ok(own.map(|(_, states)| states))
}

/// Reads the config file at `path` as [`read_file`] does, with `number` under `key`, which has a point after the name of each section: `estimator.imu_noise_scale`. In a
/// list of sections, each gets the number.
pub(super) fn read_file_with<C: DeserializeOwned>(path: &Path, key: &str, number: f64) -> Result<C, ConfigError> {
    // A whole number is written without a point, because it may be meant for a key that counts something.
    let number = number.to_string();
    read_changed(path, &text_of(path)?, Change::Number { key, number: &number }).map(|(config, _)| config)
}

/// Puts `number` into `table` under `key`. `None` if there is no such section.
fn put<'a>(table: &mut DeTable<'a>, key: &'a str, number: &Spanned<DeValue<'a>>) -> Option<()> {
    let Some((section, rest)) = key.split_once('.') else {
        table.insert(Spanned::new(number.span(), Cow::Borrowed(key)), number.clone());
        return Some(());
    };
    match table.get_mut(section)?.get_mut() {
        DeValue::Table(table) => put(table, rest, number),
        DeValue::Array(tables) => tables
            .iter_mut()
            .try_for_each(|table| put(table_mut(table)?, rest, number)),
        _ => None,
    }
}

/// Reads the `text` of the config file at `path`, with the parts and this `change`.
fn read_changed<C: DeserializeOwned>(
    path: &Path,
    text: &str,
    change: Change<'_>,
) -> Result<(C, OfTheExtension), ConfigError> {
    let refuse = |mut cause: toml::de::Error| {
        // So that the message shows the line.
        cause.set_input(Some(text));
        ConfigError::Toml {
            path: path.to_owned(),
            cause,
        }
    };
    let mut config = DeTable::parse(text).map_err(refuse)?;
    let parts = match config.get_mut().remove(KEY) {
        None => String::new(),
        Some(file) => written(&file_of(file).map_err(refuse)?)?,
    };
    let parts = DeTable::parse(&parts).map_err(refuse)?;
    put_parts(config.get_mut(), parts.get_ref());
    let mut taken = OfTheExtension::default();
    match change {
        Change::Nothing => {}
        Change::Number { key, number } => {
            let number = DeValue::parse(number).map_err(refuse)?;
            put(config.get_mut(), key, &number)
                .ok_or_else(|| refuse(Error::custom(format!("there is no section for `{key}`"))))?;
        }
        Change::Without { name, blocks } => {
            taken.table = take_table(config.get_mut(), name).map_err(refuse)?;
            taken.own_states = take_block(config.get_mut(), blocks).map_err(refuse)?;
        }
    }
    let config = C::deserialize(toml::Deserializer::from(config)).map_err(refuse)?;
    Ok((config, taken))
}

/// The files that decide on a run: the `config` itself, the file of parts that it names, its sensor package, and the file of parts that
/// the package names. Nothing that the run writes may replace them. Of a file that can't be read, only the path is there.
pub(crate) fn files_of(config: &Path) -> Vec<PathBuf> {
    let mut files = vec![config.to_owned()];
    let named_in = |path: &Path| {
        fs::read_to_string(path)
            .ok()
            .and_then(|text| text.parse::<Table>().ok())
    };
    let Some(table) = named_in(config) else {
        return files;
    };
    let file_in = |table: &Table, key: &str| table.get(key).and_then(Value::as_str).map(PathBuf::from);
    files.extend(file_in(&table, KEY));
    let sensors = table.get("sensors").and_then(Value::as_table);
    if let Some(package) = sensors.and_then(|sensors| file_in(sensors, "file")) {
        files.extend(named_in(&package).and_then(|package| file_in(&package, KEY)));
        files.push(package);
    }
    files
}

/// Refuses a file of parts that nobody has read, and names the `reader` that does.
pub(super) fn refuse_unread(file: Option<&Path>, reader: &str) -> Result<(), String> {
    file.map_or(Ok(()), |file| {
        Err(format!(
            "`parts` names the file {}, which only `{reader}` reads",
            file.display()
        ))
    })
}

fn file_of(value: Spanned<DeValue<'_>>) -> Result<PathBuf, toml::de::Error> {
    PathBuf::deserialize(ValueDeserializer::from(value))
}

/// The parts in the `file`, each number under the one key that its kind reads.
fn written(file: &Path) -> Result<String, ConfigError> {
    #[derive(Serialize)]
    struct Sections {
        imu: Vec<ImuSection>,
        gnss: Vec<GnssSection>,
        baro: Vec<BaroSection>,
        mag: Vec<MagSection>,
    }

    let Parts { imu, gnss, baro, mag } = Parts::read(file).map_err(ConfigError::Parts)?;
    let sections = Sections { imu, gnss, baro, mag };
    toml::to_string(&sections).map_err(|cause| ConfigError::Toml {
        path: file.to_owned(),
        cause: Error::custom(cause),
    })
}

/// Puts the table of a part wherever a config, or the file of a sensor package, has its name.
fn put_parts<'a>(config: &mut DeTable<'a>, parts: &DeTable<'a>) {
    if let Some(estimator) = config.get_mut("estimator").and_then(table_mut) {
        put_part(estimator, "imu", parts, "imu");
    }
    if let Some(sensors) = config.get_mut("sensors").and_then(table_mut) {
        put_sensors(sensors, parts);
    }
    put_sensors(config, parts);
}

fn put_sensors<'a>(sensors: &mut DeTable<'a>, parts: &DeTable<'a>) {
    match sensors.get_mut("imu").map(Spanned::get_mut) {
        Some(DeValue::Array(imus)) => imus
            .iter_mut()
            .filter_map(table_mut)
            .for_each(|imu| put_imu(imu, parts)),
        Some(DeValue::Table(imu)) => put_imu(imu, parts),
        _ => {}
    }
    for sensor in ["gnss", "baro", "mag"] {
        if let Some(section) = sensors.get_mut(sensor).and_then(table_mut) {
            put_part(section, "model", parts, sensor);
        }
    }
}

fn put_imu<'a>(imu: &mut DeTable<'a>, parts: &DeTable<'a>) {
    put_part(imu, "model", parts, "imu");
    if let Some(told) = imu.get_mut("estimator").and_then(table_mut) {
        put_part(told, "imu", parts, "imu");
    }
}

fn table_mut<'t, 'a>(value: &'t mut Spanned<DeValue<'a>>) -> Option<&'t mut DeTable<'a>> {
    match value.get_mut() {
        DeValue::Table(table) => Some(table),
        _ => None,
    }
}

/// Replaces the name that the `section` has under `key` by the part of this `kind` that has it, if there is one.
fn put_part<'a>(section: &mut DeTable<'a>, key: &str, parts: &DeTable<'a>, kind: &str) {
    let Some(value) = section.get_mut(key) else {
        return;
    };
    let of_this_kind = parts.get(kind).and_then(|parts| parts.get_ref().as_array());
    let has_the_name = |part: &&Spanned<DeValue<'a>>| {
        let name = part.get_ref().get("name").and_then(|name| name.get_ref().as_str());
        name.is_some() && name == value.get_ref().as_str()
    };
    if let Some(part) = of_this_kind.and_then(|parts| parts.iter().find(has_the_name)) {
        // The place is that of the name, so that an error about the part shows the line of the config.
        *value = Spanned::new(value.span(), part.get_ref().clone());
    }
}

/// A sensor that a config names: one of the catalogue, or one from a file.
pub(super) trait NamedPart: Sized {
    /// What a file says of it.
    type Section: DeserializeOwned;
    /// What it is, for an error.
    const KIND: &'static str;

    /// The one of the catalogue that has this name.
    fn known(name: &str) -> Option<Self>;
    /// The names in the catalogue.
    fn names() -> Vec<&'static str>;
    /// The one that a file describes. The error says which number it lacks.
    fn from_section(section: &Self::Section) -> Result<Self, String>;
}

impl NamedPart for ImuPart {
    type Section = ImuSection;
    const KIND: &'static str = "IMU";

    fn known(name: &str) -> Option<Self> {
        ImuModel::from_name(name).map(Self::Model)
    }

    fn names() -> Vec<&'static str> {
        ImuModel::ALL.map(ImuModel::name).to_vec()
    }

    fn from_section(section: &ImuSection) -> Result<Self, String> {
        section.part()
    }
}

/// One of an enum that a file has by its name, without the variant for one's own.
fn by_name<'de, P: Deserialize<'de>>(name: &'de str) -> Option<P> {
    P::deserialize(StrDeserializer::<serde::de::value::Error>::new(name)).ok()
}

impl NamedPart for GnssModel {
    type Section = GnssSection;
    const KIND: &'static str = "GNSS receiver";

    fn known(name: &str) -> Option<Self> {
        by_name(name)
    }

    fn names() -> Vec<&'static str> {
        vec!["zedf9p-rtk"]
    }

    fn from_section(section: &GnssSection) -> Result<Self, String> {
        section.part().map(Self::Own)
    }
}

impl NamedPart for BaroModel {
    type Section = BaroSection;
    const KIND: &'static str = "barometer";

    fn known(name: &str) -> Option<Self> {
        by_name(name)
    }

    fn names() -> Vec<&'static str> {
        vec!["bmp388"]
    }

    fn from_section(section: &BaroSection) -> Result<Self, String> {
        section.part().map(Self::Own)
    }
}

impl NamedPart for MagModel {
    type Section = MagSection;
    const KIND: &'static str = "magnetometer";

    fn known(name: &str) -> Option<Self> {
        by_name(name)
    }

    fn names() -> Vec<&'static str> {
        vec!["rm3100"]
    }

    fn from_section(section: &MagSection) -> Result<Self, String> {
        section.part().map(Self::Own)
    }
}

/// Reads a part: the name of one in the catalogue, or the table that [`read_file`] has put in the place of another name.
pub(super) fn part<'de, P: NamedPart, D: Deserializer<'de>>(deserializer: D) -> Result<P, D::Error> {
    struct NameOrTable<P>(PhantomData<P>);

    impl<'de, P: NamedPart> Visitor<'de> for NameOrTable<P> {
        type Value = P;

        fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            write!(f, "the name of a part: the {}", P::KIND)
        }

        fn visit_str<E: Error>(self, name: &str) -> Result<P, E> {
            P::known(name).ok_or_else(|| {
                let (kind, known) = (P::KIND, P::names().join("`, `"));
                E::custom(format!(
                    "unknown {kind} `{name}`, expected one of `{known}`, or a part from the file that `parts` names"
                ))
            })
        }

        fn visit_map<A: MapAccess<'de>>(self, table: A) -> Result<P, A::Error> {
            let section = P::Section::deserialize(MapAccessDeserializer::new(table))?;
            P::from_section(&section).map_err(A::Error::custom)
        }
    }

    deserializer.deserialize_any(NameOrTable(PhantomData))
}

/// As [`part`], for a key that can be left out.
pub(super) fn optional_part<'de, P: NamedPart, D: Deserializer<'de>>(deserializer: D) -> Result<Option<P>, D::Error> {
    part(deserializer).map(Some)
}

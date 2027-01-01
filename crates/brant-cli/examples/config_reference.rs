//! Generates JSON Schemas and references from the config source and its doc comments.

#![recursion_limit = "512"]

use std::error::Error;
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use schemars::JsonSchema;
use schemars::generate::SchemaSettings;
use schemars::transform::{ReplaceBoolSchemas, ReplaceConstValue};
use serde_json::{Value, json};

include!(concat!(env!("OUT_DIR"), "/config_schema_model.rs"));

fn main() -> Result<(), Box<dyn Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docs/reference");
    fs::create_dir_all(&root)?;
    for (kind, schema) in schemas()? {
        fs::write(
            root.join(format!("{kind}.schema.json")),
            format!("{}\n", serde_json::to_string_pretty(&schema)?),
        )?;
        fs::write(root.join(format!("config-{kind}.md")), reference(&kind, &schema)?)?;
    }
    Ok(())
}

/// Taplo's documented schema contract is Draft 4. Lower schemars' output to that dialect.
fn generated_schema<T: JsonSchema>() -> Result<Value, serde_json::Error> {
    let settings = SchemaSettings::draft07()
        .with(|settings| settings.meta_schema = Some("http://json-schema.org/draft-04/schema#".into()))
        .with_transform(ReplaceConstValue::default())
        .with_transform(ReplaceBoolSchemas::default());
    serde_json::to_value(settings.into_generator().into_root_schema_for::<T>())
}

fn schemas() -> Result<Vec<(String, Value)>, Box<dyn Error>> {
    [
        ("fly", generated_schema::<FlightFile>()?),
        ("drive", generated_schema::<DriveSections>()?),
        ("sail", generated_schema::<SailFile>()?),
        ("plan", generated_schema::<RouteConfig>()?),
        ("mission", generated_schema::<MissionConfig>()?),
        ("surroundings", generated_schema::<Surroundings>()?),
    ]
    .into_iter()
    .map(|(kind, mut schema)| {
        let title = schema
            .get("title")
            .and_then(Value::as_str)
            .unwrap_or_default()
            .to_owned();
        enrich(&mut schema, &title);
        tell_of_states(&mut schema)?;
        if let Some(definitions) = schema.get_mut("definitions").and_then(Value::as_object_mut) {
            for (name, definition) in definitions {
                enrich(definition, name);
            }
        }
        Ok((kind.to_owned(), schema))
    })
    .collect()
}

fn enrich(schema: &mut Value, name: &str) {
    let defaults = defaults();
    let default_fields = defaults.get(name);
    let mut optional = Vec::new();
    if let Some(properties) = schema.get_mut("properties").and_then(Value::as_object_mut) {
        for (key, property) in properties {
            if let Some(default) = default_fields.and_then(|fields| fields.get(key)) {
                property["default"] = default.clone();
                optional.push(key.clone());
            }
            if key == "date" {
                property["format"] = json!("date");
            }
            if name.starts_with("GuidanceConfig::")
                && let Some(parameter) = brant_cli::config::guidance_parameter(key)
            {
                // A ground station reads and sets it under this name.
                property["x-parameter"] = json!(parameter);
                let described = property.get("description").and_then(Value::as_str).unwrap_or_default();
                property["description"] = json!(format!("{described}\nMAVLink parameter: `{parameter}`."));
            }
            if name == "SensorsConfig" && key == "imu" {
                *property = json!({"description": property.get("description"), "default": [], "anyOf": [
                    {"$ref": "#/definitions/ImuConfig"},
                    {"type": "array", "items": {"$ref": "#/definitions/ImuConfig"}}
                ]});
            }
            if let Some(kind) = part_of(name, key) {
                allow_own_part(property, kind);
            }
            if let Some(usual) = usual_walk(name, key) {
                // What a part of one's own states wins over it, so that it isn't the `default`.
                property["x-usual"] = json!(usual);
            }
        }
    }
    if let Some(required) = schema.get_mut("required").and_then(Value::as_array_mut) {
        required.retain(|key| !optional.iter().any(|optional| key.as_str() == Some(optional)));
    }
    if schema
        .get("required")
        .and_then(Value::as_array)
        .is_some_and(Vec::is_empty)
        && let Some(object) = schema.as_object_mut()
    {
        object.remove("required");
    }
    if let Some(variants) = schema.get_mut("oneOf").and_then(Value::as_array_mut) {
        for variant in variants {
            let tag = variant
                .get("properties")
                .and_then(|properties| properties.get("kind"))
                .and_then(|kind| kind.get("enum"))
                .and_then(Value::as_array)
                .and_then(|values| values.first())
                .and_then(Value::as_str)
                .map(str::to_owned);
            if let Some(tag) = tag {
                enrich(variant, &format!("{name}::{tag}"));
            }
        }
    }
}

/// Says at each switch of an estimator which states it adds to the filter.
fn tell_of_states(schema: &mut Value) -> Result<(), Box<dyn Error>> {
    let settings = schema.pointer_mut("/definitions/EstimatorConfig/properties");
    for (key, property) in settings.and_then(Value::as_object_mut).into_iter().flatten() {
        if property.get("type").and_then(Value::as_str) != Some("boolean") {
            continue;
        }
        let added = brant_cli::states::added_by(key)?;
        if added.is_empty() {
            continue;
        }
        let words: Vec<_> = (added.iter())
            .map(|added| format!("{} ({})", added.block, added.states))
            .collect();
        let described = property.get("description").and_then(Value::as_str).unwrap_or_default();
        property["description"] = json!(format!(
            "{described}\nWith it, the filter has these states, too: {}.",
            words.join(", ")
        ));
        property["x-states"] = json!(added);
    }
    Ok(())
}

/// The kind of part that this key names, as the table of a file of parts is called.
fn part_of(name: &str, key: &str) -> Option<&'static str> {
    match (name, key) {
        ("ImuConfig", "model") | ("EstimatorConfig" | "ToldImuConfig", "imu") => Some("imu"),
        ("GnssConfig", "model") => Some("gnss"),
        ("BaroConfig", "model") => Some("baro"),
        ("MagConfig", "model") => Some("mag"),
        _ => None,
    }
}

/// The random walk of a bias for an IMU whose part states none.
fn usual_walk(name: &str, key: &str) -> Option<f64> {
    let usual = brant_cli::config::ImuConfig::default();
    match (name, key) {
        ("ImuConfig", "accel_bias_walk_m_s2_per_sqrt_s") => Some(usual.accel_bias_walk()),
        ("ImuConfig", "gyro_bias_walk_rad_s_per_sqrt_s") => Some(usual.gyro_bias_walk()),
        _ => None,
    }
}

/// Lets a key have the name of a part from the file that `parts` names, beside those of the catalogue.
fn allow_own_part(property: &mut Value, kind: &str) {
    let of_an_imu = || vec![json!({"enum": strapdown_physics::ImuModel::ALL.map(strapdown_physics::ImuModel::name)})];
    let known = property.get("anyOf").and_then(Value::as_array);
    let mut names = known.map_or_else(of_an_imu, Clone::clone);
    names.push(json!({"type": "string"}));
    if let Some(property) = property.as_object_mut() {
        property.remove("type");
        property.insert("anyOf".to_owned(), json!(names));
        property.insert("x-part".to_owned(), json!(kind));
    }
}

fn reference(kind: &str, schema: &Value) -> Result<String, std::fmt::Error> {
    let purpose = match kind {
        "mission" => {
            "Every key accepted in a mission file is listed below. `brant fly` and `brant sail` read such a file, and write one if they \
             plan a route."
                .to_owned()
        }
        "surroundings" => {
            "Every key accepted in the file that `surroundings` names in a config for `brant fly`, `brant drive` or `brant sail` is \
             listed below."
                .to_owned()
        }
        "plan" => "This is the flight route file that `brant fly` can load from `[route].file`.".to_owned(),
        _ => format!("Every key accepted by `brant {kind}` for simulation, replay or hardware capture is listed below."),
    };
    let mut text = format!(
        "# `{kind}` config\n\n<!-- Generated by just docs-gen-config. Edit the config types and their doc comments. -->\n\n## Purpose\n\n{purpose}\n\n## Format\n\nThe input is TOML. Paths are relative to the working directory. Unknown keys are errors. A required key has no default; `null` means omit the key (TOML has no null). Defaults that depend on a vehicle, sensor model or other setting are explained in the description. Schemas check the file shape and the command checks relationships between settings.\n\n## Keys\n\n"
    );
    if matches!(kind, "fly" | "sail") {
        text.push_str("When `[sensors]` is present, omitted estimator settings inherit the IMU model, vibration scale and bias walks, GNSS lever arm, and whether barometer and magnetometer measurements are enabled. With a sensor section and barometer use enabled, the barometer bias walk defaults to 12 m/√h. The defaults in the estimator table apply before that inheritance. Late measurements default to `rollback`.\n\n");
    }
    render_object(&mut text, schema, "Top level")?;
    if let Some(definitions) = schema.get("definitions").and_then(Value::as_object) {
        for (name, definition) in definitions {
            render_object(&mut text, definition, name)?;
        }
    }
    write!(
        text,
        "## Editor completion\n\nDownload the [JSON Schema]({kind}.schema.json) beside your config and add this first line, using [Taplo’s schema directive](https://taplo.tamasfe.dev/configuration/directives.html#the-schema-directive), supported by Taplo and the Even Better TOML extension:\n\n```toml\n#:schema ./{kind}.schema.json\n```\n\nThe schema path is relative to the TOML file. In a checkout, use the relative path to `docs/reference/{kind}.schema.json` instead. With Taplo installed, check it with `taplo check your-config.toml`. Each table below names the type used by the parent key; `kind` selects an enum variant, and arrays of tables use `[[name]]`.\n\n## Regeneration\n\nRun `just docs-gen-config` after changing a config type or its doc comments. `just docs-check` checks generated files for drift as part of the combined reference generation.\n"
    )?;
    Ok(text)
}

fn render_object(text: &mut String, schema: &Value, name: &str) -> std::fmt::Result {
    writeln!(text, "### {name}\n")?;
    if let Some(description) = schema.get("description").and_then(Value::as_str) {
        // Rust documentation links have no target in MkDocs; retain their visible text.
        writeln!(text, "{}\n", clean(description))?;
    }
    if let Some(properties) = schema.get("properties").and_then(Value::as_object) {
        writeln!(
            text,
            "| Key | Type / values | Default | Unit | Description |\n| --- | --- | --- | --- | --- |"
        )?;
        for (key, property) in properties {
            let required = schema
                .get("required")
                .and_then(Value::as_array)
                .is_some_and(|keys| keys.iter().any(|value| value.as_str() == Some(key)));
            let default = property.get("default").map_or_else(
                || {
                    if required {
                        "required".to_owned()
                    } else {
                        "omit; see description".to_owned()
                    }
                },
                Value::to_string,
            );
            writeln!(
                text,
                "| `{key}` | {} | `{}` | {} | {} |",
                clean(&type_description(property)),
                clean(&default),
                unit(key),
                clean(
                    property
                        .get("description")
                        .and_then(Value::as_str)
                        .unwrap_or("Selects this variant.")
                )
            )?;
        }
        text.push('\n');
    }
    if let Some(variants) = schema
        .get("oneOf")
        .or_else(|| schema.get("anyOf"))
        .and_then(Value::as_array)
    {
        for (index, variant) in variants.iter().enumerate() {
            render_object(text, variant, &format!("{name} variant {}", index.saturating_add(1)))?;
        }
    }
    if schema.get("properties").is_none() && schema.get("oneOf").is_none() && schema.get("anyOf").is_none() {
        writeln!(text, "{}\n", type_description(schema))?;
    }
    Ok(())
}

fn type_description(schema: &Value) -> String {
    if let Some(reference) = schema.get("$ref").and_then(Value::as_str) {
        return reference.trim_start_matches("#/definitions/").to_owned();
    }
    if let Some(values) = schema.get("enum").or_else(|| schema.get("const")) {
        return values.to_string();
    }
    if let Some(items) = schema.get("items") {
        return format!("array of {}", type_description(items));
    }
    if let Some(variants) = schema
        .get("allOf")
        .or_else(|| schema.get("anyOf"))
        .or_else(|| schema.get("oneOf"))
        .and_then(Value::as_array)
    {
        return variants.iter().map(type_description).collect::<Vec<_>>().join(" or ");
    }
    schema.get("type").map_or_else(
        || "table".to_owned(),
        |value| value.as_str().map_or_else(|| value.to_string(), str::to_owned),
    )
}

/// The text of a doc comment without its examples, which are code for those who use the crate.
fn without_examples(text: &str) -> String {
    let mut is_code = false;
    let lines = text.lines().filter(|line| {
        let is_fence = line.trim_start().starts_with("```");
        is_code ^= is_fence;
        !(is_code || is_fence || line.trim_start().starts_with("# Examples"))
    });
    lines.collect::<Vec<_>>().join("\n").trim().to_owned()
}

fn clean(text: &str) -> String {
    let mut text = without_examples(text);
    while let Some(middle) = text.find("](") {
        let Some(start) = text.get(..middle).and_then(|prefix| prefix.rfind('[')) else {
            break;
        };
        let Some(end) = text
            .get(middle..)
            .and_then(|suffix| suffix.find(')'))
            .map(|offset| middle.saturating_add(offset))
        else {
            break;
        };
        let Some(label) = text.get(start.saturating_add(1)..middle).map(str::to_owned) else {
            break;
        };
        text.replace_range(start..end.saturating_add(1), &label);
    }
    text.replace('|', "\\|")
        .replace('\n', " ")
        .replace("[`", "`")
        .replace("`]", "`")
}

fn unit(key: &str) -> &'static str {
    if matches!(key, "folder" | "file" | "rooms" | "surroundings" | "path") {
        return "path";
    }
    if key == "date" {
        return "calendar date";
    }
    if key.ends_with("_n_m_s_per_rad") {
        "N m s/rad"
    } else if key.ends_with("_n_m_per_rad") {
        "N m/rad"
    } else if key.ends_with("_n_s_per_m") {
        "N s/m"
    } else if key.ends_with("_n_per_m") {
        "N/m"
    } else if key.ends_with("_m_s2_per_sqrt_hz") {
        "m/s²/√Hz"
    } else if key.ends_with("_rad_s_per_sqrt_hz") {
        "rad/s/√Hz"
    } else if key.ends_with("_m_s2_per_sqrt_s") {
        "m/s²/√s"
    } else if key.ends_with("_rad_s_per_sqrt_s") {
        "rad/s/√s"
    } else if key.ends_with("_m_s_per_sqrt_s") {
        "m/s/√s"
    } else if key.ends_with("_m_per_sqrt_h") {
        "m/√h"
    } else if key.ends_with("_ut_per_sqrt_h") {
        "µT/√h"
    } else if key.ends_with("_m_s2") {
        "m/s²"
    } else if key.ends_with("_rad_s2") {
        "rad/s²"
    } else if key.ends_with("_rad_s") {
        "rad/s"
    } else if key.ends_with("_m_s") {
        "m/s"
    } else if key.ends_with("_per_m") {
        "1/m"
    } else if key.ends_with("_m") {
        "m"
    } else if key.ends_with("_s") || key == "seconds" {
        "s"
    } else if key.ends_with("_deg") {
        "degrees"
    } else if key.ends_with("_ut") {
        "µT"
    } else if key.ends_with("_pa") {
        "Pa"
    } else {
        "none"
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// JSON Schema represents TOML local dates as ISO strings, not serde's private datetime map.
    fn toml_json(value: &toml::Value) -> Value {
        match value {
            toml::Value::Datetime(date) => json!(date.to_string()),
            toml::Value::String(text) => json!(text),
            toml::Value::Integer(number) => json!(number),
            toml::Value::Float(number) => json!(number),
            toml::Value::Boolean(flag) => json!(flag),
            toml::Value::Array(items) => Value::Array(items.iter().map(toml_json).collect()),
            toml::Value::Table(table) => Value::Object(
                table
                    .iter()
                    .map(|(key, value)| (key.clone(), toml_json(value)))
                    .collect(),
            ),
        }
    }

    fn files(folder: &Path) -> Result<Vec<std::path::PathBuf>, Box<dyn Error>> {
        let mut output = Vec::new();
        for entry in fs::read_dir(folder)? {
            let path = entry?.path();
            if path.is_dir() {
                // A folder with a program of its own can have tables in its configs that only that program knows.
                if !path.join("Cargo.toml").is_file() {
                    output.extend(files(&path)?);
                }
            } else if path.extension().is_some_and(|extension| extension == "toml")
                && path.file_name().is_some_and(|name| name != "Cargo.toml")
            {
                output.push(path);
            }
        }
        Ok(output)
    }

    #[test]
    fn examples_validate_against_the_committed_schemas() -> Result<(), Box<dyn Error>> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let schemas = schemas()?;
        let mut counts = std::collections::BTreeMap::new();
        for path in files(&root.join("examples"))? {
            let document: toml::Value = toml::from_str(&fs::read_to_string(&path)?)?;
            let kind = if document.get("clearance_m").is_some() {
                "plan"
            } else if document.get("item").is_some() {
                "mission"
            } else if document.get("wall").is_some() {
                "surroundings"
            } else if document
                .get("vehicle")
                .and_then(|vehicle| vehicle.get("kind"))
                .and_then(toml::Value::as_str)
                == Some("differential-drive")
            {
                "drive"
            } else if document
                .get("vehicle")
                .and_then(|vehicle| vehicle.get("kind"))
                .and_then(toml::Value::as_str)
                == Some("two-propellers")
            {
                "sail"
            } else if document.get("vehicle").is_some() {
                "fly"
            } else {
                continue;
            }; // Sensor packages and replay files are other formats.
            match kind {
                "fly" => {
                    brant_cli::config::FlightConfig::read(&path)?;
                }
                "drive" => {
                    brant_cli::config::DriveFile::read(&path)?;
                }
                "sail" => {
                    brant_cli::config::SailConfig::read(&path)?;
                }
                "mission" => {
                    brant_cli::config::MissionConfig::read(&path)?;
                }
                "surroundings" => {
                    brant::world::Surroundings::load(&path)?;
                }
                _ => {
                    brant_cli::config::RouteConfig::read(&path)?;
                }
            }
            let (_, generated) = schemas.iter().find(|(name, _)| name == kind).ok_or("missing schema")?;
            let committed: Value = serde_json::from_str(&fs::read_to_string(
                root.join(format!("docs/reference/{kind}.schema.json")),
            )?)?;
            assert_eq!(&committed, generated, "regenerate {kind} schema");
            let validator = jsonschema::JSONSchema::options()
                .with_draft(jsonschema::Draft::Draft4)
                .compile(&committed)
                .map_err(|error| error.to_string())?;
            let value = toml_json(&document);
            let errors: Vec<_> = validator
                .validate(&value)
                .err()
                .into_iter()
                .flatten()
                .map(|error| error.to_string())
                .collect();
            assert!(errors.is_empty(), "{}: {errors:?}", path.display());
            let count = counts.entry(kind).or_insert(0_usize);
            *count = count.saturating_add(1);
        }
        assert_eq!(counts.len(), 6);
        Ok(())
    }

    /// The table with this name, or the first one of its kind.
    fn first<'a>(document: &'a mut Value, table: &str) -> Result<&'a mut serde_json::Map<String, Value>, &'static str> {
        let found = document.get_mut(table).ok_or("missing table")?;
        let found = if found.is_array() { &mut found[0] } else { found };
        found.as_object_mut().ok_or("not a table")
    }

    #[test]
    fn schemas_reject_unknown_keys_wrong_types_and_missing_required_fields() -> Result<(), Box<dyn Error>> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        for (kind, schema) in schemas()? {
            let validator = jsonschema::JSONSchema::options()
                .with_draft(jsonschema::Draft::Draft4)
                .compile(&schema)
                .map_err(|error| error.to_string())?;
            // The file, and a key that it can't do without: the first of a table.
            let (file, table, key) = match kind.as_str() {
                "fly" => ("multirotor", "vehicle", "kind"),
                "drive" => ("drive", "vehicle", "kind"),
                "sail" => ("sail", "vehicle", "kind"),
                "mission" => ("room-mission", "item", "kind"),
                "surroundings" => ("hall", "pillar", "radius_m"),
                _ => ("route", "vehicle", "kind"),
            };
            let mut document: toml::Value =
                toml::from_str(&fs::read_to_string(root.join(format!("examples/{file}.toml")))?)?;
            let value = toml_json(&document);
            assert!(validator.is_valid(&value), "{kind}: baseline config");
            let mut unknown = value.clone();
            unknown["unknown_setting"] = json!(1);
            assert!(!validator.is_valid(&unknown), "{kind}: unknown root key");
            let mut missing = value.clone();
            first(&mut missing, table)?.remove(key);
            assert!(!validator.is_valid(&missing), "{kind}: missing {key}");
            let mut wrong = value;
            first(&mut wrong, table)?.insert(key.to_owned(), json!([1]));
            assert!(!validator.is_valid(&wrong), "{kind}: wrong type of {key}");
            // A recording needs no vehicle, so a config can go without one.
            let required = match kind.as_str() {
                "plan" => "vehicle",
                "fly" | "drive" | "sail" => "output",
                _ => continue,
            };
            document.as_table_mut().ok_or("not a table")?.remove(required);
            let missing = toml_json(&document);
            assert!(!validator.is_valid(&missing), "{kind}: missing {required}");
        }
        Ok(())
    }
    #[test]
    fn custom_sections_and_omitted_defaults_match_the_real_reader() -> Result<(), Box<dyn Error>> {
        let (_, schema) = schemas()?
            .into_iter()
            .find(|(kind, _)| kind == "fly")
            .ok_or("missing fly schema")?;
        let validator = jsonschema::JSONSchema::options()
            .with_draft(jsonschema::Draft::Draft4)
            .compile(&schema)
            .map_err(|error| error.to_string())?;
        let example = include_str!("../../../examples/multirotor.toml");
        let mut document: toml::Value = toml::from_str(example)?;
        let root = document.as_table_mut().ok_or("missing table")?;
        root.remove("sensors");
        root.remove("leg");
        root.remove("arming");
        root.get_mut("source")
            .and_then(toml::Value::as_table_mut)
            .ok_or("missing source")?
            .remove("wind");
        let parsed: brant_cli::config::FlightConfig = document.clone().try_into()?;
        assert!(validator.is_valid(&toml_json(&document)));
        assert_eq!(parsed.arming, brant_cli::config::ArmingConfig::default());
        assert!(matches!(
            parsed.source,
            brant_cli::config::FlightSource::Simulator {
                wind: brant_cli::config::WindConfig::None {},
                ..
            }
        ));
        assert_eq!(
            parsed.estimator.late_measurements,
            brant_cli::config::LateMeasurements::Rollback
        );
        assert!(parsed.leg.is_empty());
        for sensors in [
            "[imu]",
            "[[imu]]",
            "[[imu]]\n[[imu]]",
            "[imu]\n[imu.estimator]\nimu = 'bmi088'",
        ] {
            let package: toml::Value = toml::from_str(sensors)?;
            document
                .as_table_mut()
                .ok_or("missing table")?
                .insert("sensors".to_owned(), package);
            let _: brant_cli::config::FlightConfig = document.clone().try_into()?;
            assert!(validator.is_valid(&toml_json(&document)));
        }
        let own = "[imu]\nmodel = 'mine'\n[gnss]\nmodel = 'mine'\n[baro]\nmodel = 'mine'\n[mag]\nmodel = 'mine'";
        let root = document.as_table_mut().ok_or("missing table")?;
        root.insert("sensors".to_owned(), toml::from_str(own)?);
        root.insert("parts".to_owned(), "my-parts.toml".into());
        assert!(validator.is_valid(&toml_json(&document)));
        document.as_table_mut().ok_or("missing table")?.remove("parts");
        document
            .as_table_mut()
            .ok_or("missing table")?
            .insert("sensors".to_owned(), toml::from_str("file = 'package.toml'")?);
        assert!(validator.is_valid(&toml_json(&document)));
        let package = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/sensors.toml");
        document
            .get_mut("sensors")
            .and_then(toml::Value::as_table_mut)
            .ok_or("missing sensors")?
            .insert(
                "file".to_owned(),
                toml::Value::String(package.to_string_lossy().into_owned()),
            );
        let file = std::env::temp_dir().join(format!("brant-config-schema-{}.toml", std::process::id()));
        fs::write(&file, toml::to_string(&document)?)?;
        let loaded = brant_cli::config::FlightConfig::read(&file);
        fs::remove_file(file)?;
        assert!(loaded?.sensors.is_some());
        document
            .get_mut("sensors")
            .and_then(toml::Value::as_table_mut)
            .ok_or("missing sensors")?
            .insert("extra".to_owned(), toml::Value::Boolean(true));
        assert!(!validator.is_valid(&toml_json(&document)));
        assert!(document.clone().try_into::<brant_cli::config::FlightConfig>().is_err());
        document.as_table_mut().ok_or("missing table")?.remove("sensors");
        document.as_table_mut().ok_or("missing table")?.insert(
            "leg".to_owned(),
            toml::from_str("kind = 'line'\nnorth_m = 1\neast_m = 0\nheight_m = 2\nspeed_m_s = 3")?,
        );
        assert!(!validator.is_valid(&toml_json(&document)));
        assert!(document.try_into::<brant_cli::config::FlightConfig>().is_err());
        Ok(())
    }
    #[test]
    fn non_null_defaults_validate_against_their_property_schemas() -> Result<(), Box<dyn Error>> {
        for (_, schema) in schemas()? {
            let mut objects = vec![&schema];
            if let Some(definitions) = schema.get("definitions").and_then(Value::as_object) {
                objects.extend(definitions.values());
            }
            for object in objects {
                let Some(properties) = object.get("properties").and_then(Value::as_object) else {
                    continue;
                };
                for (key, property) in properties {
                    let Some(default) = property.get("default").filter(|default| !default.is_null()) else {
                        continue;
                    };
                    let mut property_schema = property.clone();
                    property_schema["definitions"] = schema.get("definitions").cloned().unwrap_or_else(|| json!({}));
                    let validator = jsonschema::JSONSchema::options()
                        .with_draft(jsonschema::Draft::Draft4)
                        .compile(&property_schema)
                        .map_err(|error| error.to_string())?;
                    assert!(validator.is_valid(default), "{key}: default {default} fails its schema");
                }
            }
        }
        Ok(())
    }
}

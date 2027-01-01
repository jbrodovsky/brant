//! Builds schema models from the current config structs and the pinned strapdown source.
//!
//! Only the reference example uses these models. Custom TOML readers have adapters below;
//! all ordinary fields, variants, docs and serde names are copied directly from their source.
//!
//! `cargo metadata --locked` resolves the same strapdown source Cargo is compiling, rather than finding
//! an arbitrary checkout. It lists the crates of every platform, so it isn't `--offline`: on a clean
//! computer, Cargo has only downloaded those that it compiles. Its config source is a tracked build
//! input. Moving the pinned revision therefore updates the model as well. Neither the model nor
//! schemars is in the `brant` binary.
//!
//! File wrappers replace the runtime `try_from` types; `remote = "Self"` enums use the `kind` selector
//! of `part_section`; the example handles the single-or-list IMU reader. Numeric defaults are read
//! from the real `Default` values and estimator/output constructors, rather than mirrored constants.

use std::collections::BTreeMap;
use std::error::Error;
use std::fmt::Write as _;
use std::fs;
use std::io::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;

use quote::{ToTokens, quote};
use syn::{Attribute, Item, Meta, Type};

type Result<T> = std::result::Result<T, Box<dyn Error>>;

pub(super) fn generate() -> Result<()> {
    let manifest = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR")?);
    let items = source_items(&manifest)?;
    let mut code = String::from("use std::net::Ipv4Addr;\nuse std::path::PathBuf;\n");
    let mut defaults = String::from("fn defaults() -> serde_json::Value { serde_json::json!({");
    for (name, item) in &items {
        if [
            "FlightConfig",
            "DriveFile",
            "SailConfig",
            "SensorsSection",
            "FenceError",
            "FenceProblem",
            "RecordConfig",
            "RecordFile",
            "RoutePlanConfig",
        ]
        .contains(&name.as_str())
        {
            continue;
        }
        match item {
            Item::Struct(item) => {
                code.push_str(&struct_model(item, &items)?);
                defaults.push_str(&default_fields(item)?);
                if [
                    "ArmingConfig",
                    "FailsafeConfig",
                    "MavlinkConfig",
                    "OdometryConfig",
                    "OdometryMountingConfig",
                    "OdometryStartConfig",
                    "SensorsConfig",
                    "ImuConfig",
                    "ToldImuConfig",
                    "OdometrySensorConfig",
                    "GnssConfig",
                    "LastingErrorConfig",
                    "BaroConfig",
                    "MagConfig",
                    "AirspeedConfig",
                    "RangeConfig",
                    "CameraSensorConfig",
                    "LidarSensorConfig",
                    "DriveRouteConfig",
                    "MappingConfig",
                    "LocalizationConfig",
                    "ManoeuvresConfig",
                    "MountingConfig",
                    "TagUncertaintyConfig",
                    "TagsConfig",
                    "TagConfig",
                    "BlocksConfig",
                    "BiasBlock",
                    "WindBlock",
                    "ScaleBlock",
                    "MisalignmentBlock",
                    "LeverArmBlock",
                    "GnssErrorBlock",
                    "WaterCurrentBlock",
                    "GnssDelayBlock",
                    "MultirotorResponseConfig",
                    "FixedWingResponseConfig",
                    "SteeringConfig",
                    "StartUncertaintyConfig",
                ]
                .contains(&name.as_str())
                {
                    code.push_str(&serializer(item)?);
                }
            }
            Item::Enum(item) => {
                code.push_str(&enum_model(item)?);
                defaults.push_str(&enum_default_fields(item)?);
            }
            _ => {}
        }
    }
    defaults.push_str("}) }\n");
    code.push_str(&defaults);
    code.push_str(CUSTOM_READERS);
    fs::write(
        PathBuf::from(std::env::var("OUT_DIR")?).join("config_schema_model.rs"),
        code,
    )?;
    Ok(())
}

/// The folder of the source of `strapdown-cli`.
fn dependency_source() -> Result<PathBuf> {
    let output = Command::new(std::env::var("CARGO")?)
        .args(["metadata", "--format-version", "1", "--locked"])
        .output()?;
    if !output.status.success() {
        return Err(String::from_utf8(output.stderr)?.into());
    }
    let metadata: serde_json::Value = serde_json::from_slice(&output.stdout)?;
    let packages = metadata
        .get("packages")
        .and_then(serde_json::Value::as_array)
        .ok_or("missing packages")?;
    let dependency = packages
        .iter()
        .find(|package| package.get("name").and_then(serde_json::Value::as_str) == Some("strapdown-cli"))
        .and_then(|package| package.get("manifest_path"))
        .and_then(serde_json::Value::as_str)
        .ok_or("missing strapdown-cli")?;
    Ok(Path::new(dependency)
        .parent()
        .ok_or("missing dependency folder")?
        .join("src"))
}

fn source_items(manifest: &Path) -> Result<BTreeMap<String, Item>> {
    let mut items = BTreeMap::new();
    let source = dependency_source()?;
    let external = ["config.rs", "config/blocks.rs"].map(|name| source.join(name));
    let surroundings = ["surroundings", "terrain"].map(|name| manifest.join(format!("../brant/src/world/{name}.rs")));
    for path in [
        "flight",
        "drive",
        "sail",
        "route",
        "sensors",
        "signals",
        "mavlink",
        "mission",
        "record",
        "robot",
        "tags",
        "navigation",
        "limits",
    ]
    .map(|name| manifest.join(format!("src/config/{name}.rs")))
    .into_iter()
    .chain(external.clone())
    .chain(surroundings.clone())
    {
        writeln!(std::io::stdout(), "cargo:rerun-if-changed={}", path.display())?;
        let source = fs::read_to_string(&path)?;
        for mut item in syn::parse_file(&source)?.items {
            leave_out_skipped(&mut item)?;
            let name = match &item {
                Item::Struct(item) => item.ident.to_string(),
                Item::Enum(item) => item.ident.to_string(),
                _ => continue,
            };
            if external.contains(&path)
                && ![
                    "EstimatorConfig",
                    "EstimatorKind",
                    "LateMeasurements",
                    "Scheme",
                    "Output",
                ]
                .contains(&name.as_str())
                && !(name.starts_with("Block") || name.ends_with("Block"))
            {
                continue;
            }
            if surroundings.contains(&path) && !is_read_from_a_file(&item) {
                continue;
            }
            items.insert(name, item);
        }
    }
    Ok(items)
}

/// Takes out the fields and the variants that no file can have.
fn leave_out_skipped(item: &mut Item) -> Result<()> {
    if let Item::Enum(item) = item {
        let mut kept = syn::punctuated::Punctuated::new();
        for variant in &item.variants {
            if setting(&variant.attrs, "skip")?.is_none() {
                kept.push(variant.clone());
            }
        }
        item.variants = kept;
        return Ok(());
    }
    if let Item::Struct(syn::ItemStruct {
        fields: syn::Fields::Named(fields),
        ..
    }) = item
    {
        let mut kept = syn::punctuated::Punctuated::new();
        for field in &fields.named {
            if setting(&field.attrs, "skip")?.is_none() {
                kept.push(field.clone());
            }
        }
        fields.named = kept;
    }
    Ok(())
}

/// Whether it derives `Deserialize`.
fn is_read_from_a_file(item: &Item) -> bool {
    let (Item::Struct(syn::ItemStruct { attrs, .. }) | Item::Enum(syn::ItemEnum { attrs, .. })) = item else {
        return false;
    };
    let mut derives = attrs.iter().filter(|attribute| attribute.path().is_ident("derive"));
    derives.any(|attribute| attribute.to_token_stream().to_string().contains("Deserialize"))
}

fn struct_model(item: &syn::ItemStruct, items: &BTreeMap<String, Item>) -> Result<String> {
    let mut mirror = item.clone();
    mirror.attrs = model_attributes(&item.attrs)?;
    mirror
        .attrs
        .insert(0, syn::parse_quote!(#[derive(Debug, schemars::JsonSchema)]));
    mirror.vis = syn::parse_quote!(pub);
    let name = item.ident.to_string();
    let docs_from = match name.as_str() {
        "FlightFile" => "FlightConfig",
        "DriveSections" => "DriveFile",
        "SailFile" => "SailConfig",
        _ => &name,
    };
    for field in &mut mirror.fields {
        field.vis = syn::parse_quote!(pub);
        field.attrs = model_attributes(&field.attrs)?;
        if docs_from != name
            && let Some(Item::Struct(public)) = items.get(docs_from)
            && let Some(source) = public.fields.iter().find(|source| source.ident == field.ident)
        {
            field.attrs.retain(|attr| !attr.path().is_ident("doc"));
            field
                .attrs
                .extend(source.attrs.iter().filter(|attr| attr.path().is_ident("doc")).cloned());
        }
    }
    Ok(mirror.to_token_stream().to_string())
}

fn enum_model(item: &syn::ItemEnum) -> Result<String> {
    let mut mirror = item.clone();
    mirror.attrs = model_attributes(&item.attrs)?;
    mirror
        .attrs
        .insert(0, syn::parse_quote!(#[derive(Debug, schemars::JsonSchema)]));
    if setting(&item.attrs, "remote")?.is_some() {
        mirror.attrs.push(syn::parse_quote!(#[serde(tag = "kind")]));
    }
    for variant in &mut mirror.variants {
        variant.attrs = model_attributes(&variant.attrs)?;
        for field in &mut variant.fields {
            field.attrs = model_attributes(&field.attrs)?;
        }
    }
    Ok(mirror.to_token_stream().to_string())
}

fn default_fields(item: &syn::ItemStruct) -> Result<String> {
    let name = item.ident.to_string();
    let whole_default = setting(&item.attrs, "default")?.is_some();
    let mut output = format!("{name:?}: {{");
    if whole_default {
        let is_small = SMALL_SECTIONS.contains(&name.as_str());
        let borrow = if is_small { "" } else { "&" };
        write!(
            output,
            "\"__whole\": json_{}({borrow}brant_cli::config::{name}::default()),",
            name.to_lowercase()
        )?;
    }
    for field in &item.fields {
        let ident = field.ident.as_ref().ok_or("unnamed field")?;
        let key = ident.to_string();
        let default = setting(&field.attrs, "default")?;
        if !whole_default && default.is_none() {
            continue;
        }
        if let Some(function) = default.as_deref().and_then(public_function) {
            write!(output, "{key:?}: serde_json::json!(brant_cli::config::{function}()),")?;
            continue;
        }
        let value = if let Some(field_defaults) = setting(&field.attrs, "default")?
            && matches!(name.as_str(), "ReceiverConfig" | "ImuChipConfig" | "MocapConfig")
            && let Some((_, method)) = field_defaults.split_once('=')
        {
            let method: syn::Path = syn::parse_str(method.trim().trim_matches('"'))?;
            quote!(serde_json::json!(brant_cli::config::#method())).to_string()
        } else if whole_default {
            let name = &item.ident;
            json_expression(&field.ty, &quote!(brant_cli::config::#name::default().#ident))
        } else if name == "Output" {
            json_expression(
                &field.ty,
                &quote!(brant_cli::config::Output::new(PathBuf::new()).#ident),
            )
        } else if name == "EstimatorConfig" {
            if key == "late_measurements" {
                "serde_json::json!(\"rollback\")".into()
            } else {
                json_expression(
                    &field.ty,
                    &quote!(brant_cli::config::EstimatorConfig::new(brant_cli::config::EstimatorKind::Ekf).#ident),
                )
            }
        } else {
            default_expression(&field.ty)
        };
        write!(output, "{key:?}: {value},")?;
    }
    output.push_str("},");
    Ok(output)
}

/// The public function of a config type that gives a default, as in `default = "MapConfig::default_position_sigma_m"`.
fn public_function(default: &str) -> Option<&str> {
    let (_, function) = default.split_once('=')?;
    let function = function.trim().trim_matches('"');
    function.contains("::").then_some(function)
}

/// Default values for defaulted fields inside tagged enum variants, keyed by `"EnumName::kind_tag"`.
fn enum_default_fields(item: &syn::ItemEnum) -> Result<String> {
    let name = item.ident.to_string();
    let rename_all = setting(&item.attrs, "rename_all")?;
    let mut output = String::new();
    for variant in &item.variants {
        let syn::Fields::Named(fields) = &variant.fields else {
            continue;
        };
        let mut entries = String::new();
        for field in &fields.named {
            if setting(&field.attrs, "default")?.is_none() {
                continue;
            }
            let ident = field.ident.as_ref().ok_or("unnamed field")?;
            let key = ident.to_string();
            let value = default_expression(&field.ty);
            write!(entries, "{key:?}: {value},")?;
        }
        if !entries.is_empty() {
            let tag = variant_tag(&variant.ident.to_string(), rename_all.as_deref());
            write!(output, "{:?}: {{{entries}}},", format!("{name}::{tag}"))?;
        }
    }
    Ok(output)
}

/// Serialized `kind` tag for `ident` under `rename_all`.
fn variant_tag(ident: &str, rename_all: Option<&str>) -> String {
    if rename_all.is_some_and(|rule| rule.contains("kebab-case")) {
        let mut kebab = String::new();
        for (index, ch) in ident.chars().enumerate() {
            if ch.is_uppercase() {
                if index > 0 {
                    kebab.push('-');
                }
                kebab.extend(ch.to_lowercase());
            } else {
                kebab.push(ch);
            }
        }
        kebab
    } else if rename_all.is_some_and(|rule| rule.contains("lowercase")) {
        ident.to_lowercase()
    } else {
        ident.to_owned()
    }
}

/// Schema adapters for the hand-written TOML readers and external date/model types.
const CUSTOM_READERS: &str = r"
#[derive(Debug, schemars::JsonSchema)]
#[serde(untagged)]
/// An inline sensor package or its external file.
pub enum SensorsSection {
    /// An inline package.
    Package(SensorsConfig),
    /// A package file.
    File(SensorFile)
}
#[derive(Debug, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
/// An external sensor package.
pub struct SensorFile {
    /// The sensor package file, relative to the working directory. Unit: path. Default: required.
    pub file: PathBuf,
}
/// A route planned from inline settings or an external file.
#[derive(Debug, schemars::JsonSchema)]
#[serde(untagged)]
pub enum RoutePlanConfig {
    /// Plan from the settings given here.
    Inline(Box<InlineRouteConfig>),
    /// Plan from a flight route file.
    File(RouteFile),
}
/// An external flight route.
#[derive(Debug, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RouteFile {
    /// Route file path relative to the working directory.
    pub file: PathBuf,
}
/// The estimator section.
pub type EstimatorSection = EstimatorConfig;
/// A TOML local date.
pub type Date = String;
/// An IMU by its name, that of the catalogue or that of a part from a file.
pub type ImuPart = String;
";

/// Keep schema-relevant serde attributes; the custom readers are represented by their file types.
fn model_attributes(attributes: &[Attribute]) -> Result<Vec<Attribute>> {
    let mut output = Vec::new();
    for attribute in attributes {
        if attribute.path().is_ident("doc") {
            output.push(attribute.clone());
        }
        if !attribute.path().is_ident("serde") {
            continue;
        }
        let settings =
            attribute.parse_args_with(syn::punctuated::Punctuated::<Meta, syn::Token![,]>::parse_terminated)?;
        let kept: Vec<_> = settings
            .into_iter()
            .filter(|meta| {
                ["deny_unknown_fields", "rename_all", "rename", "tag", "untagged"]
                    .iter()
                    .any(|key| meta.path().is_ident(key))
            })
            .collect();
        if !kept.is_empty() {
            output.push(syn::parse_quote!(#[serde(#(#kept),*)]));
        }
    }
    Ok(output)
}

fn setting(attributes: &[Attribute], key: &str) -> Result<Option<String>> {
    for attribute in attributes.iter().filter(|attribute| attribute.path().is_ident("serde")) {
        for setting in
            attribute.parse_args_with(syn::punctuated::Punctuated::<Meta, syn::Token![,]>::parse_terminated)?
        {
            if setting.path().is_ident(key) {
                return Ok(Some(setting.to_token_stream().to_string()));
            }
        }
    }
    Ok(None)
}

/// Those that are so small that Clippy wants them by value.
const SMALL_SECTIONS: [&str; 2] = ["LidarSensorConfig", "BiasBlock"];

/// Whether the type of this name is a table in a file.
fn is_section(name: &str) -> bool {
    name.ends_with("Config") || name.ends_with("Block")
}

fn type_name(ty: &Type) -> String {
    ty.to_token_stream().to_string()
}

fn inner_type(ty: &Type) -> Option<&Type> {
    let Type::Path(path) = ty else {
        return None;
    };
    let syn::PathArguments::AngleBracketed(arguments) = &path.path.segments.last()?.arguments else {
        return None;
    };
    arguments.args.iter().find_map(|arg| {
        if let syn::GenericArgument::Type(ty) = arg {
            Some(ty)
        } else {
            None
        }
    })
}

fn json_expression(ty: &Type, value: &proc_macro2::TokenStream) -> String {
    let name = type_name(ty);
    if let Some(inner) = inner_type(ty) {
        let converted = json_expression(inner, &quote!(item));
        let inner_name = type_name(inner);
        let converter = if SMALL_SECTIONS.contains(&inner_name.as_str()) {
            format!("|item| json_{}(*item)", inner_name.to_lowercase())
        } else if is_section(&inner_name) {
            format!("json_{}", inner_name.to_lowercase())
        } else {
            format!("|item| {converted}")
        };
        if name.starts_with("Option") {
            return format!("({value}).as_ref().map_or(serde_json::Value::Null, {converter})");
        }
        if name.starts_with("Vec") {
            return format!("serde_json::Value::Array(({value}).iter().map({converter}).collect())");
        }
    }
    match name.as_str() {
        "ImuPart" => {
            format!(
                "match {value} {{ strapdown_cli::parts::ImuPart::Model(model) => serde_json::json!(model.name()), strapdown_cli::parts::ImuPart::Own {{ .. }} => serde_json::Value::Null }}"
            )
        }
        "PathBuf" | "Date" => format!("serde_json::json!(({value}).to_string_lossy())").replace(
            "to_string_lossy()",
            if name == "Date" {
                "to_string()"
            } else {
                "to_string_lossy()"
            },
        ),
        "Scheme" => format!("serde_json::json!({value}.name())"),
        "LateMeasurements" => format!(
            "serde_json::json!(match {value} {{ brant_cli::config::LateMeasurements::Unused => \"unused\", brant_cli::config::LateMeasurements::Rollback => \"rollback\", brant_cli::config::LateMeasurements::DelayedHorizon => \"delayed_horizon\" }})"
        ),
        "BlockRole" => format!(
            "serde_json::json!(match {value} {{ brant_cli::config::BlockRole::Estimated => \"estimated\", brant_cli::config::BlockRole::Considered => \"considered\", brant_cli::config::BlockRole::LeftOut => \"left_out\" }})"
        ),
        _ if is_section(&name) => format!("json_{}(&({value}))", name.to_lowercase()),
        _ if name.ends_with("Model")
            || name.ends_with("Kind")
            || matches!(name.as_str(), "Surface" | "UnseenGround" | "AxisDirection") =>
        {
            if value.to_string() == "item" {
                format!("serde_json::json!(format!(\"{{{value}:?}}\").to_lowercase())")
            } else {
                format!("serde_json::json!(format!(\"{{:?}}\", {value}).to_lowercase())")
            }
        }
        _ => format!("serde_json::json!({value})"),
    }
}

fn serializer(item: &syn::ItemStruct) -> Result<String> {
    let name = &item.ident;
    let is_small = SMALL_SECTIONS.contains(&name.to_string().as_str());
    let borrow = if is_small { "" } else { "&" };
    let mut code = format!(
        "fn json_{}(value: {borrow}brant_cli::config::{name}) -> serde_json::Value {{ serde_json::json!({{",
        name.to_string().to_lowercase()
    );
    for field in &item.fields {
        let ident = field.ident.as_ref().ok_or("unnamed field")?;
        let value = json_expression(&field.ty, &quote!(value.#ident));
        write!(code, "{:?}: {value},", ident.to_string())?;
    }
    code.push_str("}) }\n");
    Ok(code)
}

fn default_expression(ty: &Type) -> String {
    let name = type_name(ty);
    if name.starts_with("Option") {
        "serde_json::Value::Null".into()
    } else if name.starts_with("Vec") {
        "serde_json::json!([])".into()
    } else if name == "WindConfig" {
        "serde_json::json!({\"kind\": \"none\"})".into()
    } else if name == "Current" {
        "serde_json::json!(brant::world::Current::default())".into()
    } else if name == "MocapUp" {
        let value = quote!(brant_cli::config::MocapUp::default());
        format!("serde_json::json!(format!(\"{{:?}}\", {value}).to_lowercase())")
    } else if is_section(&name) {
        format!("json_{}(&brant_cli::config::{name}::default())", name.to_lowercase())
    } else {
        format!("serde_json::json!(<{name}>::default())")
    }
}

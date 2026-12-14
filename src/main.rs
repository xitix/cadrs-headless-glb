//! Make3d headless geometry worker.
//!
//! Built against upstream `github.com/rvdende/cadrs` main (0.2.12-beta, b2e8a1c):
//! `cadrs_kernel` imports/tessellates STEP, and `cadrs_core::glb::write` writes the official
//! GLB. No custom GLB encoder.

use std::fs;
use std::collections::HashMap;
use std::io::{Read, Write};
use std::path::PathBuf;
use std::time::Instant;

use cadrs_core::glb::{write as write_glb, GlbPart};
use cadrs_kernel::exchange::{ExchangeFormat, ImportedModel};
use cadrs_kernel::{DefaultKernel, Kernel, Motion, Tessellation, TriMesh};
use nalgebra::{Point3, Vector3};
use sha2::{Digest, Sha256};

const CADRS_VERSION: &str = "0.2.12-beta";
const CADRS_COMMIT: &str = "b2e8a1c5963bbe3bd665c3ea7fcbb76a8ac886b3";

#[derive(Clone)]
struct Mesh {
    name: String,
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

#[derive(Default, Clone, Copy)]
struct Bounds {
    min: [f64; 3],
    max: [f64; 3],
    initialized: bool,
}

impl Bounds {
    fn add(&mut self, point: &Point3<f64>) {
        let values = [point.x, point.z, -point.y];
        if !self.initialized {
            self.min = values;
            self.max = values;
            self.initialized = true;
            return;
        }
        for (index, value) in values.iter().enumerate() {
            self.min[index] = self.min[index].min(*value);
            self.max[index] = self.max[index].max(*value);
        }
    }
}

fn y_up(point: &Point3<f64>) -> [f64; 3] {
    // CADRS is Z-up; glTF/Three.js is Y-up.
    [point.x, point.z, -point.y]
}

fn transform_point(point: &Point3<f64>, motion: &Motion) -> Point3<f64> {
    Point3::from(motion.linear * point.coords + motion.translation)
}

fn transform_normal(normal: &Vector3<f64>, motion: &Motion) -> Vector3<f64> {
    let mut value = motion.linear * normal;
    let length = value.norm();
    if length > 0.0 {
        value /= length;
    }
    value
}

fn mesh_from_tri(name: String, tri: &TriMesh, motion: &Motion, bounds: &mut Bounds) -> Mesh {
    let mut positions = Vec::with_capacity(tri.positions.len());
    let mut normals = Vec::with_capacity(tri.normals.len());
    for position in &tri.positions {
        let transformed = transform_point(position, motion);
        bounds.add(&transformed);
        // Official GLB writer expects glTF units (metres) and +Y up.
        positions.push(y_up(&transformed).map(|v| (v * 1e-3) as f32));
    }
    for normal in &tri.normals {
        let transformed = transform_normal(normal, motion);
        normals.push(y_up(&Point3::from(transformed)).map(|v| v as f32));
    }
    let mut indices = Vec::with_capacity(tri.indices.len() * 3);
    for [a, b, c] in &tri.indices {
        indices.extend([*a, *b, *c]);
    }
    Mesh { name, positions, normals, indices }
}


fn write_glb_metadata(
    input: &PathBuf,
    glb: &[u8],
    output: &PathBuf,
    metadata_path: Option<PathBuf>,
    volume_mm3: f64,
    started: Instant,
) {
    fs::write(output, glb).expect("write GLB");
    let meshes = cadrs_core::glb::read(glb).expect("read back official GLB");
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    let mut triangles = 0usize;
    for mesh in &meshes {
        triangles += mesh.triangles.len();
        for triangle in &mesh.triangles {
            for point in triangle {
                for index in 0..3 {
                    min[index] = min[index].min(point[index] * 1000.0);
                    max[index] = max[index].max(point[index] * 1000.0);
                }
            }
        }
    }
    if !min[0].is_finite() { min = [0.0; 3]; max = [0.0; 3]; }
    let digest = hex::encode(Sha256::digest(glb));
    let metadata = serde_json::json!({
        "source": input.file_name().map(|v| v.to_string_lossy().to_string()),
        "units": "mm",
        "cadrs": { "version": CADRS_VERSION, "commit": CADRS_COMMIT, "glb_writer": "cadrs_core::glb::write" },
        "bbox": { "min": min, "max": max },
        "volume_mm3": volume_mm3,
        "triangles": triangles,
        "parts": meshes.iter().map(|m| m.name.clone()).collect::<Vec<_>>(),
        "glb": { "bytes": glb.len(), "sha256": digest, "deflection_mm": 0.2, "angle_deg": 15.0 },
        "elapsed_ms": started.elapsed().as_millis()
    });
    let metadata_bytes = serde_json::to_vec_pretty(&metadata).unwrap();
    if let Some(path) = metadata_path {
        fs::write(path, &metadata_bytes).expect("write metadata");
    }
    println!("{}", String::from_utf8_lossy(&metadata_bytes));
}

fn write_cadrs_zip(input: &PathBuf, output: &PathBuf, file: &cadrs_core::DocumentFile) -> zip::result::ZipResult<()> {
    use zip::write::SimpleFileOptions;
    let raw = fs::read(input).map_err(|e| zip::result::ZipError::Io(e))?;
    let mut archive = zip::ZipArchive::new(std::io::Cursor::new(raw))?;
    let mut writer = zip::ZipWriter::new(fs::File::create(output).map_err(zip::result::ZipError::Io)?);
    let text = file.text().map_err(|e| zip::result::ZipError::Io(std::io::Error::other(e.to_string())))?;
    for i in 0..archive.len() {
        let mut entry = archive.by_index(i)?;
        let name = entry.name()?.to_string();
        let options = SimpleFileOptions::default().compression_method(zip::CompressionMethod::Deflated);
        if name == "document.ron" {
            writer.start_file(name, options)?;
            writer.write_all(text.as_bytes())?;
        } else {
            writer.start_file(name, options)?;
            let mut buf = Vec::new();
            entry.read_to_end(&mut buf)?;
            writer.write_all(&buf)?;
        }
    }
    writer.finish()?;
    Ok(())
}

fn convert_cadrs(input: &PathBuf, output: &PathBuf, metadata_path: Option<PathBuf>, started: Instant, overrides: &HashMap<String, f64>, write_cadrs: Option<&PathBuf>) {
    use cadrs_core::rebuild::exchange::{ExportItem, ExportRequest, ModelFormat};
    use cadrs_core::rebuild::Rebuilder;
    use std::sync::Arc;

    // A .cadrs is a zip package (document.ron + blobs + thumbnails). Older fixtures may be
    // bare document.ron; support both.
    let raw = fs::read(input).expect("read .cadrs");
    let temp_dir = std::env::temp_dir().join(format!("make3d-cadrs-{}", std::process::id()));
    let _ = fs::remove_dir_all(&temp_dir);
    fs::create_dir_all(&temp_dir).expect("temp dir");
    let doc_path = if raw.starts_with(b"PK") {
        let mut archive = zip::ZipArchive::new(std::io::Cursor::new(raw)).expect("zip .cadrs");
        archive.extract(&temp_dir).expect("extract .cadrs");
        temp_dir.join("document.ron")
    } else {
        let path = temp_dir.join("document.ron");
        fs::write(&path, raw).expect("write document.ron");
        path
    };
    let mut stored = cadrs_core::Store::load_path(&doc_path).expect("load .cadrs");
    let mut document = stored.document.clone();
    if !overrides.is_empty() {
        for element in &mut document.elements {
            if let cadrs_core::ElementKind::VariableStudio(studio) = &mut element.kind {
                for row in &mut studio.variables {
                    if let Some(value) = overrides.get(&row.var.name) {
                        row.var.value = *value;
                        row.var.expr = match row.var.kind {
                            cadrs_core::variables::VariableKind::Length => format!("{} mm", value),
                            cadrs_core::variables::VariableKind::Angle => format!("{} deg", value),
                            cadrs_core::variables::VariableKind::Number => format!("{}", value),
                        };
                    }
                }
            }
        }
        stored.document = document.clone();
        if let Some(path) = write_cadrs {
            write_cadrs_zip(input, path, &stored).expect("write .cadrs");
        }
    }
    let _ = fs::remove_dir_all(&temp_dir);
    // Variable Studios define the actual Part Studio expressions; without propagation the GLB
    // is built from the stored values and can differ from what the CADRS editor displays.
    cadrs_core::variable_studio::propagate(&mut document, None);
    let part_ids: Vec<_> = document.elements.iter()
        .filter(|element| matches!(element.kind, cadrs_core::ElementKind::PartStudio { .. }))
        .map(|element| element.id)
        .collect();
    for id in part_ids {
        cadrs_core::commands::refresh_studio(&mut document, id);
    }
    let mut rebuilder = Rebuilder::new();
    let mut items = Vec::new();
    let mut volume = 0.0;
    for element in &document.elements {
        let features = element.features();
        if features.is_empty() {
            continue;
        }
        // The rebuild needs the Variable Studio values as features above the Part Studio list;
        // otherwise features whose expressions use #vars can fail or build with stale values.
        let mut with_studio = element.studio_features();
        with_studio.extend(features.iter().cloned());
        let mut active_features = Arc::new(with_studio);
        let mut build = rebuilder.rebuild(&active_features);
        if build.parts.is_empty() && !element.configuration.inputs.is_empty() {
            let mut configured_doc = document.clone();
            if cadrs_core::configuration::activate(&mut configured_doc, element.id, &element.configuration.active).is_ok() {
                if let Some(active_element) = configured_doc.element(element.id) {
                    let mut combined = cadrs_core::configuration::input_features(
                        &active_element.configuration,
                        &active_element.configuration.active,
                        active_element.features(),
                    );
                    combined.extend(active_element.features().iter().cloned());
                    active_features = Arc::new(combined);
                    build = rebuilder.rebuild(&active_features);
                }
            }
        }
        if build.parts.is_empty() {
            eprintln!("[cadrs] {} features={} errors={:?}", element.name, features.len(), build.errors);
        }
        for part in &build.parts {
            if let Some(mass) = part.mass {
                volume += mass.volume;
            }
            items.push(ExportItem {
                features: active_features.clone(),
                part: part.id,
                name: part.name.clone(),
                pose: None,
                source: (element.id, part.id),
                source_name: element.name.clone(),
                color: None,
            });
        }
    }
    if items.is_empty() {
        panic!("no Part Studio parts found in .cadrs");
    }
    let name = input.file_stem().map(|v| v.to_string_lossy().to_string()).unwrap_or_else(|| "model".into());
    let files = rebuilder
        .export_files(&ExportRequest::new(ModelFormat::Glb, name, items))
        .expect("export GLB");
    let glb = files.into_iter().next().expect("one GLB").bytes;
    write_glb_metadata(input, &glb, output, metadata_path, volume, started);
}


fn load_cadrs_document(input: &PathBuf) -> (cadrs_core::Document, PathBuf) {
    let raw = fs::read(input).expect("read .cadrs");
    let temp_dir = std::env::temp_dir().join(format!("make3d-cadrs-{}", std::process::id()));
    let _ = fs::remove_dir_all(&temp_dir);
    fs::create_dir_all(&temp_dir).expect("temp dir");
    let doc_path = if raw.starts_with(b"PK") {
        let mut archive = zip::ZipArchive::new(std::io::Cursor::new(raw)).expect("zip .cadrs");
        archive.extract(&temp_dir).expect("extract .cadrs");
        temp_dir.join("document.ron")
    } else {
        let path = temp_dir.join("document.ron");
        fs::write(&path, raw).expect("write document.ron");
        path
    };
    let stored = cadrs_core::Store::load_path(&doc_path).expect("load .cadrs");
    (stored.document, temp_dir)
}


fn export_step(input: &PathBuf, output: &PathBuf) {
    use cadrs_core::rebuild::exchange::{ExportItem, ExportRequest, ModelFormat};
    use cadrs_core::rebuild::Rebuilder;
    use std::sync::Arc;

    let (document, temp_dir) = load_cadrs_document(input);
    let mut rebuilder = Rebuilder::new();
    let mut items = Vec::new();
    for element in &document.elements {
        let features = element.features();
        if features.is_empty() { continue; }
        let mut active_features = Arc::new(features.to_vec());
        let mut build = rebuilder.rebuild(&active_features);
        if build.parts.is_empty() && !element.configuration.inputs.is_empty() {
            let mut configured_doc = document.clone();
            if cadrs_core::configuration::activate(&mut configured_doc, element.id, &element.configuration.active).is_ok() {
                if let Some(active_element) = configured_doc.element(element.id) {
                    let mut combined = cadrs_core::configuration::input_features(
                        &active_element.configuration,
                        &active_element.configuration.active,
                        active_element.features(),
                    );
                    combined.extend(active_element.features().iter().cloned());
                    active_features = Arc::new(combined);
                    build = rebuilder.rebuild(&active_features);
                }
            }
        }
        if build.parts.is_empty() {
            eprintln!("[cadrs-step] {} features={} errors={:?}", element.name, features.len(), build.errors);
        }
        for part in &build.parts {
            items.push(ExportItem {
                features: active_features.clone(),
                part: part.id,
                name: part.name.clone(),
                pose: None,
                source: (element.id, part.id),
                source_name: element.name.clone(),
                color: None,
            });
        }
    }
    if items.is_empty() { panic!("no Part Studio parts found in .cadrs"); }
    let files = rebuilder
        .export_files(&ExportRequest::new(ModelFormat::Step, document.name.clone(), items))
        .expect("export STEP");
    let file = files.into_iter().next().expect("one STEP");
    fs::write(output, file.bytes).expect("write STEP");
    let _ = fs::remove_dir_all(&temp_dir);
    println!("{}", output.display());
}

fn print_params(input: &PathBuf) {
    use cadrs_core::document::ElementKind;
    use cadrs_core::FeatureKind;
    let (document, temp_dir) = load_cadrs_document(input);
    let mut variables = Vec::new();
    let mut configurations = Vec::new();
    for element in &document.elements {
        match &element.kind {
            ElementKind::VariableStudio(studio) => {
                for row in &studio.variables {
                    variables.push(serde_json::json!({
                        "scope": "variable_studio",
                        "tab": element.name,
                        "available": studio.available,
                        "variable": row.var,
                    }));
                }
            }
            ElementKind::PartStudio { features, .. } => {
                for feature in features {
                    if let FeatureKind::Variable(variable) = &feature.kind {
                        variables.push(serde_json::json!({
                            "scope": "part_studio",
                            "tab": element.name,
                            "available": true,
                            "variable": variable,
                        }));
                    }
                }
                if !element.configuration.inputs.is_empty() {
                    configurations.push(serde_json::json!({
                        "tab": element.name,
                        "configuration": element.configuration,
                    }));
                }
            }
            _ => {}
        }
    }
    let payload = serde_json::json!({
        "source": input.file_name().map(|v| v.to_string_lossy().to_string()),
        "cadrs": { "version": CADRS_VERSION, "commit": CADRS_COMMIT },
        "document": document.name,
        "variables": variables,
        "configurations": configurations,
    });
    println!("{}", serde_json::to_string_pretty(&payload).unwrap());
    let _ = fs::remove_dir_all(&temp_dir);
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if let Some(step_index) = args.iter().position(|v| v == "--step") {
        let input = args.get(step_index + 1).map(PathBuf::from);
        let output = args.get(step_index + 2).map(PathBuf::from);
        if let (Some(input), Some(output)) = (input, output) {
            export_step(&input, &output);
            return;
        }
        eprintln!("usage: cadrs-headless --step <input.cadrs> <output.step>");
        std::process::exit(2);
    }
    if let Some(params_index) = args.iter().position(|v| v == "--params") {
        let input = args.get(params_index + 1).filter(|v| !v.starts_with("--")).map(PathBuf::from);
        if let Some(input) = input {
            print_params(&input);
            return;
        }
        eprintln!("usage: cadrs-headless --params <input.cadrs>");
        std::process::exit(2);
    }
    if args.iter().any(|v| v == "--version") {
        println!("cadrs-headless {CADRS_VERSION} (cadrs_kernel/cadrs_core {CADRS_VERSION}, upstream {CADRS_COMMIT})");
        return;
    }
    if args.len() < 3 {
        eprintln!("usage: cadrs-headless <input.step> <output.glb> [metadata.json] [--deflection=0.2] [--angle=15]");
        std::process::exit(2);
    }
    let input = PathBuf::from(&args[1]);
    let output = PathBuf::from(&args[2]);
    let metadata_path = args.get(3).filter(|v| !v.starts_with("--")).map(PathBuf::from);
    let deflection = args.iter().find_map(|v| v.strip_prefix("--deflection=")).and_then(|v| v.parse().ok()).unwrap_or(0.2);
    let angle_deg: f64 = args.iter().find_map(|v| v.strip_prefix("--angle=")).and_then(|v| v.parse().ok()).unwrap_or(15.0);

    let started = Instant::now();
    let overrides: HashMap<String, f64> = args.iter()
        .filter_map(|v| v.strip_prefix("--set="))
        .filter_map(|pair| {
            let (name, value) = pair.split_once('=')?;
            Some((name.to_string(), value.parse::<f64>().ok()?))
        })
        .collect();
    let write_cadrs = args.iter().find_map(|v| v.strip_prefix("--write-cadrs=")).map(PathBuf::from);
    if input.extension().and_then(|v| v.to_str()).map(|v| v.eq_ignore_ascii_case("cadrs")).unwrap_or(false) {
        convert_cadrs(&input, &output, metadata_path, started, &overrides, write_cadrs.as_ref());
        return;
    }
    let bytes = fs::read(&input).expect("read input");
    let mut kernel = DefaultKernel::new();
    let model: ImportedModel = kernel.import_model(ExchangeFormat::Step, &bytes).expect("import STEP");
    let quality = Tessellation { deflection, angle: angle_deg.to_radians() };

    let mut meshes = Vec::new();
    let mut bounds = Bounds::default();
    let mut volume = 0.0;
    let mut triangles = 0usize;

    let mut tessellated: Vec<Option<TriMesh>> = Vec::with_capacity(model.parts.len());
    for part in &model.parts {
        tessellated.push(kernel.tessellate(part.body, quality).ok());
        if let Ok(mass) = kernel.mass_properties(part.body) {
            volume += mass.volume;
        }
    }

    if model.occurrences.is_empty() {
        for (index, part) in model.parts.iter().enumerate() {
            if let Some(tri) = &tessellated[index] {
                let mesh = mesh_from_tri(part.name.clone(), tri, &Motion::identity(), &mut bounds);
                triangles += mesh.indices.len() / 3;
                meshes.push(mesh);
            }
        }
    } else {
        for occurrence in &model.occurrences {
            if let Some(Some(tri)) = tessellated.get(occurrence.part) {
                let name = if occurrence.name.is_empty() { model.parts[occurrence.part].name.clone() } else { occurrence.name.clone() };
                let mesh = mesh_from_tri(name, tri, &occurrence.placement, &mut bounds);
                triangles += mesh.indices.len() / 3;
                meshes.push(mesh);
            }
        }
        // Volume is per distinct part; multiply by occurrence count.
        let mut counts = vec![0usize; model.parts.len()];
        for occurrence in &model.occurrences {
            counts[occurrence.part] += 1;
        }
        volume = 0.0;
        for (index, part) in model.parts.iter().enumerate() {
            if let Ok(mass) = kernel.mass_properties(part.body) {
                volume += mass.volume * counts[index] as f64;
            }
        }
    }

    let parts: Vec<GlbPart> = meshes.iter().map(|mesh| GlbPart {
        name: &mesh.name,
        positions: mesh.positions.clone(),
        normals: mesh.normals.clone(),
        indices: mesh.indices.clone(),
        color: [0.62, 0.73, 0.82, 1.0],
    }).collect();
    let glb = write_glb(&parts, &format!("make3d cadrs-headless {CADRS_VERSION}"));
    fs::write(&output, &glb).expect("write GLB");
    let digest = hex::encode(Sha256::digest(&glb));
    let bbox = if bounds.initialized { (bounds.min, bounds.max) } else { ([0.0; 3], [0.0; 3]) };
    let metadata = serde_json::json!({
        "source": input.file_name().map(|v| v.to_string_lossy().to_string()),
        "units": "mm",
        "cadrs": { "version": CADRS_VERSION, "commit": CADRS_COMMIT, "glb_writer": "cadrs_core::glb::write" },
        "bbox": { "min": bbox.0, "max": bbox.1 },
        "volume_mm3": volume,
        "triangles": triangles,
        "parts": model.parts.iter().map(|p| p.name.clone()).collect::<Vec<_>>(),
        "glb": { "bytes": glb.len(), "sha256": digest, "deflection_mm": deflection, "angle_deg": angle_deg },
        "elapsed_ms": started.elapsed().as_millis()
    });
    let metadata_bytes = serde_json::to_vec_pretty(&metadata).unwrap();
    if let Some(path) = metadata_path {
        fs::write(path, &metadata_bytes).expect("write metadata");
    }
    println!("{}", String::from_utf8_lossy(&metadata_bytes));
}

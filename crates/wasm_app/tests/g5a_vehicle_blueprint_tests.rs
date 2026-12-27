//Pruebas de integración de la subfase G5a: VehicleBlueprint, GeometrySource, generadores analíticos y mars2020.json.

use core::f64::consts::PI;

use physics_core::aero::generators::{generate_aero_mesh, AeroShape};
use physics_core::aero::mesh_soa::{AeroMeshSoa, SphereConeParams};
use physics_core::aero::{AeroBodyKinematics, AeroSolver};
use physics_core::atmosphere::sample_atmosphere;
use physics_core::blueprint::{
    BlueprintError, GeometrySource, VehicleBlueprint, VEHICLE_BLUEPRINT_SCHEMA_VERSION,
};
use physics_core::math::frames::{QuatBodyToLocal, Vec3Body, Vec3Local};
use physics_core::physics::collisions::{
    audit_dynamic_vehicle_colliders, validate_vehicle_collider,
};
use physics_core::terrain::TerrainDem;
use wasm_app::presets;
use wasm_app::vehicles::{self, MARS2020_BLUEPRINT_JSON};

#[test]
fn g5a_mars2020_loads_100_percent_from_json_with_exact_aero_and_compound_colliders() {
    let bp = VehicleBlueprint::from_json(MARS2020_BLUEPRINT_JSON)
        .expect("assets/vehicles/mars2020.json debe parsear sin errores");
    assert_eq!(bp.schema_version, VEHICLE_BLUEPRINT_SCHEMA_VERSION);
    assert_eq!(bp.id, "mars2020");
    assert_eq!(bp.stages.len(), 5);

    //Todas las etapas usan GeometrySource::Procedural y producen colisionadores compuestos con density == 0.0
    for stage in &bp.stages {
        match &stage.geometry {
            GeometrySource::Procedural(proc_shape) => {
                assert!(
                    !proc_shape.primitives.is_empty(),
                    "la etapa {} debe tener primitivas procedurales",
                    stage.id
                );
            }
            GeometrySource::GlbAsset { uri, .. } => {
                panic!("la etapa {} no debe usar GlbAsset ({uri}) en G5a", stage.id);
            }
        }
        let col = stage
            .build_compound_collider(stage.default_terrain_interaction_groups())
            .expect("colisionador compuesto válido")
            .build();
        assert_eq!(col.density(), 0.0);
        assert_eq!(validate_vehicle_collider(&col), Ok(()));
    }

    //Paridad bit-a-bit de la malla SphereCone generada desde JSON respecto a SphereConeParams(70°)
    let cg = Vec3Body::new(-0.945, 0.0, -0.1378);
    let bp_mesh = bp
        .primary_stage()
        .expect("etapa primaria")
        .build_aero_mesh(cg, Some(220.0))
        .expect("malla generada")
        .expect("etapa primaria tiene sección aero");
    let ref_mesh = AeroMeshSoa::sphere_cone(
        SphereConeParams {
            nose_radius_m: 1.125,
            max_radius_m: 2.25,
            half_cone_deg: 70.0,
            total_length_m: 2.90,
            aft_cap_radius_m: 0.45,
            ref_area_m2: PI * 2.25 * 2.25,
            ref_length_m: 4.5,
        },
        cg,
        220.0,
    );
    assert_eq!(bp_mesh.panel_count(), ref_mesh.panel_count());
    assert_eq!(bp_mesh.centroids_x.as_slice(), ref_mesh.centroids_x.as_slice());
    assert_eq!(bp_mesh.centroids_y.as_slice(), ref_mesh.centroids_y.as_slice());
    assert_eq!(bp_mesh.centroids_z.as_slice(), ref_mesh.centroids_z.as_slice());
    assert_eq!(bp_mesh.normals_x.as_slice(), ref_mesh.normals_x.as_slice());
    assert_eq!(bp_mesh.normals_y.as_slice(), ref_mesh.normals_y.as_slice());
    assert_eq!(bp_mesh.normals_z.as_slice(), ref_mesh.normals_z.as_slice());
    assert_eq!(bp_mesh.areas.as_slice(), ref_mesh.areas.as_slice());

    //Verifica que la simulación completa construida desde JSON audita todos sus colisionadores dinámicos
    let mut sim = bp
        .build_simulation(presets::mars_jezero(), 2026_0501)
        .expect("PhysicsSimulation construida desde mars2020.json");
    sim.attach_terrain(TerrainDem::flat_regolith(800.0, 24));
    let _p_idx = bp
        .spawn_primary_stage_with_submasses(
            &mut sim,
            Vec3Local::new(0.0, 22_000.0, 0.0),
            Vec3Local::new(900.0, -180.0, 0.0),
            QuatBodyToLocal::identity(),
            &[],
        )
        .expect("spawn de cápsula primaria desde blueprint");

    for _ in 0..10 {
        sim.step(1.0 / 60.0);
    }
    assert!(sim.deploy_parachute().is_some());
    assert!(sim.jettison_secondary_aero().is_some());
    for _ in 0..10 {
        sim.step(1.0 / 60.0);
    }
    assert!(
        audit_dynamic_vehicle_colliders(&sim.world).is_ok(),
        "todos los colisionadores dinámicos creados desde VehicleBlueprint deben ser compuestos con density == 0.0"
    );
}

#[test]
fn g5a_generic_aero_generators_cover_all_four_shapes_and_preserve_axial_symmetry() {
    let mars = presets::mars_jezero();
    let solver = AeroSolver::from_planet(&mars);
    let atmo = sample_atmosphere(&mars, 18_000.0, 3.0);
    let axial_kin = AeroBodyKinematics {
        orientation: QuatBodyToLocal::identity(),
        velocity_cg_local: Vec3Local::new(1_200.0, 0.0, 0.0),
        wind_local: Vec3Local::zero(),
        omega_body: Vec3Body::zero(),
    };

    let shapes = [
        AeroShape::GeodesicSphere {
            radius_m: 1.5,
            subdivisions: 2,
        },
        AeroShape::SphereCone {
            half_angle_rad: 62.0_f64.to_radians(),
            r_base: 1.9,
            r_nose: 0.75,
            total_length_m: Some(2.4),
            aft_cap_radius_m: Some(0.35),
        },
        AeroShape::Cylinder {
            radius_m: 1.2,
            length_m: 3.0,
            radial_segments: 24,
        },
        AeroShape::Box {
            half_extents_m: [1.4, 0.9, 0.9],
        },
    ];

    for shape in &shapes {
        let mesh = generate_aero_mesh(shape, Vec3Body::zero(), 230.0);
        assert!(mesh.panel_count() >= 12);
        assert_eq!((mesh.centroids_x.as_ptr() as usize) % 64, 0);

        let out = solver.evaluate(&mesh, &atmo, &axial_kin);
        assert!(
            out.force_body.x() < -10.0,
            "debe generar resistencia axial apreciable para {shape:?}, fx={}",
            out.force_body.x()
        );
        assert!(
            out.force_body.y().abs() < 1e-8 && out.force_body.z().abs() < 1e-8,
            "simetría axial violada en {shape:?}: fy={}, fz={}",
            out.force_body.y(),
            out.force_body.z()
        );
    }
}

#[test]
fn g5a_glb_asset_variant_is_reserved_and_rejected_without_loader() {
    let mut bp = vehicles::mars2020_blueprint().clone();
    bp.stages[0].geometry = GeometrySource::GlbAsset {
        uri: "assets/vehicles/future_probe.glb".to_string(),
        scale: [1.0, 1.0, 1.0],
        origin_offset_m: [0.0, 0.0, 0.0],
    };
    let json = bp.to_json_pretty().expect("serialización JSON");
    let err = VehicleBlueprint::from_json(&json).unwrap_err();
    assert_eq!(
        err,
        BlueprintError::GlbAssetNotImplemented("assets/vehicles/future_probe.glb".to_string())
    );
}

#[test]
fn g5a_physics_core_blueprint_and_generators_have_zero_domain_leakage() {
    let forbidden = [
        "mars",
        "jezero",
        "perseverance",
        "skycrane",
        "pica",
        "mola",
        "mr80",
        "apollo",
        "earth",
        "moon",
        "titan",
        "3389500",
        "1.9027",
    ];
    let files = [
        (
            "crates/physics_core/src/blueprint.rs",
            include_str!("../../physics_core/src/blueprint.rs"),
        ),
        (
            "crates/physics_core/src/aero/generators.rs",
            include_str!("../../physics_core/src/aero/generators.rs"),
        ),
    ];
    for (path, src) in files {
        let lower = src.to_ascii_lowercase();
        for token in forbidden {
            assert!(
                !lower.contains(token),
                "fuga de dominio '{token}' detectada en {path}"
            );
        }
    }
}

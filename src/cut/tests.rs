use super::*;
use std::sync::Arc;
use crate::repair;

fn mesh_of(positions: Vec<[f32; 3]>, indices: Vec<u32>) -> Mesh {
    let mut m = Mesh {
        normals: vec![[0.0; 3]; positions.len()],
        parts: vec![Part { first: 0, count: indices.len() as u32, texture: None }],
        positions,
        indices,
        ..Default::default()
    };
    m.fill_missing_normals();
    m
}

fn cube(size: f32) -> Mesh {
    let p = (0..8).map(|i| [(i & 1) as f32 * size, ((i >> 1) & 1) as f32 * size, ((i >> 2) & 1) as f32 * size]).collect();
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let idx = quads.iter().flat_map(|q| [q[0], q[1], q[2], q[0], q[2], q[3]]).collect();
    mesh_of(p, idx)
}

/// Tore couché dans le plan XY.
fn torus(major: f32, minor: f32) -> Mesh {
    let (nu, nv) = (64u32, 24u32);
    let mut p = Vec::new();
    for i in 0..nu {
        let a = std::f32::consts::TAU * (i as f32 + 0.37) / nu as f32;
        for j in 0..nv {
            let b = std::f32::consts::TAU * j as f32 / nv as f32;
            let r = major + minor * b.cos();
            p.push([r * a.cos(), r * a.sin(), minor * b.sin()]);
        }
    }
    let mut idx = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let v = |i: u32, j: u32| (i % nu) * nv + j % nv;
            let (a, b, c, d) = (v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1));
            idx.extend([a, b, c, a, c, d]);
        }
    }
    mesh_of(p, idx)
}

fn octahedron(r: f32) -> Mesh {
    let p = vec![[r, 0.0, 0.0], [0.0, r, 0.0], [-r, 0.0, 0.0], [0.0, -r, 0.0], [0.0, 0.0, r], [0.0, 0.0, -r]];
    let mut idx = Vec::new();
    for k in 0..4u32 {
        let (a, b) = (k, (k + 1) % 4);
        idx.extend([a, b, 4, b, a, 5]);
    }
    mesh_of(p, idx)
}

fn assert_clean(m: &Mesh, what: &str) {
    let r = repair::check(m);
    assert!(r.printable() && r.degenerate == 0 && r.duplicate_vertices == 0, "{what} : {r:?}");
}

fn params(axis: Axis, position_mm: f32) -> Params {
    Params { axis, position_mm, ..Default::default() }
}

#[test]
fn cube_coupe_sans_tenons() {
    let m = cube(20.0);
    let p = Params { pins: false, ..params(Axis::Z, 8.0) };
    let out = cut(&m, &p, 1.0).unwrap();
    assert_eq!(out.islands, 1);
    assert_eq!(out.pins, 0);
    for (k, h) in out.halves.iter().enumerate() {
        assert_clean(h, &format!("moitié {k}"));
    }
    assert_clean(&out.mesh, "ensemble");
    let v = [0, 1].map(|k| out.halves[k].stats().volume);
    assert!((v[0] - 20.0 * 20.0 * 8.0).abs() < 1e-2, "{v:?}");
    assert!((v[1] - 20.0 * 20.0 * 12.0).abs() < 1e-2, "{v:?}");
}

#[test]
fn cube_coupe_avec_tenons() {
    let m = cube(40.0);
    for shape in [Shape::Round, Shape::Square] {
        for on_positive in [false, true] {
            let p = Params { shape, pins_on_positive: on_positive, ..params(Axis::Z, 20.0) };
            let out = cut(&m, &p, 1.0).unwrap();
            assert!(out.pins >= 1, "{shape:?}");
            for (k, h) in out.halves.iter().enumerate() {
                assert_clean(h, &format!("{shape:?} moitié {k}"));
            }
            assert_clean(&out.mesh, "ensemble");
            assert_eq!(repair::check(&out.mesh).shells, 2);
            // Le tenon ajoute du volume d'un côté, le trou (plus large) en retire de l'autre
            let v = [0, 1].map(|k| out.halves[k].stats().volume);
            let (pin_side, hole_side) = if on_positive { (v[1], v[0]) } else { (v[0], v[1]) };
            assert!(pin_side > 40.0 * 40.0 * 20.0 && hole_side < 40.0 * 40.0 * 20.0);
            assert!(hole_side + pin_side < 2.0 * 40.0 * 40.0 * 20.0);
        }
    }
}

#[test]
fn tore_coupe_a_travers_ses_deux_bras() {
    let m = torus(20.0, 6.0);
    let p = Params { diameter_mm: 4.0, height_mm: 5.0, ..params(Axis::X, 0.0) };
    let out = cut(&m, &p, 1.0).unwrap();
    assert_eq!(out.islands, 2);
    assert_eq!(out.pins, 2, "un tenon par bras");
    assert_eq!(out.islands_without_pins, 0);
    for (k, h) in out.halves.iter().enumerate() {
        assert_clean(h, &format!("moitié {k}"));
        assert_eq!(repair::check(h).shells, 1);
    }
    assert_clean(&out.mesh, "ensemble");
    // Chaque moitié est un arc d'un seul tenant : deux morceaux en tout
    assert_eq!(repair::check(&out.mesh).shells, 2);
}

#[test]
fn tenon_entre_dans_son_trou_avec_le_jeu() {
    let m = cube(30.0);
    for shape in [Shape::Round, Shape::Square] {
        let p = Params { shape, count: Some(1), diameter_mm: 5.0, height_mm: 6.0, clearance_mm: 0.2, ..params(Axis::Z, 15.0) };
        let out = cut(&m, &p, 1.0).unwrap();
        assert_eq!(out.pins, 1);
        let c = out.pin_centers[0];
        let (u, v) = out.plane.frame();
        // Écart au centre sur le plan : rayon pour un rond, demi-côté pour un carré
        let reach = |q: DVec3| {
            let d = q - c;
            let (x, y) = (d.dot(u), d.dot(v));
            if shape == Shape::Round { x.hypot(y) } else { x.abs().max(y.abs()) }
        };
        let height = |q: DVec3| out.plane.distance(q);
        let pts = |k: usize| out.halves[k].positions.iter().map(|q| Vec3::from(*q).as_dvec3()).collect::<Vec<_>>();
        // Tenon : sur la moitié négative, au-dessus du plan
        let pin: Vec<DVec3> = pts(0).into_iter().filter(|q| height(*q) > 1e-4).collect();
        let pin_reach = pin.iter().map(|q| reach(*q)).fold(0.0, f64::max);
        let pin_top = pin.iter().map(|q| height(*q)).fold(0.0, f64::max);
        assert!((pin_reach - 2.5).abs() < 1e-3, "{shape:?} : tenon {pin_reach}");
        assert!((pin_top - 6.0).abs() < 1e-3);
        // Trou : sommets de la moitié positive proches de l'axe, hors du centre du fond
        let hole: Vec<DVec3> = pts(1).into_iter().filter(|q| reach(*q) < 5.0 && reach(*q) > 1e-3).collect();
        let hole_reach = hole.iter().map(|q| reach(*q)).fold(f64::MAX, f64::min);
        let hole_depth = hole.iter().map(|q| height(*q)).fold(0.0, f64::max);
        assert!((hole_reach - 2.7).abs() < 1e-3, "{shape:?} : trou {hole_reach}");
        assert!((hole_depth - 6.2).abs() < 1e-3);
        assert!((hole_reach - pin_reach - 0.2).abs() < 1e-3 && (hole_depth - pin_top - 0.2).abs() < 1e-3);
    }
}

#[test]
fn sommets_sur_le_plan() {
    let m = octahedron(10.0);
    let out = cut(&m, &Params { pins: false, ..params(Axis::Z, 0.0) }, 1.0).unwrap();
    for h in &out.halves {
        assert_clean(h, "octaèdre");
    }
    // Plan incliné qui passe par deux sommets
    let p = Params { pins: false, tilt_deg: [45.0, 0.0], ..params(Axis::X, 0.0) };
    let out = cut(&m, &p, 1.0).unwrap();
    for h in &out.halves {
        assert_clean(h, "octaèdre incliné");
    }
}

#[test]
fn plan_hors_du_modele() {
    assert!(cut(&cube(10.0), &params(Axis::Z, 12.0), 1.0).is_err());
    assert!(cut(&cube(10.0), &params(Axis::Z, 10.0), 1.0).is_err());
}

#[test]
fn moities_retrouvees_dans_le_modele_coupe() {
    let m = torus(20.0, 6.0);
    let p = Params { diameter_mm: 4.0, height_mm: 5.0, ..params(Axis::X, 3.0) };
    let out = cut(&m, &p, 1.0).unwrap();
    let back = split_at(&out.mesh, out.halves[0].triangle_count());
    for k in 0..2 {
        assert_eq!(back[k].triangle_count(), out.halves[k].triangle_count());
        assert!((back[k].stats().volume - out.halves[k].stats().volume).abs() < 1e-3);
    }
}

#[test]
fn couleurs_textures_et_parties_suivent() {
    let mut m = cube(30.0);
    let n = m.positions.len();
    m.colors = Some((0..n).map(|i| [i as u8 * 30, 100, 200, 255]).collect());
    m.uvs = Some((0..n).map(|i| [i as f32 / n as f32, 0.5]).collect());
    m.textures = vec![Arc::new(crate::mesh::Texture { width: 1, height: 1, rgba: vec![255; 4], encoded: None, pbr: None })];
    m.parts = vec![Part { first: 0, count: 18, texture: Some(0) }, Part { first: 18, count: 18, texture: None }];
    let out = cut(&m, &params(Axis::Z, 15.0), 1.0).unwrap();
    assert!(out.pins >= 1);
    for h in out.halves.iter().chain([&out.mesh]) {
        let n = h.positions.len();
        assert_eq!(h.colors.as_ref().unwrap().len(), n);
        assert_eq!(h.uvs.as_ref().unwrap().len(), n);
        assert_eq!(h.normals.len(), n);
        assert_eq!(h.parts.iter().map(|p| p.count).sum::<u32>() as usize, h.indices.len());
        assert!(h.parts.iter().any(|p| p.texture == Some(0)) && h.parts.iter().any(|p| p.texture.is_none()));
        assert_clean(h, "cube coloré");
    }
}

#[test]
fn plan_decale_puis_incline_autour_de_son_centre() {
    let p = Params { offset_mm: [3.0, -2.0], tilt_deg: [20.0, 0.0], ..params(Axis::Z, 5.0) };
    let plane = p.plane(Vec3::ZERO, Vec3::splat(10.0), 1.0);
    assert!((plane.origin - DVec3::new(8.0, 3.0, 5.0)).length() < 1e-9, "{:?}", plane.origin);
    // Sans inclinaison, le décalage ne change pas la coupe
    let flat = Params { offset_mm: [3.0, -2.0], ..params(Axis::Z, 5.0) }.plane(Vec3::ZERO, Vec3::splat(10.0), 1.0);
    assert!(flat.distance(DVec3::new(5.0, 5.0, 5.0)).abs() < 1e-12);
}

/// U de 30 × 30 mm (deux bras de 10 mm de large, montants vers +Y), épais de 10 mm.
fn u_shape() -> Mesh {
    let poly: [[f32; 2]; 10] = [[0., 0.], [30., 0.], [30., 10.], [30., 30.], [20., 30.], [20., 10.], [10., 10.], [10., 30.], [0., 30.], [0., 10.]];
    let caps: [[u32; 3]; 8] = [[0, 1, 2], [0, 2, 5], [0, 5, 6], [0, 6, 9], [5, 2, 3], [5, 3, 4], [9, 6, 7], [9, 7, 8]];
    let n = poly.len() as u32;
    let p = [0.0, 10.0].iter().flat_map(|&z| poly.iter().map(move |q| [q[0], q[1], z])).collect();
    let mut idx = Vec::new();
    for c in caps {
        idx.extend([c[0], c[2], c[1]]);
        idx.extend(c.map(|i| i + n));
    }
    for i in 0..n {
        let j = (i + 1) % n;
        idx.extend([i, j, j + n, i, j + n, i + n]);
    }
    mesh_of(p, idx)
}

#[test]
fn coupe_d_un_seul_ilot_detache_ce_qu_il_porte() {
    let m = u_shape();
    assert_clean(&m, "U");
    // Le plan y = 20 traverse les deux bras ; seul le bras gauche est coupé
    let p = Params { pins: false, ..params(Axis::Y, 20.0) };
    let all = cut(&m, &p, 1.0).unwrap();
    assert_eq!((all.islands, all.islands_total), (2, 2));
    let out = cut_picked(&m, &p, 1.0, &[DVec3::new(5.0, 25.0, 5.0)]).unwrap();
    assert_eq!((out.islands, out.islands_total), (1, 2));
    assert!(out.summary(&p).contains("1 îlot de coupe choisi sur 2"), "{}", out.summary(&p));
    for (k, h) in out.halves.iter().enumerate() {
        assert_clean(h, &format!("moitié {k}"));
    }
    let v = [0, 1].map(|k| out.halves[k].stats().volume);
    assert!((v[0] - 6000.0).abs() < 1e-2 && (v[1] - 1000.0).abs() < 1e-2, "{v:?}");
    let back = split_at(&out.mesh, out.halves[0].triangle_count());
    assert!((back[1].stats().volume - 1000.0).abs() < 1e-2);
    // Avec des tenons
    let p = Params { diameter_mm: 3.0, height_mm: 4.0, ..params(Axis::Y, 20.0) };
    let out = cut_picked(&m, &p, 1.0, &[DVec3::new(5.0, 0.0, 5.0)]).unwrap();
    assert_eq!(out.pins, 1);
    for (k, h) in out.halves.iter().enumerate() {
        assert_clean(h, &format!("moitié {k} avec tenon"));
    }
}

#[test]
fn coupe_partielle_qui_ne_detache_rien_refusee() {
    // Un anneau coupé d'un seul côté reste d'un seul tenant
    let m = torus(20.0, 6.0);
    let p = Params { pins: false, ..params(Axis::X, 0.0) };
    let e = cut_picked(&m, &p, 1.0, &[DVec3::new(0.0, 20.0, 0.0)]).err().unwrap().to_string();
    assert!(e.contains("ne détache rien"), "{e}");
    // Point hors de la section
    let e = cut_picked(&m, &p, 1.0, &[DVec3::new(0.0, 0.0, 0.0)]).err().unwrap().to_string();
    assert!(e.contains("plus sur le plan"), "{e}");
    // Les deux îlots choisis : coupe complète
    let out = cut_picked(&m, &p, 1.0, &[DVec3::new(0.0, 20.0, 0.0), DVec3::new(3.0, -20.0, 1.0)]).unwrap();
    assert_eq!((out.islands, out.islands_total), (2, 2));
}

#[test]
fn section_trouve_l_ilot_sous_un_point() {
    let m = u_shape();
    let plane = params(Axis::Y, 20.0).plane(m.stats().min, m.stats().max, 1.0);
    let sec = Section::new(&m, plane, &weld_ids(&m)).unwrap();
    assert_eq!(sec.count(), 2);
    let (a, b) = (sec.island_at(DVec3::new(5.0, 0.0, 5.0)), sec.island_at(DVec3::new(25.0, 3.0, 5.0)));
    assert!(a.is_some() && b.is_some() && a != b);
    assert_eq!(sec.island_at(DVec3::new(15.0, 20.0, 5.0)), None);
    assert_eq!(sec.outline(a.unwrap()).len(), 1);
}

#[test]
fn plan_redonne_sur_l_axe_le_plus_proche() {
    let (min, max, unit) = (Vec3::new(-3.0, 1.0, 2.0), Vec3::new(7.0, 9.0, 12.0), 0.5);
    let mut seed = 12345u64;
    let mut rnd = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((seed >> 33) as f64 / (1u64 << 31) as f64) as f32
    };
    for n in 0..300 {
        let p = Params {
            axis: Axis::ALL[n % 3],
            position_mm: rnd() * 10.0,
            tilt_deg: [rnd() * 360.0 - 180.0, rnd() * 360.0 - 180.0],
            offset_mm: [rnd() * 4.0 - 2.0, rnd() * 4.0 - 2.0],
            pins_on_positive: n % 2 == 0,
            ..Default::default()
        };
        let plane = p.plane(min, max, unit);
        let q = p.on_nearest_axis(plane, min, max, unit);
        let again = q.plane(min, max, unit);
        // Même plan, au signe de la normale près, et tenons du même côté de la matière
        let side = |p: &Params, pl: &Plane| if p.pins_on_positive { -pl.normal } else { pl.normal };
        assert!(side(&p, &plane).dot(side(&q, &again)) > 1.0 - 1e-9, "{p:?} → {q:?}");
        assert!((again.origin - plane.origin).length() < 1e-4, "{p:?} → {q:?}");
        // Axe le plus proche, inclinaisons dans les bornes du panneau
        let k = q.axis.index();
        assert!((0..3).all(|j| plane.normal[j].abs() <= plane.normal[k].abs() + 1e-12));
        assert!(q.tilt_deg.iter().all(|t| t.abs() <= 45.0 + 1e-3), "{q:?}");
    }
    // Plan droit : rien ne change
    let p = params(Axis::Y, 4.0);
    let q = p.on_nearest_axis(p.plane(min, max, unit), min, max, unit);
    assert_eq!((q.axis, q.pins_on_positive), (Axis::Y, p.pins_on_positive));
    assert!((q.position_mm - 4.0).abs() < 1e-5 && q.tilt_deg.iter().chain(&q.offset_mm).all(|t| t.abs() < 1e-5), "{q:?}");
}

#[test]
fn recoupe_d_un_morceau_avec_tenons() {
    // Cube coupé en deux sur Z avec tenons, puis le bas recoupé sur X, seul, avec tenons aussi
    let m = cube(40.0);
    let p = Params { axis: Axis::Z, position_mm: 20.0, ..Default::default() };
    let one = cut(&m, &p, 1.0).unwrap();
    assert!(one.pins > 0);
    assert_eq!(one.pieces.count(), 2);
    assert_eq!(one.pieces.roles(), vec![PIN, HOLE]);
    for (x, z) in [(25.0f32, 10.0f64), (15.0, 10.0)] {
        let q = Params { axis: Axis::X, position_mm: x, ..Default::default() };
        let two = recut(&one.mesh, &q, 1.0, &[DVec3::new(f64::from(x), 20.0, z)], Some(&one.pieces)).unwrap();
        assert!(two.pins > 0, "x = {x}");
        let pieces = &two.pieces;
        assert_eq!(pieces.count(), 3, "x = {x}");
        // Le haut garde son numéro et ses trous ; le bas en deux, tenons d'avant d'un seul côté
        let top = pieces.mesh(&two.mesh, 1);
        assert!(top.stats().min.z > 25.0, "x = {x}");
        // Nouveaux tenons à gauche (x < plan), trous à droite ; les anciens tenons suivent leur côté
        let roles = pieces.roles();
        assert_eq!(roles[1], HOLE, "x = {x}");
        assert!(roles[0] & PIN != 0 && roles[2] & HOLE != 0, "x = {x} : {roles:?}");
        for c in &one.pin_centers {
            let k = if c.x < f64::from(x) { 0 } else { 2 };
            assert!(roles[k] & PIN != 0, "x = {x} : ancien tenon en {c} sur le morceau {} {roles:?}", k + 1);
        }
        assert_eq!(roles[0] & HOLE, 0, "x = {x} : {roles:?}");
        let mut total = 0;
        for k in 0..3 {
            let piece = pieces.mesh(&two.mesh, k);
            assert_clean(&piece, &format!("morceau {} (x = {x})", k + 1));
            total += piece.triangle_count();
        }
        assert_eq!(total, two.mesh.triangle_count());
    }
    // Recoupe juste sous les anciens tenons : pas de trou qui les traverse
    let q = Params { axis: Axis::Z, position_mm: 17.0, ..Default::default() };
    let two = recut(&one.mesh, &q, 1.0, &[DVec3::new(20.0, 20.0, 17.0)], Some(&one.pieces)).unwrap();
    for k in 0..two.pieces.count() {
        assert_clean(&two.pieces.mesh(&two.mesh, k), &format!("morceau {} (z = 17)", k + 1));
    }
}

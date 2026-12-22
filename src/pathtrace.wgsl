// Rendu réaliste par tracé de chemins : GGX + diffus, métal, transmission avec absorption, trois
// boîtes à lumière échantillonnées directement (MIS), sol diffus qui se fond dans le fond,
// accumulation progressive.

struct P {
    inv_view_proj: mat4x4<f32>,
    model: mat4x4<f32>,
    inv_model: mat4x4<f32>,
    cam_pos: vec4<f32>,     // w : 1 si orthographique
    base_color: vec4<f32>,  // linéaire ; w : couleurs du fichier
    look: vec4<f32>,        // x : facettes, y : brillance, z : exposition, w : albédo du sol
    floor: vec4<f32>,       // x, z : centre ; y : hauteur du sol ; w : rayon du modèle
    bg_top: vec4<f32>,
    bg_bot: vec4<f32>,
    key: vec4<f32>,         // direction vers la lumière, w : éclairement
    fill: vec4<f32>,
    rim: vec4<f32>,
    mat: vec4<f32>,         // métal, translucidité, indice de réfraction, veines de bois
    medium: vec4<f32>,      // x : opacité par unité du modèle, y : axe du bois, z : matières du fichier, w : diffusion
    back: vec4<f32>,        // contre-jour : direction de la lumière (depuis la caméra), w : intensité
    frame: vec4<u32>,       // largeur, hauteur, échantillons faits, échantillons à ajouter
    tile: vec4<u32>,        // bande : première ligne, fin ; échelle de l'aperçu écrit (0 : image pleine), montré
};

struct Node {
    mn: vec3<f32>,
    left_first: u32,
    mx: vec3<f32>,
    count: u32,
};

struct Vert {
    p: vec3<f32>,
    u: f32,
    n: vec3<f32>,
    v: f32,
};

@group(0) @binding(0) var<uniform> u: P;
@group(0) @binding(1) var<storage, read> verts: array<Vert>;
@group(0) @binding(2) var<storage, read> colors: array<u32>;
@group(0) @binding(3) var<storage, read> tris: array<vec4<u32>>;
@group(0) @binding(4) var<storage, read> nodes: array<Node>;
@group(0) @binding(5) var<storage, read> texels: array<u32>;
@group(0) @binding(6) var<storage, read> tex_info: array<vec4<u32>>;
@group(0) @binding(7) var<storage, read_write> accum: array<vec4<f32>>;
// Aperçu à résolution réduite, montré là où l'image pleine n'a encore rien
@group(0) @binding(8) var<storage, read_write> preview: array<vec4<f32>>;

const PI: f32 = 3.14159265;
const NONE: u32 = 0xffffffffu;
const MAX_DEPTH: i32 = 6;
// Les traversées d'une matière translucide ne comptent pas comme des rebonds
const MAX_PATH: i32 = 24;

// ------------------------------------------------------------------ hasard

var<private> seed: u32;

fn rand() -> f32 {
    seed = seed * 747796405u + 2891336453u;
    var w = ((seed >> ((seed >> 28u) + 4u)) ^ seed) * 277803737u;
    w = (w >> 22u) ^ w;
    return f32(w >> 8u) / 16777216.0;
}

fn basis(n: vec3<f32>) -> mat3x3<f32> {
    let s = select(-1.0, 1.0, n.z >= 0.0);
    let a = -1.0 / (s + n.z);
    let b = n.x * n.y * a;
    let t = vec3(1.0 + s * n.x * n.x * a, s * b, -s * n.x);
    let bt = vec3(b, s + n.y * n.y * a, -n.y);
    return mat3x3(t, bt, n);
}

// ------------------------------------------------------------------ intersections

struct Hit {
    t: f32,
    tri: u32,
    b: vec2<f32>,
};

fn box_t(n: Node, o: vec3<f32>, inv: vec3<f32>, tmax: f32) -> f32 {
    let t0 = (n.mn - o) * inv;
    let t1 = (n.mx - o) * inv;
    let tn = max(max(min(t0.x, t1.x), min(t0.y, t1.y)), min(t0.z, t1.z));
    let tf = min(min(max(t0.x, t1.x), max(t0.y, t1.y)), max(t0.z, t1.z));
    if tf >= max(tn, 0.0) && tn < tmax {
        return max(tn, 0.0);
    }
    return 1e30;
}

// Le rayon est dans le repère du modèle. `any` : le premier obstacle suffit (ombres).
fn intersect(o: vec3<f32>, d: vec3<f32>, tmax: f32, any: bool) -> Hit {
    var h = Hit(tmax, NONE, vec2(0.0));
    let dd = select(d, vec3(1e-12), abs(d) < vec3(1e-12));
    let inv = 1.0 / dd;
    if box_t(nodes[0], o, inv, h.t) >= 1e30 {
        return h;
    }
    var stack: array<u32, 64>;
    var sp = 0u;
    var ni = 0u;
    loop {
        let n = nodes[ni];
        if n.count > 0u {
            for (var k = n.left_first; k < n.left_first + n.count; k++) {
                let t = tris[k];
                let a = verts[t.x].p;
                let e1 = verts[t.y].p - a;
                let e2 = verts[t.z].p - a;
                let pv = cross(d, e2);
                let det = dot(e1, pv);
                if abs(det) < 1e-20 {
                    continue;
                }
                let id = 1.0 / det;
                let tv = o - a;
                let bu = dot(tv, pv) * id;
                if bu < 0.0 || bu > 1.0 {
                    continue;
                }
                let qv = cross(tv, e1);
                let bv = dot(d, qv) * id;
                if bv < 0.0 || bu + bv > 1.0 {
                    continue;
                }
                let tt = dot(e2, qv) * id;
                if tt > 0.0 && tt < h.t {
                    h = Hit(tt, k, vec2(bu, bv));
                    if any {
                        return h;
                    }
                }
            }
        } else {
            var a = n.left_first;
            var b = a + 1u;
            var ta = box_t(nodes[a], o, inv, h.t);
            var tb = box_t(nodes[b], o, inv, h.t);
            if tb < ta {
                let s = a; a = b; b = s;
                let st = ta; ta = tb; tb = st;
            }
            if ta < 1e30 {
                if tb < 1e30 && sp < 64u {
                    stack[sp] = b;
                    sp++;
                }
                ni = a;
                continue;
            }
        }
        if sp == 0u {
            break;
        }
        sp--;
        ni = stack[sp];
    }
    return h;
}

// Surface touchée dans le repère monde. kind : 0 rien, 1 modèle, 2 sol.
struct Surf {
    kind: u32,
    t: f32,
    p: vec3<f32>,
    ng: vec3<f32>,
    ns: vec3<f32>,
    albedo: vec3<f32>,
    metal: f32,
    rough: f32,
    // Décor d'aperçu (cadre autour d'une lithophanie) : opaque, avec sa couleur et sa texture
    decor: bool,
};

fn srgb(c: vec3<f32>) -> vec3<f32> {
    return select(pow((c + 0.055) / 1.055, vec3(2.4)), c / 12.92, c <= vec3(0.04045));
}

fn texel(ti: u32, uv: vec2<f32>) -> vec3<f32> {
    let info = tex_info[ti];
    let w = info.y;
    let h = info.z;
    let f = fract(uv);
    let x = min(u32(f.x * f32(w)), w - 1u);
    let y = min(u32(f.y * f32(h)), h - 1u);
    return srgb(unpack4x8unorm(texels[info.x + y * w + x]).rgb);
}

fn texel_raw(ti: u32, uv: vec2<f32>) -> vec3<f32> {
    let info = tex_info[ti];
    let f = fract(uv);
    let x = min(u32(f.x * f32(info.y)), info.y - 1u);
    let y = min(u32(f.y * f32(info.z)), info.z - 1u);
    return unpack4x8unorm(texels[info.x + y * info.y + x]).rgb;
}

fn hash3(p: vec3<i32>) -> f32 {
    var h = (u32(p.x) * 73856093u) ^ (u32(p.y) * 19349663u) ^ (u32(p.z) * 83492791u);
    h = (h ^ (h >> 13u)) * 1274126177u;
    return f32((h ^ (h >> 16u)) >> 8u) / 16777216.0;
}

fn vnoise(p: vec3<f32>) -> f32 {
    let c = floor(p);
    let i = vec3<i32>(c);
    let f = p - c;
    let w = f * f * (3.0 - 2.0 * f);
    let x0 = mix(
        mix(hash3(i), hash3(i + vec3(1, 0, 0)), w.x),
        mix(hash3(i + vec3(0, 1, 0)), hash3(i + vec3(1, 1, 0)), w.x),
        w.y,
    );
    let x1 = mix(
        mix(hash3(i + vec3(0, 0, 1)), hash3(i + vec3(1, 0, 1)), w.x),
        mix(hash3(i + vec3(0, 1, 1)), hash3(i + vec3(1, 1, 1)), w.x),
        w.y,
    );
    return mix(x0, x1, w.z);
}

// Bois : cernes autour d'un cœur loin de la pièce, fibres le long de sa plus grande longueur.
fn wood(p: vec3<f32>, base: vec3<f32>) -> vec3<f32> {
    var q = (p - vec3(u.floor.x, u.floor.y, u.floor.z)) / u.floor.w;
    if u.medium.y < 0.5 {
        q = q.yzx;
    } else if u.medium.y < 1.5 {
        q = q.xzy;
    }
    let bend = vnoise(q * vec3(2.0, 2.0, 0.6)) * 0.25;
    let rings = (length(q.xy - vec2(-1.3, -0.7)) + bend) * 16.0 + 0.4 * vnoise(q * vec3(6.0, 6.0, 1.0));
    let f = fract(rings);
    let late = smoothstep(0.55, 0.95, f) * (1.0 - smoothstep(0.95, 1.0, f));
    let fiber = vnoise(q * vec3(120.0, 120.0, 6.0));
    return base * mix(1.0, 0.55, late) * (0.9 + 0.2 * fiber);
}

fn scene(o: vec3<f32>, d: vec3<f32>) -> Surf {
    var s = Surf(0u, 1e30, vec3(0.0), vec3(0.0), vec3(0.0), vec3(0.0), 0.0, 1.0, false);
    // Sol, vu d'en haut seulement ; pas de sol en contre-jour
    if d.y < 0.0 && o.y > u.floor.y && u.back.w <= 0.0 {
        s.t = (u.floor.y - o.y) / d.y;
        s.kind = 2u;
    }
    let om = (u.inv_model * vec4(o, 1.0)).xyz;
    let dm = (u.inv_model * vec4(d, 0.0)).xyz;
    // Une marge pour qu'une plaque posée exactement sur le sol passe devant lui
    let h = intersect(om, dm, s.t + u.floor.w * 1e-3, false);
    if h.tri != NONE {
        s.kind = 1u;
        s.t = h.t;
        let t = tris[h.tri];
        let v0 = verts[t.x];
        let v1 = verts[t.y];
        let v2 = verts[t.z];
        let w = vec3(1.0 - h.b.x - h.b.y, h.b.x, h.b.y);
        let ng = cross(v1.p - v0.p, v2.p - v0.p);
        var ns = v0.n * w.x + v1.n * w.y + v2.n * w.z;
        if u.look.x > 0.5 || dot(ns, ns) < 1e-12 {
            ns = ng;
        }
        s.metal = u.mat.x;
        s.rough = mix(0.7, select(0.1, 0.02, u.mat.y > 0.0), u.look.y);
        // Matière du fichier : facteurs, carte métal/rugosité (G, B), carte de relief
        if t.w != NONE && u.medium.z > 0.5 && tex_info[t.w].w != NONE {
            let row = tex_info[tex_info[t.w].w];
            let uv = vec2(v0.u, v0.v) * w.x + vec2(v1.u, v1.v) * w.y + vec2(v2.u, v2.v) * w.z;
            s.metal = bitcast<f32>(row.z);
            s.rough = bitcast<f32>(row.w);
            if row.x != NONE {
                let mr = texel_raw(row.x, uv);
                s.rough = max(s.rough * mr.g, 0.03);
                s.metal *= mr.b;
            }
            if row.y != NONE && u.look.x < 0.5 {
                let e1 = v1.p - v0.p;
                let e2 = v2.p - v0.p;
                let d1 = vec2(v1.u - v0.u, v1.v - v0.v);
                let d2 = vec2(v2.u - v0.u, v2.v - v0.v);
                let det = d1.x * d2.y - d1.y * d2.x;
                if abs(det) > 1e-12 {
                    let nn = normalize(ns);
                    let tan = (e1 * d2.y - e2 * d1.y) / det;
                    let bit = (e2 * d1.x - e1 * d2.x) / det;
                    // Y du relief vers le haut de l'image : -v, car v descend comme dans le glTF
                    let tu = normalize(tan - nn * dot(nn, tan));
                    let tv = normalize(bit - nn * dot(nn, bit));
                    let m = texel_raw(row.y, uv) * 2.0 - 1.0;
                    ns = tu * m.x - tv * m.y + nn * max(m.z, 0.05);
                }
            }
        }
        s.ng = normalize((u.model * vec4(ng, 0.0)).xyz);
        s.ns = normalize((u.model * vec4(ns, 0.0)).xyz);
        // Alpha de 1/255 au sommet : décor (valeur que les fichiers n'emploient pas)
        s.decor = abs(unpack4x8unorm(colors[t.x]).a * 255.0 - 1.0) < 0.5;
        if u.base_color.w > 0.5 || s.decor {
            let c0 = unpack4x8unorm(colors[t.x]).rgb;
            let c1 = unpack4x8unorm(colors[t.y]).rgb;
            let c2 = unpack4x8unorm(colors[t.z]).rgb;
            var a = srgb(c0 * w.x + c1 * w.y + c2 * w.z);
            if t.w != NONE {
                let uv = vec2(v0.u, v0.v) * w.x + vec2(v1.u, v1.v) * w.y + vec2(v2.u, v2.v) * w.z;
                a *= texel(t.w, uv);
            }
            s.albedo = a;
        } else {
            s.albedo = u.base_color.rgb;
        }
        if u.mat.w > 0.5 && !s.decor {
            s.albedo = wood(o + d * h.t, s.albedo);
        }
    } else if s.kind == 2u {
        s.ng = vec3(0.0, 1.0, 0.0);
        s.ns = s.ng;
        s.albedo = vec3(u.look.w);
    }
    s.p = o + d * s.t;
    // Les deux faces sont visibles : la normale regarde vers le rayon
    if dot(s.ng, d) > 0.0 {
        s.ng = -s.ng;
    }
    if dot(s.ns, s.ng) < 0.0 {
        s.ns = -s.ns;
    }
    return s;
}

fn occluded(o: vec3<f32>, d: vec3<f32>) -> bool {
    let om = (u.inv_model * vec4(o, 1.0)).xyz;
    let dm = (u.inv_model * vec4(d, 0.0)).xyz;
    return intersect(om, dm, 1e30, true).tri != NONE;
}

// ------------------------------------------------------------------ lumières

fn light_dir(i: i32) -> vec4<f32> {
    switch i {
        case 0: { return u.key; }
        case 1: { return u.fill; }
        default: { return u.rim; }
    }
}

// Demi-angle des boîtes (0,32 ; 0,55 ; 0,22 radian), en cosinus
fn light_cos(i: i32) -> f32 {
    switch i {
        case 0: { return 0.94924; }
        case 1: { return 0.85252; }
        default: { return 0.97590; }
    }
}

// Luminance d'une boîte : son éclairement réparti sur son angle solide
fn light_radiance(i: i32) -> vec3<f32> {
    let solid = 2.0 * PI * (1.0 - light_cos(i));
    var tint = array<vec3<f32>, 3>(vec3(1.0, 0.97, 0.92), vec3(0.8, 0.87, 1.0), vec3(0.95, 0.97, 1.0));
    return tint[i] * light_dir(i).w / solid;
}

fn light_pdf(i: i32) -> f32 {
    return 1.0 / (3.0 * 2.0 * PI * (1.0 - light_cos(i)));
}

// Studio : voûte douce et sombre, plus les boîtes à lumière
fn sky(d: vec3<f32>) -> vec3<f32> {
    var c = mix(vec3(0.03), vec3(0.16, 0.17, 0.19), smoothstep(-0.1, 0.8, d.y));
    if u.back.w > 0.0 {
        // Contre-jour : un panneau lumineux derrière la pièce, légèrement chaud
        c += vec3(1.0, 0.96, 0.88) * u.back.w * smoothstep(0.0, 0.5, dot(d, u.back.xyz));
    }
    return c;
}

// Inverse de `tonemap` : le fond ressort à l'écran exactement comme en rendu rapide
fn untonemap(y: vec3<f32>) -> vec3<f32> {
    let t = min(y, vec3(0.98));
    let a = 2.43 * t - 2.51;
    let b = 0.59 * t - 0.03;
    let c = 0.14 * t;
    return (-b - sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
}

fn background(px: vec2<f32>) -> vec3<f32> {
    let uv = vec2(px.x, 1.0 - px.y);
    var c = mix(u.bg_bot.rgb, u.bg_top.rgb, smoothstep(0.0, 1.0, uv.y));
    c *= 1.0 - smoothstep(0.35, 1.1, length(uv - vec2(0.5, 0.55))) * 0.35;
    return untonemap(c) / max(u.look.z, 1e-3);
}

// ------------------------------------------------------------------ matériau

struct Mat {
    albedo: vec3<f32>,
    alpha: f32,   // rugosité²
    ks: f32,      // part spéculaire (0 : mat)
    metal: f32,
};

fn ggx_d(nh: f32, a2: f32) -> f32 {
    let k = nh * nh * (a2 - 1.0) + 1.0;
    return a2 / (PI * k * k);
}

fn smith_g1(x: f32, a2: f32) -> f32 {
    return 2.0 * x / (x + sqrt(a2 + (1.0 - a2) * x * x));
}

fn spec_prob(m: Mat) -> f32 {
    return mix(0.45, 1.0, m.metal) * m.ks;
}

fn brdf(n: vec3<f32>, v: vec3<f32>, l: vec3<f32>, m: Mat) -> vec3<f32> {
    let nl = dot(n, l);
    let nv = max(dot(n, v), 1e-4);
    if nl <= 0.0 {
        return vec3(0.0);
    }
    let h = normalize(v + l);
    let a2 = m.alpha * m.alpha;
    let schlick = pow(1.0 - max(dot(v, h), 0.0), 5.0);
    let f = 0.04 + 0.96 * schlick;
    // Le métal n'a pas de diffus, et ses reflets prennent sa couleur
    let f0 = mix(vec3(0.04), m.albedo, m.metal);
    let spec = ggx_d(max(dot(n, h), 0.0), a2) * smith_g1(nl, a2) * smith_g1(nv, a2) / (4.0 * nl * nv);
    return m.albedo / PI * (1.0 - f * m.ks) * (1.0 - m.metal) + (f0 + (1.0 - f0) * schlick) * spec * m.ks;
}

fn bsdf_pdf(n: vec3<f32>, v: vec3<f32>, l: vec3<f32>, m: Mat) -> f32 {
    let nl = dot(n, l);
    if nl <= 0.0 {
        return 0.0;
    }
    let h = normalize(v + l);
    let a2 = m.alpha * m.alpha;
    let ps = spec_prob(m);
    let spec = ggx_d(max(dot(n, h), 0.0), a2) * max(dot(n, h), 0.0) / (4.0 * max(dot(v, h), 1e-4));
    return (1.0 - ps) * nl / PI + ps * spec;
}

fn sample_bsdf(n: vec3<f32>, v: vec3<f32>, m: Mat) -> vec3<f32> {
    let r1 = rand();
    let r2 = rand();
    let phi = 2.0 * PI * r1;
    let tbn = basis(n);
    if rand() < spec_prob(m) {
        let a2 = m.alpha * m.alpha;
        let ct = sqrt((1.0 - r2) / (1.0 + (a2 - 1.0) * r2));
        let st = sqrt(1.0 - ct * ct);
        let h = tbn * vec3(st * cos(phi), st * sin(phi), ct);
        return reflect(-v, h);
    }
    let r = sqrt(r2);
    return tbn * vec3(r * cos(phi), r * sin(phi), sqrt(max(1.0 - r2, 0.0)));
}

// Réflexion d'un dioptre ; eta : indice de départ / indice d'arrivée. 1 : réflexion totale.
fn fresnel(ci: f32, eta: f32) -> f32 {
    let st2 = eta * eta * (1.0 - ci * ci);
    if st2 >= 1.0 {
        return 1.0;
    }
    let ct = sqrt(1.0 - st2);
    let rs = (eta * ci - ct) / (eta * ci + ct);
    let rp = (ci - eta * ct) / (ci + eta * ct);
    return 0.5 * (rs * rs + rp * rp);
}

// ------------------------------------------------------------------ chemin

fn radiance(o0: vec3<f32>, d0: vec3<f32>, px: vec2<f32>) -> vec3<f32> {
    var o = o0;
    var d = d0;
    var thr = vec3(1.0);
    var l_out = vec3(0.0);
    var last_pdf = 0.0;
    var fade = 0.0;
    let eps = u.floor.w * 2e-4;
    let trans = u.mat.y;
    var inside = false;
    var sigma = vec3(0.0);
    // Le chemin n'a fait que traverser : ce qu'il voit au bout, c'est le fond
    var through = true;
    var bounces = 0;
    // Le chemin a traversé la plaque : derrière, la lampe de la boîte, pas le fond du décor
    var crossed = false;
    for (var depth = 0; depth < MAX_PATH; depth++) {
        var s = scene(o, d);
        if crossed && s.kind == 1u && s.decor {
            s.kind = 0u;
        }
        if inside {
            if s.kind == 1u {
                thr *= exp(-sigma * s.t);
            } else {
                inside = false; // surface ouverte
            }
        }
        if s.kind == 0u {
            if depth == 0 {
                return background(px);
            }
            if through && u.back.w <= 0.0 {
                l_out += thr * background(px);
                break;
            }
            var e = sky(d);
            for (var i = 0; i < 3; i++) {
                let ld = light_dir(i);
                if dot(d, ld.xyz) > light_cos(i) {
                    let pl = light_pdf(i);
                    e += light_radiance(i) * last_pdf * last_pdf / (last_pdf * last_pdf + pl * pl);
                }
            }
            l_out += thr * e;
            break;
        }
        // Le sol s'efface au loin dans le fond
        if s.kind == 2u && through {
            let r = u.floor.w;
            let far = smoothstep(r * 1.2, r * 5.0, length(s.p.xz - u.floor.xz));
            if depth == 0 {
                fade = far;
                if fade >= 0.999 {
                    return background(px);
                }
            } else if rand() < far {
                l_out += thr * background(px);
                break;
            }
        }
        var m = Mat(s.albedo, 1.0, 0.0, 0.0);
        if s.kind == 1u {
            m = Mat(s.albedo, s.rough * s.rough, 1.0, s.metal);
        }
        let v = -d;
        let n = s.ns;
        let p = s.p + s.ng * eps;

        // Translucide : la lumière entre ou se réfléchit sur une micro-facette
        if s.kind == 1u && !s.decor && trans > 0.0 && rand() < trans * (1.0 - s.metal) {
            let a2 = m.alpha * m.alpha;
            let r2 = rand();
            let phi = 2.0 * PI * rand();
            let ct = sqrt((1.0 - r2) / (1.0 + (a2 - 1.0) * r2));
            let st = sqrt(max(1.0 - ct * ct, 0.0));
            var h = basis(n) * vec3(st * cos(phi), st * sin(phi), ct);
            if dot(v, h) < 0.0 {
                h = -h;
            }
            let eta = select(1.0 / u.mat.z, u.mat.z, inside);
            var nd: vec3<f32>;
            var enter = false;
            if rand() < fresnel(dot(v, h), eta) {
                nd = reflect(d, h);
                through = false;
                if dot(nd, s.ng) <= 0.0 {
                    nd = reflect(nd, s.ng);
                }
            } else if rand() < u.medium.w {
                // Matière laiteuse : la lumière qui passe la surface repart dans tous les sens, comme
                // diffusée par la matière juste derrière. Une lithophanie s'éclaire ainsi selon son
                // épaisseur, sans laisser voir la lampe au travers.
                let r = sqrt(rand());
                let a = 2.0 * PI * rand();
                nd = basis(-s.ng) * vec3(r * cos(a), r * sin(a), sqrt(max(1.0 - r * r, 0.0)));
                enter = true;
                through = false;
            } else {
                nd = refract(d, h, eta);
                enter = dot(nd, s.ng) < 0.0;
            }
            if enter {
                if !inside {
                    // Une matière très colorée absorbe plus, dans les teintes qu'elle n'a pas
                    sigma = u.medium.x * (1.0 - 2.0 * log(max(s.albedo, vec3(0.01))));
                }
                inside = !inside;
                crossed = true;
                o = s.p - s.ng * eps;
            } else {
                o = p;
            }
            d = normalize(nd);
            last_pdf = 1e6;
            continue;
        }

        // Lumière directe : une boîte tirée au hasard
        let li = min(i32(rand() * 3.0), 2);
        let ld = light_dir(li).xyz;
        let ct = mix(1.0, light_cos(li), rand());
        let st = sqrt(max(1.0 - ct * ct, 0.0));
        let phi = 2.0 * PI * rand();
        let l = basis(ld) * vec3(st * cos(phi), st * sin(phi), ct);
        if dot(l, s.ng) > 0.0 && dot(l, n) > 0.0 {
            // Une pièce translucide laisse passer une partie de la lumière
            let vis = select(1.0, 0.75 * trans, occluded(p, l));
            if vis > 0.0 {
                let pl = light_pdf(li);
                let pb = bsdf_pdf(n, v, l, m);
                let w = pl * pl / (pl * pl + pb * pb);
                l_out += thr * brdf(n, v, l, m) * dot(n, l) * light_radiance(li) / pl * w * vis;
            }
        }

        // Rebond
        let nd = sample_bsdf(n, v, m);
        let pdf = bsdf_pdf(n, v, nd, m);
        if pdf <= 1e-6 || dot(nd, s.ng) <= 0.0 {
            break;
        }
        thr *= brdf(n, v, nd, m) * dot(n, nd) / pdf;
        last_pdf = pdf;
        o = p;
        d = nd;
        through = false;
        if bounces + 1 >= MAX_DEPTH {
            break;
        }
        bounces++;
        if bounces > 2 {
            let q = clamp(max(thr.x, max(thr.y, thr.z)), 0.05, 0.95);
            if rand() > q {
                break;
            }
            thr /= q;
        }
    }
    return mix(l_out, background(px), fade);
}

@compute @workgroup_size(8, 8)
fn trace(@builtin(global_invocation_id) gid: vec3<u32>) {
    // Aperçu : une grille plus grossière ; sinon une bande de lignes de l'image pleine
    let scale = max(u.tile.z, 1u);
    let size = (u.frame.xy + vec2(scale - 1u)) / scale;
    let id = vec2(gid.x, gid.y + u.tile.x);
    if id.x >= size.x || id.y >= min(size.y, u.tile.y) {
        return;
    }
    var sum = vec4(0.0);
    for (var k = 0u; k < u.frame.w; k++) {
        seed = (id.y * size.x + id.x) * 9781u + (u.frame.z + k) * 6271u + 1u;
        _ = rand();
        let px = (vec2<f32>(id) + vec2(rand(), rand())) / vec2<f32>(size);
        let ndc = vec2(px.x * 2.0 - 1.0, 1.0 - px.y * 2.0);
        let a = u.inv_view_proj * vec4(ndc, 0.0, 1.0);
        let b = u.inv_view_proj * vec4(ndc, 1.0, 1.0);
        let o = a.xyz / a.w;
        let d = normalize(b.xyz / b.w - o);
        var c = radiance(o, d, px);
        // Coupe les rares échantillons extrêmes (lucioles) ; ignore les calculs ratés
        let lum = dot(c, vec3(0.2126, 0.7152, 0.0722));
        if lum >= 0.0 && lum < 1e30 && all(c >= vec3(0.0)) {
            if lum > 20.0 {
                c *= 20.0 / lum;
            }
            sum += vec4(c, 1.0);
        }
    }
    let i = id.y * size.x + id.x;
    if u.tile.z > 0u {
        preview[i] = sum;
    } else {
        // Remise à zéro à chaque changement de vue
        accum[i] += sum;
    }
}

// ------------------------------------------------------------------ affichage

fn tonemap(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51; let b = 0.03; let c = 2.43; let d = 0.59; let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3(0.0), vec3(1.0));
}

@vertex
fn vs_blit(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    return vec4(uv * 2.0 - 1.0, 0.0, 1.0);
}

fn preview_at(p: vec2<i32>, size: vec2<i32>) -> vec3<f32> {
    let q = clamp(p, vec2(0), size - 1);
    let a = preview[u32(q.y * size.x + q.x)];
    return a.rgb / max(a.w, 1.0);
}

// Aperçu agrandi en douceur (bilinéaire)
fn from_preview(pos: vec2<f32>) -> vec3<f32> {
    let s = u.tile.w;
    let size = vec2<i32>((u.frame.xy + vec2(s - 1u)) / s);
    let f = pos / f32(s) - 0.5;
    let i = vec2<i32>(floor(f));
    let t = f - floor(f);
    let top = mix(preview_at(i, size), preview_at(i + vec2(1, 0), size), t.x);
    let bot = mix(preview_at(i + vec2(0, 1), size), preview_at(i + vec2(1, 1), size), t.x);
    return mix(top, bot, t.y);
}

@fragment
fn fs_blit(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let x = min(u32(pos.x), u.frame.x - 1u);
    let y = min(u32(pos.y), u.frame.y - 1u);
    let a = accum[y * u.frame.x + x];
    var c = a.rgb / max(a.w, 1.0);
    if a.w == 0.0 && u.tile.w > 0u {
        c = from_preview(pos.xy);
    }
    return vec4(tonemap(c * u.look.z), 1.0);
}

struct U {
    view_proj: mat4x4<f32>,
    model: mat4x4<f32>,
    cam_pos: vec4<f32>,     // xyz : œil, w : 1 si orthographique
    cam_fwd: vec4<f32>,     // xyz : direction de visée, w : rayon du modèle
    base_color: vec4<f32>,  // linéaire
    key: vec4<f32>,         // direction (vers la lumière), w : intensité
    fill: vec4<f32>,
    rim: vec4<f32>,
    params: vec4<f32>,      // x : facettes, y : couleurs de sommets, z : exposition, w : brillance
    grid: vec4<f32>,        // x, z : centre ; y : hauteur du sol ; w : taille d'une case
    grid2: vec4<f32>,       // x : étendue ; y : opacité ; z, w : demi-emprise de l'ombre
    bg_top: vec4<f32>,
    bg_bot: vec4<f32>,
    grid_color: vec4<f32>,
    edge_color: vec4<f32>,
    section: vec4<f32>,     // plan de coupe (repère du fichier) : xyz normale côté retiré, w décalage ; nul sans coupe
    section_color: vec4<f32>,
};

@group(0) @binding(0) var<uniform> u: U;
// Texture de couleur de la partie dessinée (blanc 1×1 si aucune)
@group(1) @binding(0) var tex: texture_2d<f32>;
@group(1) @binding(1) var tex_sampler: sampler;

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    return select(pow((c + 0.055) / 1.055, vec3(2.4)), c / 12.92, c <= vec3(0.04045));
}

fn tonemap(x: vec3<f32>) -> vec3<f32> {
    // Approximation ACES (Narkowicz)
    let a = 2.51; let b = 0.03; let c = 2.43; let d = 0.59; let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3(0.0), vec3(1.0));
}

// ------------------------------------------------------------------ fond

struct BgOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_bg(@builtin(vertex_index) i: u32) -> BgOut {
    let uv = vec2<f32>(f32((i << 1u) & 2u), f32(i & 2u));
    var o: BgOut;
    o.pos = vec4(uv * 2.0 - 1.0, 0.0, 1.0);
    o.uv = uv;
    return o;
}

@fragment
fn fs_bg(in: BgOut) -> @location(0) vec4<f32> {
    let t = clamp(in.uv.y, 0.0, 1.0);
    var c = mix(u.bg_bot.rgb, u.bg_top.rgb, smoothstep(0.0, 1.0, t));
    let d = length(in.uv - vec2(0.5, 0.55));
    c *= 1.0 - smoothstep(0.35, 1.1, d) * 0.35;
    return vec4(c, 1.0);
}

// ------------------------------------------------------------------ modèle

struct VIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv: vec2<f32>,
};

struct VOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) color: vec4<f32>,
    @location(3) uv: vec2<f32>,
    @location(4) local: vec3<f32>,
};

fn has_section() -> bool {
    return dot(u.section.xyz, u.section.xyz) > 0.0;
}

// Du côté retiré par la coupe
fn cut_away(local: vec3<f32>) -> bool {
    return has_section() && dot(local, u.section.xyz) > u.section.w;
}

@vertex
fn vs_mesh(v: VIn) -> VOut {
    let w = u.model * vec4(v.pos, 1.0);
    var o: VOut;
    o.clip = u.view_proj * w;
    o.world = w.xyz;
    o.normal = (u.model * vec4(v.normal, 0.0)).xyz;
    o.color = v.color;
    o.uv = v.uv;
    o.local = v.pos;
    return o;
}

fn view_dir(world: vec3<f32>) -> vec3<f32> {
    if u.cam_pos.w > 0.5 {
        return -u.cam_fwd.xyz;
    }
    return normalize(u.cam_pos.xyz - world);
}

@fragment
fn fs_mesh(in: VOut, @builtin(front_facing) front: bool) -> @location(0) vec4<f32> {
    // Échantillonné avant tout branchement (dérivées valides)
    let texel = textureSample(tex, tex_sampler, in.uv).rgb;
    if cut_away(in.local) {
        discard;
    }
    // Face vue de dos à travers la coupe : c'est la matière tranchée, hachurée d'une teinte unie
    if has_section() && !front {
        let stripe = fract((in.clip.x + in.clip.y) / 16.0) < 0.5;
        return vec4(select(u.section_color.rgb * 0.72, u.section_color.rgb, stripe), 1.0);
    }
    var n = normalize(in.normal);
    if u.params.x > 0.5 {
        n = normalize(cross(dpdx(in.world), dpdy(in.world)));
    }
    let v = view_dir(in.world);
    if dot(n, v) < 0.0 {
        n = -n;
    }
    var albedo = u.base_color.rgb;
    // Alpha de 1/255 : décor d'aperçu, toujours avec sa couleur et sa texture
    if u.params.y > 0.5 || abs(in.color.a * 255.0 - 1.0) < 0.5 {
        albedo = srgb_to_linear(in.color.rgb) * texel;
    }

    let sky = vec3(0.62, 0.68, 0.80);
    let ground = vec3(0.20, 0.19, 0.18);
    let hemi = mix(ground, sky, n.y * 0.5 + 0.5) * 0.34;

    let kl = normalize(u.key.xyz);
    let kd = max(dot(n, kl), 0.0) * u.key.w;
    let fd = max((dot(n, normalize(u.fill.xyz)) + 0.25) / 1.25, 0.0) * u.fill.w;
    let h = normalize(kl + v);
    let gloss = u.params.w;
    let spec = pow(max(dot(n, h), 0.0), mix(12.0, 96.0, gloss)) * mix(0.08, 0.45, gloss) * u.key.w;
    let fres = pow(1.0 - max(dot(n, v), 0.0), 3.0);
    let rim = fres * u.rim.w * (0.4 + 0.6 * max(dot(n, normalize(u.rim.xyz)), 0.0));

    var c = albedo * (hemi + kd * vec3(1.0, 0.97, 0.93) + fd * vec3(0.75, 0.82, 1.0))
        + vec3(spec) + rim * vec3(0.85, 0.9, 1.0);
    c = tonemap(c * u.params.z);
    return vec4(c, 1.0);
}

// ------------------------------------------------------------------ arêtes

struct EOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) local: vec3<f32>,
};

@vertex
fn vs_edge(v: VIn) -> EOut {
    var w = (u.model * vec4(v.pos, 1.0)).xyz;
    // Décale légèrement vers la caméra pour passer devant les faces
    var toward = -u.cam_fwd.xyz * u.cam_fwd.w * 0.003;
    if u.cam_pos.w < 0.5 {
        toward = (u.cam_pos.xyz - w) * 0.0015;
    }
    var o: EOut;
    o.clip = u.view_proj * vec4(w + toward, 1.0);
    o.local = v.pos;
    return o;
}

@fragment
fn fs_edge(in: EOut) -> @location(0) vec4<f32> {
    if cut_away(in.local) {
        discard;
    }
    return u.edge_color;
}

// ------------------------------------------------------------------ sol

struct GOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
};

@vertex
fn vs_grid(@builtin(vertex_index) i: u32) -> GOut {
    var corners = array<vec2<f32>, 6>(
        vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(1.0, 1.0),
        vec2(-1.0, -1.0), vec2(1.0, 1.0), vec2(-1.0, 1.0),
    );
    let c = corners[i];
    let w = vec3(u.grid.x + c.x * u.grid2.x, u.grid.y, u.grid.z + c.y * u.grid2.x);
    var o: GOut;
    o.clip = u.view_proj * vec4(w, 1.0);
    o.world = w;
    return o;
}

fn lines(c: vec2<f32>) -> f32 {
    let d = fwidth(c);
    let g = abs(fract(c - 0.5) - 0.5) / max(d, vec2(1e-6));
    return 1.0 - min(min(g.x, g.y), 1.0);
}

@fragment
fn fs_grid(in: GOut) -> @location(0) vec4<f32> {
    let p = in.world.xz;
    let cell = u.grid.w;
    let minor = lines(p / cell) * 0.35;
    let major = lines(p / (cell * 10.0)) * 0.8;
    let dist = length(p - u.grid.xz);
    let fade = 1.0 - smoothstep(u.grid2.x * 0.25, u.grid2.x, dist);
    var below = 1.0;
    if u.cam_pos.w < 0.5 && u.cam_pos.y < u.grid.y {
        below = 0.25;
    }
    let line_a = max(minor, major) * fade * u.grid2.y * below;

    // Ombre de contact douce sous le modèle
    let half = u.grid2.zw;
    let r = max(max(half.x, half.y), 1e-6);
    let q = abs(p - u.grid.xz) - half;
    let sd = length(max(q, vec2(0.0))) + min(max(q.x, q.y), 0.0);
    let shadow = (1.0 - smoothstep(-r * 0.35, r * 0.45, sd)) * 0.38 * below;

    let a = line_a + shadow * (1.0 - line_a);
    if a < 0.002 {
        discard;
    }
    let rgb = u.grid_color.rgb * line_a / a;
    return vec4(rgb, a);
}

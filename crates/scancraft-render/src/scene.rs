//! The 3D viewport renderer: point clouds, meshes and the ground grid drawn with wgpu inside
//! egui's render pass (an `egui_wgpu` paint callback).
//!
//! Geometry lives on the GPU between frames. Each layer carries a `generation`: a new generation
//! uploads the layer again; the same generation with more points uploads only the new ones,
//! so a growing live scan costs one small write per frame.

use std::sync::Arc;

use bytemuck::{Pod, Zeroable};
use egui_wgpu::wgpu;
use glam::{Mat4, Vec3};
use scancraft_core::{Mesh, PointCloud};

use crate::camera::Camera;

/// One point on the GPU: position, packed normal, colour (gamma space). 20 bytes. The normal's
/// fourth byte is the removal mark ([`GpuPoint::REMOVED`]): a Clean tool's preview sets it on
/// the points it would delete, and the shader tints those with [`SceneFrame::removal_colour`].
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct GpuPoint {
    pub position: [f32; 3],
    pub normal: [i8; 4],
    pub color: [u8; 4],
}

impl GpuPoint {
    pub fn from_point(p: &scancraft_core::Point3D) -> Self {
        let n = |v: f32| (v.clamp(-1.0, 1.0) * 127.0).round() as i8;
        GpuPoint { position: p.position, normal: [n(p.normal[0]), n(p.normal[1]), n(p.normal[2]), 0], color: [p.color.r, p.color.g, p.color.b, 255] }
    }

    /// The value of `normal[3]` that marks a point a Clean preview would delete.
    pub const REMOVED: i8 = 127;

    /// The point marked as deleted (`true`) or kept by a Clean preview.
    pub fn marked(mut self, removed: bool) -> Self {
        self.normal[3] = if removed { Self::REMOVED } else { 0 };
        self
    }

    /// Marked as deleted by a Clean preview.
    pub fn is_marked(&self) -> bool {
        self.normal[3] == Self::REMOVED
    }
}

/// Convert a whole cloud.
pub fn gpu_points(cloud: &PointCloud) -> Vec<GpuPoint> {
    cloud.points.iter().map(GpuPoint::from_point).collect()
}

/// One mesh vertex on the GPU. 28 bytes.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct GpuVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [u8; 4],
}

/// One grid line end.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
struct GridVertex {
    position: [f32; 3],
    color: [u8; 4],
}

/// A mesh ready for upload: vertices, triangle indices and unique edge indices.
#[derive(Debug, Clone, Default)]
pub struct GpuMesh {
    pub vertices: Vec<GpuVertex>,
    pub indices: Vec<u32>,
    pub edges: Vec<u32>,
}

impl GpuMesh {
    pub fn from_mesh(mesh: &Mesh) -> Self {
        let vertices = mesh
            .vertices
            .iter()
            .map(|v| GpuVertex { position: v.position, normal: v.normal, color: [v.color.r, v.color.g, v.color.b, 255] })
            .collect();
        let mut indices = Vec::with_capacity(mesh.triangles.len() * 3);
        let mut edges = std::collections::HashSet::with_capacity(mesh.triangles.len() * 2);
        let n = mesh.vertices.len() as u32;
        for tri in &mesh.triangles {
            let [a, b, c] = tri.indices;
            if a >= n || b >= n || c >= n {
                continue;
            }
            indices.extend_from_slice(&[a, b, c]);
            for (x, y) in [(a, b), (b, c), (c, a)] {
                edges.insert((x.min(y), x.max(y)));
            }
        }
        let mut edge_list: Vec<(u32, u32)> = edges.into_iter().collect();
        edge_list.sort_unstable();
        let edges = edge_list.into_iter().flat_map(|(a, b)| [a, b]).collect();
        GpuMesh { vertices, indices, edges }
    }
}

/// How points are coloured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum PointShading {
    /// The colour each point carries.
    Vertex = 0,
    /// The body colour under a headlight.
    #[default]
    Lit = 1,
    /// A ramp over height.
    Height = 2,
    /// Normal directions as colours.
    Normals = 3,
}

/// How meshes are coloured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum MeshShading {
    #[default]
    Lit = 0,
    Height = 1,
    Vertex = 2,
}

/// Points to draw this frame.
#[derive(Clone)]
pub struct PointLayer {
    pub generation: u64,
    pub points: Arc<Vec<GpuPoint>>,
    /// Draw over the model in the points' own colour, larger (a selection highlight).
    pub overlay: bool,
}

/// A mesh to draw this frame.
#[derive(Clone)]
pub struct MeshLayer {
    pub generation: u64,
    pub mesh: Arc<GpuMesh>,
    pub faces: bool,
    pub edges: bool,
}

/// The ground grid: square, centred, at height `z`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridSpec {
    pub center: [f32; 2],
    pub z: f32,
    pub half_extent: f32,
    pub spacing: f32,
    pub major_every: u32,
    pub minor: [u8; 4],
    pub major: [u8; 4],
    pub axis_x: [u8; 4],
    pub axis_y: [u8; 4],
}

impl GridSpec {
    /// A grid under a bounding box (or round the origin with no geometry) in tidy steps.
    pub fn around(bbox: Option<&scancraft_core::BoundingBox>, minor: [u8; 4], major: [u8; 4], axis_x: [u8; 4], axis_y: [u8; 4]) -> Self {
        let (center, z, radius) = match bbox.filter(|b| !b.is_empty()) {
            Some(b) => {
                let c = b.center();
                (Vec3::new(c.x, c.y, b.min.z), b.min.z, (b.max - b.min).truncate().length().max(40.0))
            }
            None => (Vec3::new(0.0, 250.0, 0.0), 0.0, 250.0),
        };
        let spacing = nice_step(radius / 12.0);
        let half_extent = (radius * 2.0 / spacing).ceil() * spacing;
        let center = [(center.x / spacing).round() * spacing, (center.y / spacing).round() * spacing];
        GridSpec { center, z, half_extent, spacing, major_every: 10, minor, major, axis_x, axis_y }
    }

    fn lines(&self) -> Vec<GridVertex> {
        let mut out = Vec::new();
        let n = (self.half_extent / self.spacing).round() as i32;
        let [cx, cy] = self.center;
        let fade = |i: i32, c: [u8; 4]| {
            let f = 1.0 - (i.unsigned_abs() as f32 / n.max(1) as f32).powf(2.0);
            [c[0], c[1], c[2], (c[3] as f32 * f.max(0.0)) as u8]
        };
        for i in -n..=n {
            let x = cx + i as f32 * self.spacing;
            let y = cy + i as f32 * self.spacing;
            let gi_x = (x / self.spacing).round() as i64;
            let gi_y = (y / self.spacing).round() as i64;
            let col_x = if x.abs() < self.spacing * 0.01 { self.axis_y } else if gi_x % self.major_every as i64 == 0 { self.major } else { self.minor };
            let col_y = if y.abs() < self.spacing * 0.01 { self.axis_x } else if gi_y % self.major_every as i64 == 0 { self.major } else { self.minor };
            // Line of constant x, running along y.
            for (j0, j1) in [(-n, 0), (0, n)] {
                out.push(GridVertex { position: [x, cy + j0 as f32 * self.spacing, self.z], color: fade(i.abs().max(j0.abs()), col_x) });
                out.push(GridVertex { position: [x, cy + j1 as f32 * self.spacing, self.z], color: fade(i.abs().max(j1.abs()), col_x) });
                out.push(GridVertex { position: [cx + j0 as f32 * self.spacing, y, self.z], color: fade(i.abs().max(j0.abs()), col_y) });
                out.push(GridVertex { position: [cx + j1 as f32 * self.spacing, y, self.z], color: fade(i.abs().max(j1.abs()), col_y) });
            }
        }
        out
    }
}

/// The smallest of 1, 2, 5 × 10ⁿ at or above `v`.
pub fn nice_step(v: f32) -> f32 {
    let v = v.max(1e-3);
    let p = 10f32.powf(v.log10().floor());
    for m in [1.0, 2.0, 5.0, 10.0] {
        if m * p >= v {
            return m * p;
        }
    }
    10.0 * p
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct Uniforms {
    view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    viewport: [f32; 4],
    ramp: [f32; 4],
    body: [f32; 4],
    edge: [f32; 4],
    /// Plane Cut: (n, d), n towards the kept side.
    cut: [f32; 4],
    /// (margin, near band, cut enabled, removal marks shown).
    cut_style: [f32; 4],
    /// Colour of deleted points, and of kept points within the near band (gamma space).
    cut_colour: [f32; 4],
    cut_near: [f32; 4],
}

/// Plane Cut in the view: the points it deletes (n . p + d < margin, n towards the kept side)
/// tinted with `delete_colour`, those just above the margin (within `near_band`) with
/// `near_colour`, and the plane drawn as a translucent quad with an outline over the points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutView {
    pub normal: [f32; 3],
    pub d: f32,
    pub margin: f32,
    pub near_band: f32,
    pub delete_colour: [f32; 3],
    pub near_colour: [f32; 3],
    /// The plane's corners, in order round the quad.
    pub quad: [[f32; 3]; 4],
    /// Fill and outline colours (gamma space, straight alpha).
    pub fill: [u8; 4],
    pub outline: [u8; 4],
}

impl CutView {
    /// Two triangles for the fill, four lines for the outline.
    fn vertices(&self) -> (Vec<GridVertex>, Vec<GridVertex>) {
        let v = |i: usize, color: [u8; 4]| GridVertex { position: self.quad[i], color };
        let fill = [0, 1, 2, 0, 2, 3].iter().map(|&i| v(i, self.fill)).collect();
        let outline = (0..4).flat_map(|i| [v(i, self.outline), v((i + 1) % 4, self.outline)]).collect();
        (fill, outline)
    }
}

/// Everything one frame of the viewport needs. Built by the app and handed to egui as a paint
/// callback.
#[derive(Clone)]
pub struct SceneFrame {
    pub view_proj: Mat4,
    pub eye: Vec3,
    pub viewport_px: [f32; 2],
    pub point_size_px: f32,
    pub point_shading: PointShading,
    pub mesh_shading: MeshShading,
    pub height_range: [f32; 2],
    pub body: [f32; 3],
    pub edge: [f32; 4],
    pub points: Vec<PointLayer>,
    pub mesh: Option<MeshLayer>,
    pub grid: Option<GridSpec>,
    /// Plane Cut's plane and tint.
    pub cut: Option<CutView>,
    /// Points marked [`GpuPoint::REMOVED`] are tinted with this colour (gamma space); `None`
    /// draws them like the others.
    pub removal_colour: Option<[f32; 3]>,
    /// How far (mm) a marked point is pulled towards the eye for the second, marks-only pass, so
    /// a point that lies up to this far behind the visible surface still shows as a red dot on
    /// top of it (see [`REMOVAL_SEE_THROUGH_MM`]). `0` (the default) switches the pass off: marks
    /// are only a tint in the normal points pass, with normal depth testing. Use it only for
    /// previews whose marks lie behind a surface (Remove Strays): a thin part would otherwise be
    /// painted over by the table under it.
    pub removal_see_through_mm: f32,
}

/// The see-through lift for Remove Strays, which marks points 0.4-1.6 mm behind the surface.
pub const REMOVAL_SEE_THROUGH_MM: f32 = 2.0;

impl SceneFrame {
    pub fn new(camera: &Camera, viewport_px: [f32; 2]) -> Self {
        SceneFrame {
            view_proj: camera.view_projection(),
            eye: camera.eye,
            viewport_px,
            point_size_px: 2.0,
            point_shading: PointShading::Lit,
            mesh_shading: MeshShading::Lit,
            height_range: [0.0, 100.0],
            body: [152.0 / 255.0, 156.0 / 255.0, 162.0 / 255.0],
            edge: [16.0 / 255.0, 16.0 / 255.0, 18.0 / 255.0, 1.0],
            points: Vec::new(),
            mesh: None,
            grid: None,
            cut: None,
            removal_colour: None,
            removal_see_through_mm: 0.0,
        }
    }

    /// The egui shape that draws this frame into `rect`.
    pub fn into_shape(self, rect: egui::Rect) -> egui::Shape {
        egui::Shape::Callback(egui_wgpu::Callback::new_paint_callback(rect, self))
    }
}

/// The most points one GPU buffer holds (80 MB). A layer is drawn from as many buffers as it needs:
/// in one buffer, growing in powers of two, a pass of 5.6 million points went over wgpu's limit for
/// a buffer (256 MB by default), which ended the app.
const CHUNK_POINTS: usize = 1 << 22;

/// The points one buffer holds on this graphics card: [`CHUNK_POINTS`], or fewer when the card's
/// buffer limit is smaller, so a cloud is drawn in parts there too instead of not at all.
fn chunk_points_for(max_buffer_bytes: u64) -> usize {
    (max_buffer_bytes / std::mem::size_of::<GpuPoint>() as u64).clamp(1, CHUNK_POINTS as u64) as usize
}

/// How many points a buffer for `count` points (at most `chunk_points`) is made for: room to
/// grow, since a live layer gets longer with every frame.
fn chunk_capacity(count: usize, chunk_points: usize) -> usize {
    (count.max(4096) * 3 / 2).next_power_of_two().min(chunk_points)
}

/// The points `lo..hi` of a layer of `len` points that its buffer `chunk` holds.
fn chunk_range(chunk: usize, len: usize, chunk_points: usize) -> std::ops::Range<usize> {
    let lo = chunk * chunk_points;
    lo.min(len)..(lo + chunk_points).min(len)
}

struct PointSlot {
    generation: u64,
    len: usize,
    /// The points one buffer of this slot holds (the card's limit, see [`chunk_points_for`]).
    chunk_points: usize,
    /// The layer's points in order, [`CHUNK_POINTS`] in each but the last, and what each was made for.
    chunks: Vec<(wgpu::Buffer, usize)>,
    /// Some point of the layer carries a removal mark (the marks pass skips the others).
    has_marks: bool,
}

/// Whether any point of `points` carries a removal mark. A layer without marks skips the marks
/// pass entirely (that extra vertex pass, which used to run for every shown layer, is what the
/// per-layer flag saves).
fn any_marked(points: &[GpuPoint]) -> bool {
    points.iter().any(GpuPoint::is_marked)
}

impl PointSlot {
    fn new() -> Self {
        PointSlot { generation: u64::MAX, len: 0, chunk_points: CHUNK_POINTS, chunks: Vec::new(), has_marks: false }
    }

    fn sync(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, layer: &PointLayer, chunk_points: usize) {
        let size = std::mem::size_of::<GpuPoint>();
        let n = layer.points.len();
        if self.chunk_points != chunk_points {
            // The card's limit changed (another device): nothing on the GPU is usable.
            self.chunks.clear();
            self.len = 0;
            self.generation = u64::MAX;
            self.chunk_points = chunk_points;
        }
        // The same layer grown longer: what is on the GPU stays, only the rest is sent.
        let kept = if layer.generation == self.generation && n >= self.len { self.len } else { 0 };
        self.has_marks = (kept > 0 && self.has_marks) || any_marked(&layer.points[kept..]);
        let chunks = n.div_ceil(chunk_points);
        self.chunks.truncate(chunks);
        for c in 0..chunks {
            let range = chunk_range(c, n, chunk_points);
            let wanted = chunk_capacity(range.len(), chunk_points);
            let have = self.chunks.get(c).map(|(_, capacity)| *capacity);
            let mut from = range.start.max(kept).min(range.end);
            if have.is_none_or(|have| have < range.len() || (kept == 0 && wanted < have / 4)) {
                let buffer = device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("scancraft_points"),
                    size: (wanted * size) as u64,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                match self.chunks.get_mut(c) {
                    Some(chunk) => *chunk = (buffer, wanted),
                    None => self.chunks.push((buffer, wanted)),
                }
                from = range.start;
            }
            if from < range.end {
                queue.write_buffer(&self.chunks[c].0, ((from - range.start) * size) as u64, bytemuck::cast_slice(&layer.points[from..range.end]));
            }
        }
        self.generation = layer.generation;
        self.len = n;
    }

    /// Draws all points of the layer with the pipeline that is set.
    fn draw(&self, render_pass: &mut wgpu::RenderPass<'static>) {
        for (c, (buffer, _)) in self.chunks.iter().enumerate() {
            let count = chunk_range(c, self.len, self.chunk_points).len();
            render_pass.set_vertex_buffer(0, buffer.slice(..(count * std::mem::size_of::<GpuPoint>()) as u64));
            render_pass.draw(0..6, 0..count as u32);
        }
    }
}

/// `bytes` as a buffer, or none (with a line in the log and a notice for the app) if there is
/// nothing or the graphics card takes no buffer of that size: what is not drawn is told, not
/// only logged.
fn mesh_buffer(device: &wgpu::Device, label: &str, bytes: &[u8], usage: wgpu::BufferUsages) -> Option<wgpu::Buffer> {
    use wgpu::util::DeviceExt;
    let most = device.limits().max_buffer_size;
    if bytes.len() as u64 > most {
        log::error!("{label}: {} bytes, but this graphics card takes {most} in a buffer: not drawn", bytes.len());
        note_draw_notice(format!("Part of the mesh is not shown: this graphics card takes no buffer of {} bytes (its limit is {most}). Details are in the log.", bytes.len()));
        return None;
    }
    (!bytes.is_empty()).then(|| device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: bytes, usage }))
}

/// Set by a graphics error nobody handled: the renderer then stops drawing what it was drawing.
static DRAWING_FAILED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// The first such error since the app last asked ([`take_graphics_error`]).
static GRAPHICS_ERROR: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);

/// wgpu ends the program on an error nobody handles. Nothing drawn is worth an unsaved scan: the
/// error is logged, the scene that caused it is left out, and the app goes on.
fn note_graphics_error(message: String) {
    DRAWING_FAILED.store(true, std::sync::atomic::Ordering::SeqCst);
    let mut first = GRAPHICS_ERROR.lock().unwrap_or_else(|e| e.into_inner());
    if first.is_none() {
        log::error!("graphics: {message}");
        *first = Some(message);
    }
}

/// A graphics error since the last call, for the app to tell the user.
pub fn take_graphics_error() -> Option<String> {
    GRAPHICS_ERROR.lock().unwrap_or_else(|e| e.into_inner()).take()
}

/// The first thing not drawn since the app last asked ([`take_draw_notice`]): a buffer over the
/// card's limit is not only logged, the window says so too.
static DRAW_NOTICE: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);

/// Something could not be drawn; the app tells the user in the window.
fn note_draw_notice(message: String) {
    let mut first = DRAW_NOTICE.lock().unwrap_or_else(|e| e.into_inner());
    if first.is_none() {
        log::warn!("graphics: {message}");
        *first = Some(message);
    }
}

/// A not-drawn notice since the last call, for the app to show in the window.
pub fn take_draw_notice() -> Option<String> {
    DRAW_NOTICE.lock().unwrap_or_else(|e| e.into_inner()).take()
}

/// One part of a mesh drawn in parts: the mesh's vertices it gathered (in the order its own
/// vertex buffer holds them) and the range of the index list it draws.
struct PartPlan {
    vertices: Vec<u32>,
    range: std::ops::Range<usize>,
}

/// How a mesh is drawn on a card whose buffers are smaller than the mesh: in one go when they
/// fit, else in parts, so the view does not stay empty.
enum MeshPlan {
    /// Every buffer fits: one vertex buffer, one index buffer per list, as before.
    Whole,
    /// The vertices fit; the index lists are drawn in these ranges (whole primitives each).
    Split {
        faces: Vec<std::ops::Range<usize>>,
        edges: Vec<std::ops::Range<usize>>,
        dropped_faces: usize,
        dropped_edges: usize,
    },
    /// The vertices do not fit either: the primitives are gathered into parts, each with its own
    /// vertex and index buffers.
    Parts { faces: Vec<PartPlan>, edges: Vec<PartPlan>, dropped_faces: usize, dropped_edges: usize },
}

/// The ranges `len` indices are drawn in, each at most `max_indices` long and aligned to whole
/// primitives of `primitive` indices. Primitives that fit in no range are counted as dropped.
fn split_ranges(len: usize, primitive: usize, max_indices: usize) -> (Vec<std::ops::Range<usize>>, usize) {
    let step = max_indices / primitive * primitive;
    if step == 0 {
        return (Vec::new(), len / primitive);
    }
    let ranges = (0..len.div_ceil(step)).map(|c| {
        let lo = c * step;
        lo..(lo + step).min(len)
    }).collect();
    (ranges, 0)
}

/// The primitives of `indices` (each `primitive` indices) gathered into parts whose own buffers
/// stay under the card's limit: at most `max_vertices` vertices and `max_indices` indices each.
/// Primitives that fit in no part, not even an empty one, are counted as dropped.
fn gather_parts(n_vertices: usize, indices: &[u32], primitive: usize, max_vertices: usize, max_indices: usize) -> (Vec<PartPlan>, usize) {
    let mut parts = Vec::new();
    let mut dropped = 0;
    let mut map = vec![u32::MAX; n_vertices];
    let mut vertices: Vec<u32> = Vec::new();
    let mut start = 0;
    let mut i = 0;
    while i + primitive <= indices.len() {
        let prim = &indices[i..i + primitive];
        let valid = prim.iter().all(|&v| (v as usize) < n_vertices);
        let new = |map: &[u32]| if valid { prim.iter().filter(|&&v| map[v as usize] == u32::MAX).count() } else { 0 };
        if !valid || vertices.len() + new(&map) > max_vertices || (i - start) + primitive > max_indices {
            if !vertices.is_empty() {
                // Close the current part and try this primitive in a fresh one.
                for &v in &vertices {
                    map[v as usize] = u32::MAX;
                }
                parts.push(PartPlan { vertices: std::mem::take(&mut vertices), range: start..i });
            }
            start = i;
            if !valid || new(&map) > max_vertices || primitive > max_indices {
                // It fits in no part, not even an empty one: not drawn, and counted.
                dropped += 1;
                i += primitive;
                start = i;
                continue;
            }
        }
        for &v in prim {
            if map[v as usize] == u32::MAX {
                map[v as usize] = vertices.len() as u32;
                vertices.push(v);
            }
        }
        i += primitive;
    }
    if !vertices.is_empty() {
        parts.push(PartPlan { vertices, range: start..i });
    }
    (parts, dropped)
}

/// How the mesh is drawn on this card. Pure planning, so it is tested without a graphics card.
fn plan_mesh(n_vertices: usize, indices: &[u32], edges: &[u32], max_bytes: u64) -> MeshPlan {
    let vertex_bytes = n_vertices as u64 * std::mem::size_of::<GpuVertex>() as u64;
    let max_vertices = (max_bytes / std::mem::size_of::<GpuVertex>() as u64) as usize;
    let max_indices = (max_bytes / std::mem::size_of::<u32>() as u64) as usize;
    let list_fits = |list: &[u32]| list.len() as u64 * std::mem::size_of::<u32>() as u64 <= max_bytes;
    if vertex_bytes <= max_bytes && list_fits(indices) && list_fits(edges) {
        return MeshPlan::Whole;
    }
    if vertex_bytes <= max_bytes {
        let (faces, dropped_faces) = split_ranges(indices.len(), 3, max_indices);
        let (edges, dropped_edges) = split_ranges(edges.len(), 2, max_indices);
        return MeshPlan::Split { faces, edges, dropped_faces, dropped_edges };
    }
    let (faces, dropped_faces) = gather_parts(n_vertices, indices, 3, max_vertices, max_indices);
    let (edges, dropped_edges) = gather_parts(n_vertices, edges, 2, max_vertices, max_indices);
    MeshPlan::Parts { faces, edges, dropped_faces, dropped_edges }
}

/// The layers and mesh of a frame, to tell whether it still shows what failed.
fn shown(frame: &SceneFrame) -> Vec<u64> {
    frame.points.iter().map(|l| l.generation).chain(frame.mesh.iter().map(|m| m.generation)).collect()
}

/// One draw of (a part of) the mesh: a vertex buffer, an index buffer and how many indices.
struct MeshDraw {
    vertices: wgpu::Buffer,
    indices: wgpu::Buffer,
    count: u32,
}

/// GPU state kept in egui-wgpu's callback resources.
pub struct SceneRenderer {
    uniform_buffer: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    points_pipeline: wgpu::RenderPipeline,
    overlay_pipeline: wgpu::RenderPipeline,
    /// The removal marks again, on top of the surface (see `vs_points_marked`).
    marked_pipeline: wgpu::RenderPipeline,
    mesh_pipeline: wgpu::RenderPipeline,
    edges_pipeline: wgpu::RenderPipeline,
    grid_pipeline: wgpu::RenderPipeline,
    /// Plane Cut's translucent quad (the grid shaders on triangles).
    plane_pipeline: wgpu::RenderPipeline,
    point_slots: Vec<PointSlot>,
    /// This card's buffer limit and the points one buffer holds on it.
    max_buffer_bytes: u64,
    chunk_points: usize,
    mesh_generation: u64,
    /// The mesh's draws, each with its own vertex and index buffer (one each when it fits).
    mesh_face_draws: Vec<MeshDraw>,
    mesh_edge_draws: Vec<MeshDraw>,
    grid_spec: Option<GridSpec>,
    grid: Option<(wgpu::Buffer, u32)>,
    /// This frame's cut plane: fill triangles and outline lines.
    cut: Option<((wgpu::Buffer, u32), (wgpu::Buffer, u32))>,
    // What to draw this frame (set in prepare).
    draw_points: Vec<(usize, bool)>,
    draw_faces: bool,
    draw_edges: bool,
    draw_grid: bool,
    /// Draw the marks-only pass (a removal colour is set).
    draw_marks: bool,
    /// What was shown when drawing failed ([`shown`]): left out until something else is shown.
    refused: Option<Vec<u64>>,
}

impl SceneRenderer {
    pub fn new(device: &wgpu::Device, target_format: wgpu::TextureFormat, depth_format: Option<wgpu::TextureFormat>, msaa_samples: u32) -> Self {
        let max_buffer_bytes = device.limits().max_buffer_size;
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scancraft_scene"),
            source: wgpu::ShaderSource::Wgsl(std::borrow::Cow::Borrowed(include_str!("scene.wgsl"))),
        });
        let uniform_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("scancraft_scene_uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("scancraft_scene_layout"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                count: None,
            }],
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("scancraft_scene_bind_group"),
            layout: &layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniform_buffer.as_entire_binding() }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scancraft_scene_pipeline_layout"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let depth = |write: bool| {
            depth_format.map(|format| wgpu::DepthStencilState {
                format,
                depth_write_enabled: Some(write),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            })
        };
        let premultiplied = wgpu::BlendState {
            color: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha, operation: wgpu::BlendOperation::Add },
            alpha: wgpu::BlendComponent { src_factor: wgpu::BlendFactor::One, dst_factor: wgpu::BlendFactor::OneMinusSrcAlpha, operation: wgpu::BlendOperation::Add },
        };
        let make = |label: &str,
                    vs: &str,
                    fs: &str,
                    buffers: &[Option<wgpu::VertexBufferLayout>],
                    topology: wgpu::PrimitiveTopology,
                    write: bool,
                    blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&pipeline_layout),
                vertex: wgpu::VertexState { module: &module, entry_point: Some(vs), buffers, compilation_options: Default::default() },
                primitive: wgpu::PrimitiveState { topology, ..Default::default() },
                depth_stencil: depth(write),
                multisample: wgpu::MultisampleState { count: msaa_samples.max(1), mask: !0, alpha_to_coverage_enabled: false },
                fragment: Some(wgpu::FragmentState {
                    module: &module,
                    entry_point: Some(fs),
                    targets: &[Some(wgpu::ColorTargetState { format: target_format, blend, write_mask: wgpu::ColorWrites::ALL })],
                    compilation_options: Default::default(),
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let point_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Snorm8x4, 2 => Unorm8x4];
        let mesh_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Unorm8x4];
        let grid_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Unorm8x4];
        let point_layout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<GpuPoint>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &point_attrs,
        };
        let mesh_layout = wgpu::VertexBufferLayout { array_stride: std::mem::size_of::<GpuVertex>() as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &mesh_attrs };
        let grid_layout = wgpu::VertexBufferLayout { array_stride: std::mem::size_of::<GridVertex>() as u64, step_mode: wgpu::VertexStepMode::Vertex, attributes: &grid_attrs };
        let points_pipeline = make("scancraft_points", "vs_points", "fs_points", &[Some(point_layout.clone())], wgpu::PrimitiveTopology::TriangleList, true, None);
        let marked_pipeline = make("scancraft_points_marked", "vs_points_marked", "fs_points", &[Some(point_layout.clone())], wgpu::PrimitiveTopology::TriangleList, false, None);
        let overlay_pipeline = make("scancraft_points_overlay", "vs_points_overlay", "fs_points", &[Some(point_layout)], wgpu::PrimitiveTopology::TriangleList, true, None);
        let mesh_pipeline = make("scancraft_mesh", "vs_mesh", "fs_mesh", &[Some(mesh_layout.clone())], wgpu::PrimitiveTopology::TriangleList, true, None);
        let edges_pipeline = make("scancraft_edges", "vs_edges", "fs_edges", &[Some(mesh_layout)], wgpu::PrimitiveTopology::LineList, false, Some(premultiplied));
        let grid_pipeline = make("scancraft_grid", "vs_grid", "fs_grid", &[Some(grid_layout.clone())], wgpu::PrimitiveTopology::LineList, false, Some(premultiplied));
        let plane_pipeline = make("scancraft_cut_plane", "vs_grid", "fs_grid", &[Some(grid_layout)], wgpu::PrimitiveTopology::TriangleList, false, Some(premultiplied));
        SceneRenderer {
            uniform_buffer,
            bind_group,
            points_pipeline,
            overlay_pipeline,
            marked_pipeline,
            mesh_pipeline,
            edges_pipeline,
            grid_pipeline,
            plane_pipeline,
            point_slots: Vec::new(),
            max_buffer_bytes,
            chunk_points: chunk_points_for(max_buffer_bytes),
            mesh_generation: u64::MAX,
            mesh_face_draws: Vec::new(),
            mesh_edge_draws: Vec::new(),
            grid_spec: None,
            grid: None,
            cut: None,
            draw_points: Vec::new(),
            draw_faces: false,
            draw_edges: false,
            draw_grid: false,
            draw_marks: false,
            refused: None,
        }
    }

    fn prepare_frame(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, frame: &SceneFrame) {
        let uniforms = frame_uniforms(frame);
        queue.write_buffer(&self.uniform_buffer, 0, bytemuck::bytes_of(&uniforms));

        if DRAWING_FAILED.swap(false, std::sync::atomic::Ordering::SeqCst) {
            self.refused = Some(shown(frame));
            self.point_slots.clear();
            self.mesh_face_draws.clear();
            self.mesh_edge_draws.clear();
            self.mesh_generation = u64::MAX;
        }
        if self.refused.as_ref().is_some_and(|r| *r != shown(frame)) {
            self.refused = None;
        }
        let refused = self.refused.is_some();
        while self.point_slots.len() < frame.points.len() {
            self.point_slots.push(PointSlot::new());
        }
        self.draw_points.clear();
        self.draw_marks = marks_pass_wanted(frame);
        let chunk_points = self.chunk_points;
        for (i, layer) in frame.points.iter().enumerate().filter(|_| !refused) {
            self.point_slots[i].sync(device, queue, layer, chunk_points);
            if self.point_slots[i].len > 0 {
                self.draw_points.push((i, layer.overlay));
            }
        }

        self.draw_faces = false;
        self.draw_edges = false;
        if let Some(layer) = frame.mesh.as_ref().filter(|_| !refused) {
            if layer.generation != self.mesh_generation {
                let m = &layer.mesh;
                self.mesh_face_draws.clear();
                self.mesh_edge_draws.clear();
                let mut dropped = (0usize, 0usize);
                match plan_mesh(m.vertices.len(), &m.indices, &m.edges, self.max_buffer_bytes) {
                    MeshPlan::Whole => {
                        if let Some(vertices) = mesh_buffer(device, "scancraft_mesh_vertices", bytemuck::cast_slice(&m.vertices), wgpu::BufferUsages::VERTEX) {
                            let index = |label: &str, v: &[u32]| {
                                mesh_buffer(device, label, bytemuck::cast_slice(v), wgpu::BufferUsages::INDEX)
                                    .map(|b| MeshDraw { vertices: vertices.clone(), indices: b, count: v.len() as u32 })
                            };
                            if let Some(d) = index("scancraft_mesh_indices", &m.indices) {
                                self.mesh_face_draws.push(d);
                            }
                            if let Some(d) = index("scancraft_mesh_edges", &m.edges) {
                                self.mesh_edge_draws.push(d);
                            }
                        }
                    }
                    MeshPlan::Split { faces, edges, dropped_faces, dropped_edges } => {
                        dropped = (dropped_faces, dropped_edges);
                        if let Some(vertices) = mesh_buffer(device, "scancraft_mesh_vertices", bytemuck::cast_slice(&m.vertices), wgpu::BufferUsages::VERTEX) {
                            let ranges = |label: &str, list: &[u32], ranges: Vec<std::ops::Range<usize>>| {
                                ranges.into_iter().filter_map(|r| {
                                    mesh_buffer(device, label, bytemuck::cast_slice(&list[r.clone()]), wgpu::BufferUsages::INDEX)
                                        .map(|b| MeshDraw { vertices: vertices.clone(), indices: b, count: (r.end - r.start) as u32 })
                                }).collect::<Vec<_>>()
                            };
                            let want_faces = faces.len();
                            let want_edges = edges.len();
                            self.mesh_face_draws = ranges("scancraft_mesh_indices", &m.indices, faces);
                            self.mesh_edge_draws = ranges("scancraft_mesh_edges", &m.edges, edges);
                            dropped.0 += want_faces - self.mesh_face_draws.len();
                            dropped.1 += want_edges - self.mesh_edge_draws.len();
                        }
                    }
                    MeshPlan::Parts { faces, edges, dropped_faces, dropped_edges } => {
                        dropped = (dropped_faces, dropped_edges);
                        let mut map = vec![u32::MAX; m.vertices.len()];
                        let mut build = |list: &[u32], parts: Vec<PartPlan>, label: &str| {
                            let mut draws = Vec::new();
                            let mut failed = 0;
                            for part in parts {
                                for (new, &old) in part.vertices.iter().enumerate() {
                                    map[old as usize] = new as u32;
                                }
                                let verts: Vec<GpuVertex> = part.vertices.iter().map(|&old| m.vertices[old as usize]).collect();
                                let idx: Vec<u32> = list[part.range.clone()].iter().map(|&v| map[v as usize]).collect();
                                for &old in &part.vertices {
                                    map[old as usize] = u32::MAX;
                                }
                                let vb = mesh_buffer(device, "scancraft_mesh_part_vertices", bytemuck::cast_slice(&verts), wgpu::BufferUsages::VERTEX);
                                let ib = mesh_buffer(device, label, bytemuck::cast_slice(&idx), wgpu::BufferUsages::INDEX);
                                match (vb, ib) {
                                    (Some(v), Some(i)) => draws.push(MeshDraw { vertices: v, indices: i, count: idx.len() as u32 }),
                                    _ => failed += 1,
                                }
                            }
                            (draws, failed)
                        };
                        let (face_draws, failed_faces) = build(&m.indices, faces, "scancraft_mesh_part_indices");
                        let (edge_draws, failed_edges) = build(&m.edges, edges, "scancraft_mesh_part_edges");
                        self.mesh_face_draws = face_draws;
                        self.mesh_edge_draws = edge_draws;
                        dropped.0 += failed_faces;
                        dropped.1 += failed_edges;
                    }
                }
                self.mesh_generation = layer.generation;
                if dropped.0 + dropped.1 > 0 {
                    log::error!("mesh: {} triangles and {} edges not drawn (buffer limit {} bytes)", dropped.0, dropped.1, self.max_buffer_bytes);
                    note_draw_notice(format!(
                        "This graphics card's buffers are too small for the whole mesh: {} triangles and {} edges are not shown. The rest is drawn. Details are in the log.",
                        dropped.0, dropped.1
                    ));
                }
            }
            self.draw_faces = layer.faces && !self.mesh_face_draws.is_empty();
            self.draw_edges = layer.edges && !self.mesh_edge_draws.is_empty();
        }

        self.draw_grid = false;
        if let Some(spec) = frame.grid {
            if self.grid_spec != Some(spec) {
                use wgpu::util::DeviceExt;
                let lines = spec.lines();
                self.grid = (!lines.is_empty()).then(|| {
                    (
                        device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some("scancraft_grid"), contents: bytemuck::cast_slice(&lines), usage: wgpu::BufferUsages::VERTEX }),
                        lines.len() as u32,
                    )
                });
                self.grid_spec = Some(spec);
            }
            self.draw_grid = self.grid.is_some();
        }

        self.cut = frame.cut.map(|c| {
            use wgpu::util::DeviceExt;
            let (fill, outline) = c.vertices();
            let buffer = |label: &str, v: &[GridVertex]| device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: bytemuck::cast_slice(v), usage: wgpu::BufferUsages::VERTEX });
            ((buffer("scancraft_cut_fill", &fill), fill.len() as u32), (buffer("scancraft_cut_outline", &outline), outline.len() as u32))
        });
    }

    fn paint_frame(&self, render_pass: &mut wgpu::RenderPass<'static>) {
        render_pass.set_bind_group(0, &self.bind_group, &[]);
        if self.draw_grid {
            if let Some((buffer, count)) = &self.grid {
                render_pass.set_pipeline(&self.grid_pipeline);
                render_pass.set_vertex_buffer(0, buffer.slice(..));
                render_pass.draw(0..*count, 0..1);
            }
        }
        if self.draw_faces {
            render_pass.set_pipeline(&self.mesh_pipeline);
            for d in &self.mesh_face_draws {
                render_pass.set_vertex_buffer(0, d.vertices.slice(..));
                render_pass.set_index_buffer(d.indices.slice(..), wgpu::IndexFormat::Uint32);
                render_pass.draw_indexed(0..d.count, 0, 0..1);
            }
        }
        if self.draw_edges {
            render_pass.set_pipeline(&self.edges_pipeline);
            for d in &self.mesh_edge_draws {
                render_pass.set_vertex_buffer(0, d.vertices.slice(..));
                render_pass.set_index_buffer(d.indices.slice(..), wgpu::IndexFormat::Uint32);
                render_pass.draw_indexed(0..d.count, 0, 0..1);
            }
        }
        // Overlays last, so they sit on top of the model.
        let order = self.draw_points.iter().filter(|(_, o)| !o).chain(self.draw_points.iter().filter(|(_, o)| *o));
        for &(i, overlay) in order {
            let slot = &self.point_slots[i];
            render_pass.set_pipeline(if overlay { &self.overlay_pipeline } else { &self.points_pipeline });
            slot.draw(render_pass);
        }
        // A Clean preview's marked points again, over the surface they may hide behind (the
        // shader drops the unmarked ones).
        if self.draw_marks {
            render_pass.set_pipeline(&self.marked_pipeline);
            for &(i, _) in self.draw_points.iter().filter(|(_, o)| !o) {
                let slot = &self.point_slots[i];
                if slot.has_marks {
                    slot.draw(render_pass);
                }
            }
        }
        // The cut plane over the points (depth-tested, not written): points below it show
        // through the fill.
        if let Some(((fill, n_fill), (outline, n_outline))) = &self.cut {
            render_pass.set_pipeline(&self.plane_pipeline);
            render_pass.set_vertex_buffer(0, fill.slice(..));
            render_pass.draw(0..*n_fill, 0..1);
            render_pass.set_pipeline(&self.grid_pipeline);
            render_pass.set_vertex_buffer(0, outline.slice(..));
            render_pass.draw(0..*n_outline, 0..1);
        }
    }
}

/// Whether the see-through marks pass runs: marks shown and a lift asked for.
fn marks_pass_wanted(frame: &SceneFrame) -> bool {
    frame.removal_colour.is_some() && frame.removal_see_through_mm > 0.0
}

/// The shader's uniforms for `frame`.
fn frame_uniforms(frame: &SceneFrame) -> Uniforms {
    Uniforms {
        view_proj: frame.view_proj.to_cols_array_2d(),
        eye: [frame.eye.x, frame.eye.y, frame.eye.z, 1.0],
        viewport: [frame.viewport_px[0].max(1.0), frame.viewport_px[1].max(1.0), frame.point_size_px, frame.point_shading as u32 as f32],
        ramp: [frame.height_range[0], frame.height_range[1], frame.mesh_shading as u32 as f32, frame.removal_see_through_mm.max(0.0)],
        body: [frame.body[0], frame.body[1], frame.body[2], 1.0],
        edge: frame.edge,
        cut: frame.cut.map_or([0.0; 4], |c| [c.normal[0], c.normal[1], c.normal[2], c.d]),
        cut_style: {
            let mut s = frame.cut.map_or([0.0; 4], |c| [c.margin, c.near_band, 1.0, 0.0]);
            s[3] = if frame.removal_colour.is_some() { 1.0 } else { 0.0 };
            s
        },
        // Plane Cut's delete colour, else the removal marks' (one tint for both).
        cut_colour: match (frame.cut, frame.removal_colour) {
            (Some(c), _) => [c.delete_colour[0], c.delete_colour[1], c.delete_colour[2], 0.0],
            (None, Some(c)) => [c[0], c[1], c[2], 0.0],
            (None, None) => [0.0; 4],
        },
        cut_near: frame.cut.map_or([0.0; 4], |c| [c.near_colour[0], c.near_colour[1], c.near_colour[2], 0.0]),
    }
}

impl egui_wgpu::CallbackTrait for SceneFrame {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen_descriptor: &egui_wgpu::ScreenDescriptor,
        _egui_encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(renderer) = resources.get_mut::<SceneRenderer>() {
            renderer.prepare_frame(device, queue, self);
        }
        Vec::new()
    }

    fn paint(&self, _info: egui::PaintCallbackInfo, render_pass: &mut wgpu::RenderPass<'static>, resources: &egui_wgpu::CallbackResources) {
        if let Some(renderer) = resources.get::<SceneRenderer>() {
            renderer.paint_frame(render_pass);
        }
    }
}

/// Install the renderer into egui-wgpu's callback resources.
pub fn install(render_state: &egui_wgpu::RenderState, depth_format: Option<wgpu::TextureFormat>, msaa_samples: u32) {
    render_state.device.on_uncaptured_error(std::sync::Arc::new(|e: wgpu::Error| note_graphics_error(e.to_string())));
    let renderer = SceneRenderer::new(&render_state.device, render_state.target_format, depth_format, msaa_samples);
    render_state.renderer.write().callback_resources.insert(renderer);
}

#[cfg(test)]
mod tests {
    use super::*;
    use scancraft_core::{Point3D, Triangle};

    /// Renders frames on the real graphics card with wgpu's default limits; `None` without one.
    struct Gpu {
        device: wgpu::Device,
        queue: wgpu::Queue,
        scene: SceneRenderer,
        target: wgpu::Texture,
        /// One test at a time (dropped last): two devices opened at once crash some drivers, and the
        /// error flags are the program's.
        _turn: std::sync::MutexGuard<'static, ()>,
    }

    static TURN: std::sync::Mutex<()> = std::sync::Mutex::new(());

    const TARGET_PX: u32 = 64;

    impl Gpu {
        fn open() -> Option<Self> {
            let turn = TURN.lock().unwrap_or_else(|e| e.into_inner());
            let (device, queue) = block_on(Box::pin(async {
                let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
                let adapter = instance.request_adapter(&wgpu::RequestAdapterOptions::default()).await.ok()?;
                (adapter.get_info().device_type != wgpu::DeviceType::Cpu).then_some(())?;
                adapter.request_device(&wgpu::DeviceDescriptor::default()).await.ok()
            }))?;
            let format = wgpu::TextureFormat::Rgba8Unorm;
            let scene = SceneRenderer::new(&device, format, None, 1);
            let target = device.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d { width: TARGET_PX, height: TARGET_PX, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            });
            Some(Gpu { device, queue, scene, target, _turn: turn })
        }

        /// Draws `frame` and returns the colour in the middle of the picture.
        fn middle_of(&mut self, frame: &SceneFrame) -> [u8; 4] {
            self.scene.prepare_frame(&self.device, &self.queue, frame);
            let mut encoder = self.device.create_command_encoder(&Default::default());
            let view = self.target.create_view(&Default::default());
            {
                let mut pass = encoder
                    .begin_render_pass(&wgpu::RenderPassDescriptor {
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: &view,
                            depth_slice: None,
                            resolve_target: None,
                            ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                        })],
                        ..Default::default()
                    })
                    .forget_lifetime();
                self.scene.paint_frame(&mut pass);
            }
            let row = TARGET_PX * 4; // 256: what a copy to a buffer needs
            let out = self.device.create_buffer(&wgpu::BufferDescriptor { label: None, size: (row * TARGET_PX) as u64, usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ, mapped_at_creation: false });
            encoder.copy_texture_to_buffer(
                self.target.as_image_copy(),
                wgpu::TexelCopyBufferInfo { buffer: &out, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: None } },
                self.target.size(),
            );
            self.queue.submit([encoder.finish()]);
            out.slice(..).map_async(wgpu::MapMode::Read, |r| r.unwrap());
            self.device.poll(wgpu::PollType::wait_indefinitely()).unwrap();
            let at = (row * TARGET_PX / 2 + row / 2) as usize;
            let bytes = out.slice(..).get_mapped_range().unwrap();
            bytes[at..at + 4].try_into().unwrap()
        }
    }

    fn block_on<T>(mut f: std::pin::Pin<Box<dyn std::future::Future<Output = T>>>) -> T {
        let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
        loop {
            if let std::task::Poll::Ready(v) = f.as_mut().poll(&mut cx) {
                return v;
            }
            std::thread::yield_now();
        }
    }

    /// `n` points far outside the picture, the last one in its middle, red.
    fn far_points_and_one_red(n: usize) -> PointLayer {
        let far = GpuPoint { position: [1.0e6, 0.0, 0.0], normal: [0, 0, 127, 0], color: [0, 255, 0, 255] };
        let mut points = vec![far; n];
        points[n - 1] = GpuPoint { position: [0.0; 3], color: [255, 0, 0, 255], ..far };
        PointLayer { generation: 1, points: Arc::new(points), overlay: false }
    }

    fn red_frame(layer: PointLayer) -> SceneFrame {
        let camera = Camera { eye: Vec3::new(0.0, -100.0, 0.0), target: Vec3::ZERO, ..Camera::default() };
        let mut frame = SceneFrame::new(&camera, [TARGET_PX as f32; 2]);
        frame.point_size_px = 20.0;
        frame.point_shading = PointShading::Vertex;
        frame.points = vec![layer];
        frame
    }

    /// The owner's desk scan (5.75 million points) ended the app: one buffer for all its points went
    /// over wgpu's 256 MB.
    #[test]
    fn a_pass_of_more_points_than_one_buffer_holds_is_drawn_to_its_last_point() {
        let Some(mut gpu) = Gpu::open() else { return eprintln!("skipped: no graphics card") };
        let red = |c: [u8; 4]| c[0] > 100 && c[1] < 100;
        assert!(red(gpu.middle_of(&red_frame(far_points_and_one_red(6_000_000)))));
        assert_eq!(gpu.scene.point_slots[0].chunks.len(), 2);
        // The layer grows (a live pass): only the new points are sent, into a third buffer.
        let grown = far_points_and_one_red(2 * CHUNK_POINTS + 1);
        assert!(red(gpu.middle_of(&red_frame(grown))));
        assert_eq!(gpu.scene.point_slots[0].chunks.len(), 3);
        // Another, small layer: the large buffers go.
        let small = PointLayer { generation: 2, ..far_points_and_one_red(10) };
        assert!(red(gpu.middle_of(&red_frame(small))));
        assert_eq!(gpu.scene.point_slots[0].chunks.iter().map(|(_, c)| *c).collect::<Vec<_>>(), [chunk_capacity(10, CHUNK_POINTS)]);
    }

    #[test]
    fn the_buffers_of_a_layer_hold_every_point_once_and_none_is_over_the_limit() {
        for n in [0, 1, 4096, CHUNK_POINTS - 1, CHUNK_POINTS, CHUNK_POINTS + 1, 5_743_056, 40_000_000] {
            let ranges: Vec<_> = (0..n.div_ceil(CHUNK_POINTS)).map(|c| chunk_range(c, n, CHUNK_POINTS)).collect();
            assert_eq!(ranges.first().map_or(0, |r| r.start), 0);
            assert!(ranges.windows(2).all(|w| w[0].end == w[1].start), "{n}");
            assert_eq!(ranges.last().map_or(0, |r| r.end), n);
            for r in ranges {
                let capacity = chunk_capacity(r.len(), CHUNK_POINTS);
                assert!(capacity >= r.len() && capacity * std::mem::size_of::<GpuPoint>() <= 256 << 20, "{n}: {capacity}");
            }
        }
    }

    /// A card with a smaller buffer limit draws a cloud in more, smaller parts, and every point
    /// is still drawn exactly once.
    #[test]
    fn point_chunks_follow_the_cards_buffer_limit() {
        assert_eq!(chunk_points_for(256 << 20), CHUNK_POINTS, "the default card: as before");
        let chunk_points = chunk_points_for(1 << 20);
        assert!(chunk_points < CHUNK_POINTS && chunk_points > 0);
        for n in [0, 1, 4096, chunk_points - 1, chunk_points, chunk_points + 1, 1_000_000] {
            let ranges: Vec<_> = (0..n.div_ceil(chunk_points)).map(|c| chunk_range(c, n, chunk_points)).collect();
            assert_eq!(ranges.first().map_or(0, |r| r.start), 0);
            assert!(ranges.windows(2).all(|w| w[0].end == w[1].start), "{n}");
            assert_eq!(ranges.last().map_or(0, |r| r.end), n);
            for r in ranges {
                let capacity = chunk_capacity(r.len(), chunk_points);
                assert!(capacity >= r.len() && capacity <= chunk_points, "{n}: {capacity}");
                assert!(capacity * std::mem::size_of::<GpuPoint>() <= 1 << 20, "{n}: over the card's limit");
            }
        }
    }

    #[test]
    fn a_mesh_that_fits_is_planned_whole() {
        let indices = [0, 1, 2, 2, 1, 3];
        let edges = [0, 1, 1, 2];
        assert!(matches!(plan_mesh(4, &indices, &edges, 256 << 20), MeshPlan::Whole));
        // Exactly at the limit still fits (each buffer on its own).
        assert!(matches!(plan_mesh(4, &indices, &edges, 4 * 28), MeshPlan::Whole));
    }

    #[test]
    fn a_mesh_whose_vertices_fit_is_drawn_in_index_ranges_covering_every_primitive() {
        // 100 vertices (2800 B) fit in 4096 B; 3000 indices (12000 B) do not.
        let indices: Vec<u32> = (0..3000).map(|i| i % 100).collect();
        let edges: Vec<u32> = vec![0, 1];
        let MeshPlan::Split { faces, edges: edge_ranges, dropped_faces, dropped_edges } = plan_mesh(100, &indices, &edges, 4096) else {
            panic!("expected Split");
        };
        assert_eq!((dropped_faces, dropped_edges), (0, 0));
        assert_eq!(edge_ranges.len(), 1, "the edges fit in one range");
        assert!(faces.len() > 1, "the faces are split");
        let max_indices = 4096 / 4;
        let mut at = 0;
        for r in &faces {
            assert_eq!(r.start, at, "the ranges are in order and leave no gap");
            assert_eq!((r.end - r.start) % 3, 0, "whole triangles only");
            assert!(r.end - r.start <= max_indices, "under the limit");
            at = r.end;
        }
        assert_eq!(at, indices.len(), "every triangle is drawn");
    }

    #[test]
    fn a_mesh_whose_vertices_do_not_fit_is_gathered_into_parts_that_all_fit() {
        // 200 vertices (5600 B) over a 4096 B limit: at most 146 vertices and 1024 indices a part.
        let n = 200;
        let mut indices = Vec::new();
        for t in 0..100u32 {
            indices.extend_from_slice(&[(t * 3) % n, (t * 3 + 1) % n, (t * 3 + 2) % n]);
        }
        let MeshPlan::Parts { faces, edges, dropped_faces, dropped_edges } = plan_mesh(n as usize, &indices, &[], 4096) else {
            panic!("expected Parts");
        };
        assert_eq!((dropped_faces, dropped_edges), (0, 0));
        assert!(edges.is_empty());
        assert!(faces.len() > 1, "gathered into parts");
        let max_vertices = 4096 / 28;
        let max_indices = 4096 / 4;
        let mut at = 0;
        for part in &faces {
            assert_eq!(part.range.start, at);
            assert_eq!((part.range.end - part.range.start) % 3, 0);
            assert!(part.range.end - part.range.start <= max_indices);
            assert!(part.vertices.len() <= max_vertices, "{} vertices in one part", part.vertices.len());
            // The part gathers exactly the vertices its triangles name, each once.
            let mut used = vec![false; n as usize];
            for &v in &indices[part.range.clone()] {
                used[v as usize] = true;
            }
            let mut gathered = vec![false; n as usize];
            for &v in &part.vertices {
                assert!(!gathered[v as usize], "a vertex gathered twice");
                gathered[v as usize] = true;
            }
            assert_eq!(used, gathered);
            at = part.range.end;
        }
        assert_eq!(at, indices.len(), "every triangle is in exactly one part");
    }

    #[test]
    fn parts_close_when_the_next_primitive_would_overfill_them() {
        // Room for 3 vertices a part: the second triangle shares two, so it starts a new part.
        let indices = [0, 1, 2, 2, 3, 0];
        let MeshPlan::Parts { faces, dropped_faces, .. } = plan_mesh(4, &indices, &[], 84) else {
            panic!("expected Parts");
        };
        assert_eq!(dropped_faces, 0);
        assert_eq!(faces.len(), 2);
        assert_eq!(faces[0].range, 0..3);
        assert_eq!(faces[0].vertices, vec![0, 1, 2]);
        assert_eq!(faces[1].range, 3..6);
        assert_eq!(faces[1].vertices, vec![2, 3, 0]);
    }

    #[test]
    fn primitives_that_fit_in_no_part_are_counted_as_not_shown() {
        // Room for 2 vertices a part: no triangle of three distinct vertices ever fits.
        let indices = [0, 1, 2, 2, 3, 0];
        let MeshPlan::Parts { faces, dropped_faces, .. } = plan_mesh(4, &indices, &[], 56) else {
            panic!("expected Parts");
        };
        assert!(faces.is_empty());
        assert_eq!(dropped_faces, 2, "both triangles are counted, not silently lost");
    }

    /// What failed to draw is left out until something else is shown; the rest of the window goes on.
    #[test]
    fn after_a_graphics_error_the_scene_is_left_out_until_another_one_is_shown() {
        let Some(mut gpu) = Gpu::open() else { return eprintln!("skipped: no graphics card") };
        let frame = red_frame(far_points_and_one_red(10));
        assert_eq!(gpu.middle_of(&frame)[0], 255);
        gpu.device.on_uncaptured_error(Arc::new(|e: wgpu::Error| note_graphics_error(e.to_string())));
        // A buffer over the limit, as the desk scan asked for.
        let size = gpu.device.limits().max_buffer_size + 4;
        let _ = gpu.device.create_buffer(&wgpu::BufferDescriptor { label: Some("too large"), size, usage: wgpu::BufferUsages::VERTEX, mapped_at_creation: false });
        assert!(take_graphics_error().is_some_and(|e| e.contains("too large")), "told to the app");
        assert_eq!(take_graphics_error(), None, "once");
        assert_eq!(gpu.middle_of(&frame)[0], 0, "left out");
        assert_eq!(gpu.middle_of(&frame)[0], 0, "and stays so");
        let other = PointLayer { generation: 2, ..far_points_and_one_red(10) };
        assert_eq!(gpu.middle_of(&red_frame(other))[0], 255);
    }

    #[test]
    fn nice_steps_are_1_2_5() {
        assert_eq!(nice_step(0.7), 1.0);
        assert_eq!(nice_step(1.2), 2.0);
        assert_eq!(nice_step(3.0), 5.0);
        assert_eq!(nice_step(7.0), 10.0);
        assert_eq!(nice_step(42.0), 50.0);
    }

    #[test]
    fn mesh_edges_are_unique() {
        let v = |x: f32, y: f32| Point3D::new([x, y, 0.0]);
        let mesh = Mesh::from_geometry(vec![v(0.0, 0.0), v(1.0, 0.0), v(1.0, 1.0), v(0.0, 1.0)], vec![Triangle::new(0, 1, 2), Triangle::new(0, 2, 3), Triangle::new(0, 9, 2)]);
        let gpu = GpuMesh::from_mesh(&mesh);
        assert_eq!(gpu.indices.len(), 6, "out-of-range triangle dropped");
        assert_eq!(gpu.edges.len() / 2, 5);
    }

    #[test]
    fn a_layer_without_removal_marks_is_known_to_have_none() {
        // The per-layer "has marks" flag: only a layer with a marked point gets the extra
        // marks pass, so the Clean previews' look is unchanged and unmarked layers cost nothing.
        let p = Point3D::new([1.0, 2.0, 3.0]);
        let plain: Vec<GpuPoint> = (0..100).map(|_| GpuPoint::from_point(&p)).collect();
        assert!(!any_marked(&plain));
        let mut with = plain.clone();
        with[57] = with[57].marked(true);
        assert!(any_marked(&with));
        assert!(any_marked(&with[50..]), "the appended part on an incremental update is enough");
        assert!(!any_marked(&with[58..]), "and only where the mark can be");
    }

    #[test]
    fn points_pack_normals() {
        let p = Point3D::new([1.0, 2.0, 3.0]).with_normal([0.0, 0.0, 1.0]);
        let g = GpuPoint::from_point(&p);
        assert_eq!(g.normal, [0, 0, 127, 0]);
        assert!(!g.is_marked());
        let m = g.marked(true);
        assert!(m.is_marked() && m.normal[..3] == g.normal[..3], "the mark leaves the normal alone");
        assert_eq!(m.marked(false), g);
        assert_eq!(std::mem::size_of::<GpuPoint>(), 20);
        assert_eq!(std::mem::size_of::<GpuVertex>(), 28);
    }

    #[test]
    fn uniforms_stay_16_byte_aligned_and_the_cut_quad_is_two_triangles() {
        assert_eq!(std::mem::size_of::<Uniforms>() % 16, 0);
        assert_eq!(std::mem::size_of::<Uniforms>(), 64 + 9 * 16);
        let c = CutView {
            normal: [0.0, 0.0, 1.0],
            d: 0.0,
            margin: 0.5,
            near_band: 1.0,
            delete_colour: [1.0, 0.0, 0.0],
            near_colour: [1.0, 0.7, 0.0],
            quad: [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            fill: [10, 20, 30, 46],
            outline: [10, 20, 30, 255],
        };
        let (fill, outline) = c.vertices();
        assert_eq!((fill.len(), outline.len()), (6, 8));
        assert_eq!(outline[7].position, c.quad[0]);
    }

    #[test]
    fn the_shader_parses_and_validates() {
        let module = naga::front::wgsl::parse_str(include_str!("scene.wgsl")).expect("scene.wgsl parses");
        naga::valid::Validator::new(naga::valid::ValidationFlags::all(), naga::valid::Capabilities::all()).validate(&module).expect("scene.wgsl validates");
    }

    #[test]
    fn the_marks_pass_is_a_vertex_stage_that_pairs_with_the_point_fragment_stage() {
        let module = naga::front::wgsl::parse_str(include_str!("scene.wgsl")).unwrap();
        let stages: Vec<(&str, naga::ShaderStage)> = module.entry_points.iter().map(|e| (e.name.as_str(), e.stage)).collect();
        assert!(stages.contains(&("vs_points_marked", naga::ShaderStage::Vertex)), "{stages:?}");
        assert!(stages.contains(&("fs_points", naga::ShaderStage::Fragment)));
        // It reads the removal switch, the mark and the lift: the uniform struct must still have
        // the fields the Rust side fills (a renamed or dropped one fails the shader test above).
        let src = include_str!("scene.wgsl").replace("\r\n", "\n");
        let src = src.as_str();
        let marked = &src[src.find("fn vs_points_marked").unwrap()..];
        let marked = &marked[..marked.find("\n}\n").unwrap()];
        for needed in ["u.cut_style.w", "p.normal.w", "u.ramp.w", "u.cut_colour"] {
            assert!(marked.contains(needed), "{needed}");
        }
        // The points pass is not touched by the marks (unmarked points render as before).
        let plain = &src[src.find("fn vs_points(").unwrap()..src.find("---- removal marks").unwrap()];
        assert!(!plain.contains("u.ramp.w"));
    }

    #[test]
    fn the_see_through_lift_and_the_marks_switch_reach_the_uniforms() {
        let cam = Camera::default();
        let mut frame = SceneFrame::new(&cam, [800.0, 600.0]);
        let u = frame_uniforms(&frame);
        assert_eq!((u.cut_style[3], u.ramp[3]), (0.0, 0.0), "no marks and no lift by default");
        assert!(frame.removal_colour.is_none());
        frame.removal_colour = Some([0.9, 0.2, 0.2]);
        frame.removal_see_through_mm = 2.5;
        let u = frame_uniforms(&frame);
        assert_eq!((u.cut_style[3], u.ramp[3]), (1.0, 2.5));
        assert_eq!(u.cut_colour[..3], [0.9, 0.2, 0.2]);
        frame.removal_see_through_mm = -1.0;
        assert_eq!(frame_uniforms(&frame).ramp[3], 0.0, "never pushes points away from the eye");
        // The ramp's other fields are where the height shading reads them.
        assert_eq!(frame_uniforms(&frame).ramp[..2], frame.height_range);
    }

    /// CPU mirror of `vs_points_marked`'s position: clip-space depth (z / w) of the point pulled
    /// `lift` mm towards the eye.
    fn lifted_depth(view_proj: glam::Mat4, eye: glam::Vec3, p: glam::Vec3, lift: f32) -> f32 {
        let lifted = p + (eye - p).normalize() * lift;
        let c = view_proj * lifted.extend(1.0);
        c.z / c.w
    }

    #[test]
    fn the_marked_lift_moves_a_point_towards_the_eye_and_is_off_unless_asked() {
        let cam = Camera::default();
        let frame = SceneFrame::new(&cam, [800.0, 600.0]);
        let target = cam.target;
        let eye = frame.eye;
        let p = target;
        let lift = REMOVAL_SEE_THROUGH_MM;
        let plain = lifted_depth(frame.view_proj, eye, p, 0.0);
        let lifted = lifted_depth(frame.view_proj, eye, p, lift);
        assert!(lifted < plain, "lifted depth {lifted} must be nearer than {plain}");
        // The shader reads the lift from the uniform: off by default, so no point moves.
        assert_eq!(frame_uniforms(&frame).ramp[3], 0.0);
        let mut f = frame;
        f.removal_see_through_mm = lift;
        assert_eq!(frame_uniforms(&f).ramp[3], lift);
        // The marks pass runs only with marks shown and a lift above zero.
        assert!(!marks_pass_wanted(&f), "a lift without marks");
        f.removal_colour = Some([1.0, 0.0, 0.0]);
        assert!(marks_pass_wanted(&f));
        f.removal_see_through_mm = 0.0;
        assert!(!marks_pass_wanted(&f), "marks without a lift are the plain tint");
    }

    #[test]
    fn grid_sits_under_the_geometry() {
        let bbox = scancraft_core::BoundingBox::from_arrays([-50.0, 150.0, 10.0], [50.0, 350.0, 90.0]);
        let g = GridSpec::around(Some(&bbox), [1; 4], [2; 4], [3; 4], [4; 4]);
        assert_eq!(g.z, 10.0);
        assert!(g.half_extent >= 100.0);
        assert!(!g.lines().is_empty());
    }
}

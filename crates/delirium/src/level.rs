//! Fixed geometry of a whole map, read from a RealMotion level bake and used where it lies: every mesh is held once and
//! placed many times, terrain is a grid of heights, and triangles come into being when something asks for them. Nothing here
//! ends up in the cells of `Collision`; its queries ask here as well. What they get is what they would get from the same
//! triangles added with one `add_chunk` per collider, bit for bit.
//!
//! Only what depends on the origin is copied, and the neighbours are worked out. The rest stays the caller's memory.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::Arc;

use crate::collision::{Poly, Tuple, edge_key, ray_triangle, segment_triangle, small_cells};
use crate::prelude::*;

const MAGIC: u64 = 0x454B_4142_4C4D_52;
const VERSION: i32 = 1;
const SECTIONS: usize = 13;
const NODES: usize = 1;
const PLACED: usize = 2;
const MESHES: usize = 3;
const MESH_NODES: usize = 4;
const INDICES: usize = 5;
const VERTICES: usize = 6;
const SLOPES: usize = 7;
const TERRAINS: usize = 8;
const HEIGHTS: usize = 9;
const TERRAIN_SLOPES: usize = 10;
const OPENS: i32 = 1;
const MIRRORED: i32 = 2;
const FLAT: i32 = 4;
/// Set here: too stretched, too large or too small for the neighbours worked out per mesh.
const ODD: i32 = 8;

/// The slope of a triangle that is not there.
const GONE: u8 = 255;
const WALKABLE: u8 = 50;

/// Chunks of `Collision` count from 0, so these never meet.
const FLOOR_SLOT: u32 = 0x7fff_ffff;
const LEVEL_SLOT: u32 = 0x8000_0000;

/// How much farther than asked the trees are searched: more than all rounding on the way. The triangles themselves are
/// then compared with the box that was asked for.
const SLACK: f32 = 2e-3;
/// Corners closer than this may count as one after `quant_v`, metres in the world.
const WELD: f32 = 3e-3;

/// A neighbour that depends on where the mesh is placed, or on what is left out.
const LOOK: u32 = u32::MAX - 1;
const NONE: u32 = u32::MAX;

/// Plain numbers in any combination of bits.
unsafe trait Raw: Copy + Default {}
unsafe impl Raw for u8 {}
unsafe impl Raw for u16 {}
unsafe impl Raw for i16 {}
unsafe impl Raw for [f32; 3] {}

#[derive(Clone, Copy, Default)]
#[repr(C)]
struct Node {
    lo: [f32; 3],
    skip: i32,
    hi: [f32; 3],
    items: i32,
}
unsafe impl Raw for Node {}

#[derive(Clone, Copy, Default)]
#[repr(C)]
struct Placed {
    rows: [[f32; 3]; 3],
    at: [f32; 3],
    mesh: i32,
    slope: i32,
    layer: i32,
    flags: i32,
}
unsafe impl Raw for Placed {}

#[derive(Clone, Copy, Default)]
#[repr(C)]
struct Mesh {
    node: i32,
    nodes: i32,
    triangle: i32,
    triangles: i32,
    vertex: i32,
    vertices: i32,
}
unsafe impl Raw for Mesh {}

#[derive(Clone, Copy, Default)]
#[repr(C)]
struct Terrain {
    at: [f32; 3],
    scale: [f32; 3],
    width: i32,
    layer: i32,
    bottom: f32,
    top: f32,
    height: i32,
    slope: i32,
}
unsafe impl Raw for Terrain {}

/// A section of the bake in the caller's memory.
struct Lent<T>(*const T, usize);
// SAFETY: plain numbers that nobody changes, see `Level::new`
unsafe impl<T: Raw> Send for Lent<T> {}
unsafe impl<T: Raw> Sync for Lent<T> {}

impl<T> std::ops::Deref for Lent<T> {
    type Target = [T];
    #[inline(always)]
    fn deref(&self) -> &[T] {
        // SAFETY: made by `lend` from a slice that outlives the level
        unsafe { std::slice::from_raw_parts(self.0, self.1) }
    }
}

fn section(d: &[u8], k: usize) -> Result<&[u8], &'static str> {
    let at = |k: usize| d.get(32 + k * 8..40 + k * 8).map_or(0, |b| u64::from_le_bytes(b.try_into().unwrap_or_default()));
    usize::try_from(at(k)).ok().zip(usize::try_from(at(k + 1)).ok()).and_then(|(a, b)| d.get(a..b)).ok_or("bad section")
}

fn copy<T: Raw>(d: &[u8], k: usize) -> Result<Vec<T>, &'static str> {
    let s = section(d, k)?;
    let mut v = vec![T::default(); s.len() / size_of::<T>()];
    // SAFETY: `Raw` types take any bits, and `v` has room for no more than what is copied
    unsafe { std::ptr::copy_nonoverlapping(s.as_ptr(), v.as_mut_ptr() as *mut u8, v.len() * size_of::<T>()) };
    Ok(v)
}

fn lend<T: Raw>(d: &[u8], k: usize) -> Result<Lent<T>, &'static str> {
    let s = section(d, k)?;
    let p = s.as_ptr() as *const T;
    if p.is_aligned() { Ok(Lent(p, s.len() / size_of::<T>())) } else { Err("not aligned") }
}

#[inline(always)]
fn meets(n: &Node, lo: &[f32; 3], hi: &[f32; 3]) -> bool {
    (n.lo[0] <= hi[0]) & (n.hi[0] >= lo[0]) & (n.lo[1] <= hi[1]) & (n.hi[1] >= lo[1]) & (n.lo[2] <= hi[2]) & (n.hi[2] >= lo[2])
}

/// Calls `f` with every item whose leaf meets the box, in the order of the items. The nodes were checked by `sound`.
#[inline(always)]
fn walk(nodes: &[Node], lo: &[f32; 3], hi: &[f32; 3], mut f: impl FnMut(usize)) {
    let mut i = 0;
    while let Some(n) = nodes.get(i) {
        if !meets(n, lo, hi) {
            i = n.skip as usize;
            continue;
        }
        i += 1;
        let first = (n.items >> 4) as usize;
        for k in first..first + (n.items & 15) as usize {
            f(k);
        }
    }
}

fn sound(nodes: &[Node], items: usize) -> bool {
    nodes.iter().enumerate().all(|(i, n)| n.skip > i as i32 && n.skip as usize <= nodes.len() && n.items >= 0 && (n.items >> 4) as usize + (n.items & 15) as usize <= items)
}

fn range(first: i32, count: i32, len: usize) -> bool {
    first >= 0 && count >= 0 && first as usize + count as usize <= len
}

fn swap(v: [f32; 3]) -> [f32; 3] {
    [v[0], v[2], v[1]]
}

pub fn normal(t: &[Vec3; 3]) -> Vec3 {
    (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero()
}

fn bounds(t: &[Vec3; 3]) -> (Vec3, Vec3) {
    (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]))
}

fn overlap(t: &[Vec3; 3], lo: Vec3, hi: Vec3) -> bool {
    let (a, b) = bounds(t);
    a.cmple(hi).all() && b.cmpge(lo).all()
}

fn checksum(d: &[u8]) -> u64 {
    const P: u64 = 0x9E37_79B1_85EB_CA87;
    let mut s = [1u64, 2, 3, 4];
    let mut fours = d.chunks_exact(32);
    for c in &mut fours {
        for (k, w) in c.chunks_exact(8).enumerate() {
            s[k] = (s[k] ^ u64::from_le_bytes(w.try_into().unwrap_or_default())).rotate_left(29).wrapping_mul(P);
        }
    }
    let mut words = fours.remainder().chunks_exact(8);
    for w in &mut words {
        s[0] = (s[0] ^ u64::from_le_bytes(w.try_into().unwrap_or_default())).rotate_left(29).wrapping_mul(P);
    }
    for &b in words.remainder() {
        s[0] = (s[0] ^ b as u64).rotate_left(29).wrapping_mul(P);
    }
    s[0] ^ s[1].rotate_left(16) ^ s[2].rotate_left(32) ^ s[3].rotate_left(48)
}

#[derive(Default)]
struct Mix(u64);
impl Hasher for Mix {
    fn finish(&self) -> u64 {
        self.0 ^ self.0 >> 29
    }
    fn write(&mut self, bytes: &[u8]) {
        bytes.iter().for_each(|&b| self.write_u64(b as u64));
    }
    fn write_u32(&mut self, v: u32) {
        self.write_u64(v as u64);
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(23) ^ v).wrapping_mul(0x9E37_79B1_85EB_CA87);
    }
}
type Quick<K, V> = HashMap<K, V, BuildHasherDefault<Mix>>;

pub struct Level {
    nodes: Vec<Node>,
    placed: Vec<Placed>,
    terrains: Vec<Terrain>,
    meshes: Lent<Mesh>,
    mesh_nodes: Lent<Node>,
    indices: Lent<u16>,
    vertices: Lent<[f32; 3]>,
    slopes: Lent<u8>,
    heights: Lent<i16>,
    terrain_slopes: Lent<u8>,
    /// Per mesh: where its neighbours start in `beside`, and whether each takes two numbers.
    first_beside: Vec<(u32, bool)>,
    /// Per triangle the ones across its edges 0-1, 1-2 and 2-0, counted within the mesh.
    beside: Vec<u16>,
    layers: u32,
    opening: bool,
    pub looks: usize,
    pub odd: usize,
}

impl Level {
    /// `origin`: the point of the bake's space (Unity's) that becomes zero. `opening`: also doors.
    ///
    /// # Safety
    /// `d` is not copied. It has to stay where it is, unchanged, for as long as the level lives.
    pub unsafe fn new(d: &[u8], origin: [f32; 3], layers: u32, opening: bool) -> Result<Level, &'static str> {
        const HEAD: usize = 32 + 8 * (SECTIONS + 1);
        let word = |at: usize| d.get(at..at + 8).map_or(0, |b| u64::from_le_bytes(b.try_into().unwrap_or_default()));
        if d.len() < HEAD || word(0) != MAGIC {
            return Err("not a level bake");
        }
        if word(8) as i32 != VERSION {
            return Err("another version of the format");
        }
        if word(16) != d.len() as u64 || word(24) != checksum(&d[32..]) {
            return Err("incomplete or damaged");
        }
        if !origin.iter().all(|v| v.abs() <= 1e6) {
            return Err("bad origin");
        }
        let mut l = Level {
            nodes: copy(d, NODES)?, placed: copy(d, PLACED)?, terrains: copy(d, TERRAINS)?, meshes: lend(d, MESHES)?, mesh_nodes: lend(d, MESH_NODES)?,
            indices: lend(d, INDICES)?, vertices: lend(d, VERTICES)?, slopes: lend(d, SLOPES)?, heights: lend(d, HEIGHTS)?, terrain_slopes: lend(d, TERRAIN_SLOPES)?,
            first_beside: vec![], beside: vec![], layers, opening, looks: 0, odd: 0,
        };
        l.check()?;
        l.shift(origin);
        l.neighbours();
        Ok(l)
    }

    fn check(&self) -> Result<(), &'static str> {
        let fits = |v: &[f32; 3]| v.iter().all(|x| x.abs() <= 1e7);
        let mesh = |m: &Mesh| range(m.node, m.nodes, self.mesh_nodes.len()) && range(m.triangle, m.triangles, self.indices.len() / 3) && range(m.vertex, m.vertices, self.vertices.len())
            && sound(&self.mesh_nodes[m.node as usize..][..m.nodes as usize], m.triangles as usize)
            && self.corners(m).iter().all(|&i| (i as i32) < m.vertices);
        if !self.vertices.iter().all(fits) || !self.meshes.iter().all(mesh) {
            return Err("bad mesh");
        }
        let placed = |p: &Placed| (0..32).contains(&p.layer) && fits(&p.at) && p.rows.iter().all(fits)
            && usize::try_from(p.mesh).ok().and_then(|m| self.meshes.get(m)).is_some_and(|m| range(p.slope, m.triangles, self.slopes.len()));
        if !sound(&self.nodes, self.placed.len()) || !self.placed.iter().all(placed) || self.placed.len() as u32 >= LEVEL_SLOT {
            return Err("bad collider");
        }
        let terrain = |t: &Terrain| (2..=8193).contains(&t.width) && (0..32).contains(&t.layer) && fits(&t.at) && fits(&t.scale) && t.scale[0] >= 0.01 && t.scale[2] >= 0.01
            && range(t.height, t.width * t.width, self.heights.len()) && range(t.slope, (t.width - 1) * (t.width - 1) * 2, self.terrain_slopes.len());
        if self.terrains.iter().all(terrain) { Ok(()) } else { Err("bad terrain") }
    }

    /// Into engine space: seen from the origin, y and z trade places.
    fn shift(&mut self, origin: [f32; 3]) {
        let from = |v: [f32; 3]| swap(std::array::from_fn(|k| v[k] - origin[k]));
        for n in &mut self.nodes {
            (n.lo, n.hi) = (from(n.lo), from(n.hi));
        }
        for p in &mut self.placed {
            (p.at, p.rows) = (from(p.at), p.rows.map(swap));
        }
        for t in &mut self.terrains {
            (t.at, t.scale) = (from(t.at), swap(t.scale));
            (t.bottom, t.top) = (t.bottom - origin[1], t.top - origin[1]);
        }
    }

    fn corners(&self, m: &Mesh) -> &[u16] {
        &self.indices[m.triangle as usize * 3..][..m.triangles as usize * 3]
    }

    /// Held next to the caller's bake.
    pub fn bytes(&self) -> usize {
        size_of_val(&self.nodes[..]) + size_of_val(&self.placed[..]) + size_of_val(&self.terrains[..]) + size_of_val(&self.first_beside[..]) + size_of_val(&self.beside[..])
    }

    pub fn len(&self) -> usize {
        self.placed.iter().filter(|p| self.wanted(p)).map(|p| self.gone(p).iter().filter(|&&s| s != GONE).count()).sum::<usize>()
            + self.terrains.iter().filter(|t| self.layers >> t.layer & 1 != 0)
                .map(|t| self.terrain_slopes[t.slope as usize..][..((t.width - 1) * (t.width - 1) * 2) as usize].iter().filter(|&&s| s != GONE).count()).sum::<usize>()
    }

    pub fn is_empty(&self) -> bool {
        self.placed.is_empty() && self.terrains.is_empty()
    }

    fn wanted(&self, p: &Placed) -> bool {
        self.layers >> p.layer & 1 != 0 && (self.opening || p.flags & OPENS == 0)
    }

    fn gone(&self, p: &Placed) -> &[u8] {
        &self.slopes[p.slope as usize..][..self.meshes[p.mesh as usize].triangles as usize]
    }

    // ---- neighbours ------------------------------------------------------------------------------------------------

    /// Triangles that share an edge do so wherever their mesh is placed, unless corners lie so close together that
    /// rounding to a millimetre decides. Those are marked and looked up when they are asked for.
    fn neighbours(&mut self) {
        // The least any placement stretches each mesh, and which triangles are missing in the first of them
        let mut least = vec![f32::INFINITY; self.meshes.len()];
        let mut example = vec![u32::MAX; self.meshes.len()];
        for i in 0..self.placed.len() {
            let (p, m) = (self.placed[i], self.placed[i].mesh as usize);
            let (small, large) = stretch(&p);
            let root = self.mesh_nodes.get(self.meshes[m].node as usize).filter(|_| self.meshes[m].nodes > 0).copied().unwrap_or_default();
            let size = (Vec3::from(root.hi) - Vec3::from(root.lo)).length() * large;
            if example[m] == u32::MAX {
                example[m] = i as u32;
            }
            let same = self.gone(&p).iter().zip(self.gone(&self.placed[example[m] as usize])).all(|(a, b)| (*a == GONE) == (*b == GONE));
            if p.flags & FLAT != 0 || !(small > 0.01) || !(size < 1500.0) || !same {
                self.placed[i].flags |= ODD;
                self.odd += 1;
            } else {
                least[m] = least[m].min(small);
            }
        }
        let mut scratch = Scratch::default();
        for k in 0..self.meshes.len() {
            let m = self.meshes[k];
            let wide = m.triangles as usize >= u16::MAX as usize - 1;
            self.first_beside.push((self.beside.len() as u32, wide));
            if !least[k].is_finite() {
                // Only odd placements, or none, and those never read this
                self.beside.extend(std::iter::repeat_n(u16::MAX, m.triangles as usize * if wide { 6 } else { 3 }));
                continue;
            }
            let gone = self.gone(&self.placed[example[k] as usize]);
            let vertices = &self.vertices[m.vertex as usize..][..m.vertices as usize];
            scratch.mesh(vertices, self.corners(&m), gone, WELD / least[k]);
            self.looks += scratch.out.iter().filter(|&&o| o == LOOK).count();
            for &o in &scratch.out {
                if wide {
                    self.beside.extend([o as u16, (o >> 16) as u16]);
                } else {
                    // NONE and LOOK keep their meaning in 16 bits
                    self.beside.push(o as u16);
                }
            }
        }
        self.beside.shrink_to_fit();
    }

    fn across(&self, mesh: usize, t: usize) -> [u32; 3] {
        let (first, wide) = self.first_beside[mesh];
        std::array::from_fn(|k| {
            let at = first as usize + (t * 3 + k) * if wide { 2 } else { 1 };
            if wide {
                self.beside[at] as u32 | (self.beside[at + 1] as u32) << 16
            } else {
                match self.beside[at] { u16::MAX => NONE, v if v == u16::MAX - 1 => LOOK, v => v as u32 }
            }
        })
    }

    // ---- triangles ---------------------------------------------------------------------------------------------------

    /// As placed, with the winding the engine wants: the way into engine space turns Unity's around, a mirroring
    /// placement does so once more.
    #[inline(always)]
    fn triangle(&self, p: &Placed, m: &Mesh, t: usize) -> [Vec3; 3] {
        let c = &self.indices[(m.triangle as usize + t) * 3..][..3];
        // The order and the fusing of System.Numerics' Vector3.Transform
        let at = |i: u16| {
            let v = self.vertices[m.vertex as usize + i as usize];
            Vec3::from(std::array::from_fn(|k| v[2].mul_add(p.rows[2][k], v[1].mul_add(p.rows[1][k], v[0] * p.rows[0][k])) + p.at[k]))
        };
        if p.flags & MIRRORED != 0 { [at(c[0]), at(c[1]), at(c[2])] } else { [at(c[0]), at(c[2]), at(c[1])] }
    }

    fn terrain_triangle(&self, t: &Terrain, id: usize) -> [Vec3; 3] {
        let cells = t.width as usize - 1;
        let (x, y) = (id / 2 % cells, id / 2 / cells);
        let at = |x: usize, y: usize| {
            let h = self.heights[t.height as usize + y * t.width as usize + x];
            Vec3::new(t.at[0] + x as f32 * t.scale[0], t.at[1] + y as f32 * t.scale[1], t.at[2] + h as f32 * t.scale[2])
        };
        if id & 1 == 0 { [at(x, y), at(x + 1, y + 1), at(x, y + 1)] } else { [at(x, y), at(x + 1, y), at(x + 1, y + 1)] }
    }
}

/// Least and largest factor by which a placement stretches any direction.
fn stretch(p: &Placed) -> (f32, f32) {
    let r = p.rows.map(Vec3::from);
    let large = (r[0].length_squared() + r[1].length_squared() + r[2].length_squared()).sqrt();
    let det = r[0].dot(r[1].cross(r[2])).abs();
    // The product of all three factors over the two largest, bounded by the areas the rows span
    let faces = (r[0].cross(r[1]).length_squared() + r[1].cross(r[2]).length_squared() + r[2].cross(r[0]).length_squared()).sqrt();
    (if faces > 0.0 { det / faces } else { 0.0 }, large)
}

/// Working memory for the neighbours, kept from mesh to mesh.
#[derive(Default)]
struct Scratch {
    same: Quick<[u32; 3], u32>,
    cells: Quick<u64, Vec<u32>>,
    id: Vec<u32>,
    close: Vec<bool>,
    edges: Quick<u64, [u32; 3]>,
    out: Vec<u32>,
}

impl Scratch {
    fn mesh(&mut self, vertices: &[[f32; 3]], corners: &[u16], gone: &[u8], weld: f32) {
        self.same.clear();
        self.cells.clear();
        self.id.clear();
        self.close.clear();
        self.close.resize(vertices.len(), false);
        let cell = weld * 64.0;
        for (i, v) in vertices.iter().enumerate() {
            let first = *self.same.entry(v.map(|x| (x + 0.0).to_bits())).or_insert(i as u32);
            self.id.push(first);
            if first != i as u32 {
                continue;
            }
            // A cell and, for a corner near its side, the one behind that side
            let from = v.map(|x| ((x - weld) / cell).floor() as i64);
            let to = v.map(|x| ((x + weld) / cell).floor() as i64);
            for x in from[0]..=to[0] {
                for y in from[1]..=to[1] {
                    for z in from[2]..=to[2] {
                        let key = (x as u64).wrapping_mul(0x9E37_79B1) ^ (y as u64).wrapping_mul(0x85EB_CA87_0001) ^ (z as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
                        let list = self.cells.entry(key).or_default();
                        for &o in list.iter() {
                            if (0..3).all(|k| (vertices[o as usize][k] - v[k]).abs() <= weld) {
                                self.close[o as usize] = true;
                                self.close[i] = true;
                            }
                        }
                        list.push(i as u32);
                    }
                }
            }
        }
        // Per edge the first two triangles and how many there are
        self.edges.clear();
        let ends = |id: &[u32], t: usize, k: usize| {
            let (a, b) = (id[corners[t * 3 + k] as usize], id[corners[t * 3 + (k + 1) % 3] as usize]);
            (a.min(b), a.max(b))
        };
        let count = corners.len() / 3;
        for t in (0..count).filter(|&t| gone[t] != GONE) {
            for k in 0..3 {
                let (a, b) = ends(&self.id, t, k);
                let e = self.edges.entry((a as u64) << 32 | b as u64).or_insert([NONE, NONE, 0]);
                if e[2] < 2 {
                    e[e[2] as usize] = t as u32;
                }
                e[2] += 1;
            }
        }
        self.out.clear();
        for t in 0..count {
            for k in 0..3 {
                let (a, b) = ends(&self.id, t, k);
                let o = match self.edges.get(&((a as u64) << 32 | b as u64)) {
                    _ if gone[t] == GONE => NONE,
                    _ if a == b || self.close[a as usize] || self.close[b as usize] => LOOK,
                    Some(e) if e[2] > 2 => LOOK,
                    Some(e) if e[0] != t as u32 => e[0],
                    Some(e) => e[1],
                    None => NONE,
                };
                self.out.push(o);
            }
        }
    }
}

// ---- what a world sees of it -------------------------------------------------------------------------------------------

/// The level floor `Collision::add_floor` makes, without storing it.
#[derive(Clone, Copy)]
pub struct Floor {
    at: Vec3,
    size: f32,
    n: i32,
}

impl Floor {
    pub fn new(at: Vec3, half: f32) -> Option<Floor> {
        let size = (half / 100.0).max(1.0);
        (at.is_finite() && half > 0.0 && half <= 1e5).then(|| Floor { at, size, n: (half / size).ceil().max(1.0) as i32 })
    }

    fn triangle(&self, i: i32, j: i32, half: i32) -> [Vec3; 3] {
        let (a, b, s, z) = (self.at.x + i as f32 * self.size, self.at.y + j as f32 * self.size, self.size, self.at.z);
        let p = [Vec3::new(a, b, z), Vec3::new(a + s, b, z), Vec3::new(a + s, b + s, z), Vec3::new(a, b + s, z)];
        if half == 0 { [p[0], p[1], p[2]] } else { [p[0], p[2], p[3]] }
    }

    fn each(&self, lo: Vec3, hi: Vec3, mut f: impl FnMut(i32, i32, i32, [Vec3; 3])) {
        if !(lo.z <= self.at.z && hi.z >= self.at.z) {
            return;
        }
        let cell = |v: f32, from: f32, off: i32| (((v - from) / self.size).floor() as i32).saturating_add(off).clamp(-self.n, self.n - 1);
        for i in cell(lo.x, self.at.x, -1)..=cell(hi.x, self.at.x, 1) {
            for j in cell(lo.y, self.at.y, -1)..=cell(hi.y, self.at.y, 1) {
                for h in 0..2 {
                    let t = self.triangle(i, j, h);
                    if overlap(&t, lo, hi) {
                        f(i, j, h, t);
                    }
                }
            }
        }
    }

    fn id(&self, i: i32, j: i32, h: i32) -> u32 {
        (((i + self.n) * 2 * self.n + j + self.n) * 2 + h) as u32
    }
}

/// A level as one world sees it. Costs nothing to make, so every doll can have its own.
#[derive(Clone, Default)]
pub struct View {
    pub level: Option<Arc<Level>>,
    /// Only what a body on a level floor can bump into: nothing walkable, and nothing that stays below this height.
    pub above: Option<f32>,
    pub floor: Option<Floor>,
}

/// Which of several equally near triangles a search through the cells of `Collision` meets first.
type Turn = ((bool, i32, i32, i32), u32, u32);

fn turn(t: &[Vec3; 3], from: Vec3, slot: u32, id: u32) -> Turn {
    let (lo, hi) = bounds(t);
    (small_cells(lo, hi, from).map_or((true, 0, 0, 0), |c| (false, c.0, c.1, c.2)), slot, id)
}

impl View {
    pub fn len(&self) -> usize {
        self.level.as_ref().map_or(0, |l| l.len()) + self.floor.map_or(0, |f| (f.n * f.n * 8) as usize)
    }

    pub fn is_empty(&self) -> bool {
        self.level.is_none() && self.floor.is_none()
    }

    fn wants(&self, slope: u8) -> bool {
        slope != GONE && !(self.above.is_some() && slope <= WALKABLE)
    }

    fn shows(&self, t: &[Vec3; 3]) -> bool {
        self.above.is_none_or(|a| t[0].z.max(t[1].z).max(t[2].z) > a)
    }

    /// The triangles of one collider whose boxes meet the box.
    #[inline(always)]
    fn of_mesh(&self, l: &Level, p: &Placed, lo: Vec3, hi: Vec3, mut f: impl FnMut(usize, [Vec3; 3])) {
        let m = &l.meshes[p.mesh as usize];
        let slopes = l.gone(p);
        let nodes = &l.mesh_nodes[m.node as usize..][..m.nodes as usize];
        let (mut a, mut b) = ([f32::NEG_INFINITY; 3], [f32::INFINITY; 3]);
        if nodes.len() > 1 && p.flags & FLAT == 0 {
            (a, b) = inside(p, lo, hi);
        }
        walk(nodes, &a, &b, |t| {
            if self.wants(slopes[t]) {
                let tri = l.triangle(p, m, t);
                if overlap(&tri, lo, hi) && self.shows(&tri) && (p.flags & ODD == 0 || fits(&tri)) {
                    f(t, tri);
                }
            }
        });
    }

    #[inline(always)]
    fn colliders(&self, l: &Level, lo: Vec3, hi: Vec3, mut f: impl FnMut(usize, &Placed)) {
        let low = self.above.map_or(lo.z, |a| lo.z.max(a));
        let (a, b) = ([lo.x - SLACK, lo.y - SLACK, low - SLACK], [hi.x + SLACK, hi.y + SLACK, hi.z + SLACK]);
        walk(&l.nodes, &a, &b, |c| {
            let p = &l.placed[c];
            if l.wanted(p) {
                f(c, p);
            }
        });
    }

    fn of_terrain(&self, l: &Level, t: &Terrain, lo: Vec3, hi: Vec3, mut f: impl FnMut(usize, [Vec3; 3])) {
        if l.layers >> t.layer & 1 == 0 || !(t.bottom <= hi.z + SLACK && t.top >= lo.z - SLACK) || self.above.is_some_and(|a| t.top <= a - SLACK) {
            return;
        }
        let cells = t.width - 1;
        let cell = |v: f32, k: usize| ((v - t.at[k]) / t.scale[k]).floor().clamp(-1.0, cells as f32) as i32;
        let (x0, x1) = (cell(lo.x - SLACK, 0).max(0), cell(hi.x + SLACK, 0).min(cells - 1));
        let (y0, y1) = (cell(lo.y - SLACK, 1).max(0), cell(hi.y + SLACK, 1).min(cells - 1));
        for y in y0..=y1 {
            for x in x0..=x1 {
                for h in 0..2 {
                    let id = ((y * cells + x) * 2 + h) as usize;
                    if self.wants(l.terrain_slopes[t.slope as usize + id]) {
                        let tri = l.terrain_triangle(t, id);
                        if overlap(&tri, lo, hi) && self.shows(&tri) {
                            f(id, tri);
                        }
                    }
                }
            }
        }
    }

    /// Every triangle whose box meets the box.
    pub fn each(&self, lo: Vec3, hi: Vec3, mut f: impl FnMut(u32, u32, [Vec3; 3])) {
        if let Some(floor) = &self.floor {
            floor.each(lo, hi, |i, j, h, t| f(FLOOR_SLOT, floor.id(i, j, h), t));
        }
        let Some(l) = &self.level else { return };
        self.colliders(l, lo, hi, |c, p| self.of_mesh(l, p, lo, hi, |t, tri| f(LEVEL_SLOT | c as u32, t as u32, tri)));
        for (k, t) in l.terrains.iter().enumerate() {
            self.of_terrain(l, t, lo, hi, |id, tri| f(LEVEL_SLOT | (l.placed.len() + k) as u32, id as u32, tri));
        }
    }

    /// The same with normals and neighbours, in the order of slot and number.
    pub fn collect(&self, lo: Vec3, hi: Vec3, out: &mut Vec<Tuple>) {
        if let Some(floor) = &self.floor {
            floor.each(lo, hi, |i, j, h, t| {
                let beside = if h == 0 { [(i, j - 1, 1), (i + 1, j, 1), (i, j, 1)] } else { [(i, j, 0), (i, j + 1, 0), (i - 1, j, 0)] };
                let inside = |v: i32| (-floor.n..floor.n).contains(&v);
                let across = beside.map(|(i, j, h)| (inside(i) && inside(j)).then(|| normal(&floor.triangle(i, j, h))));
                out.push(tuple(t, across, (FLOOR_SLOT, floor.id(i, j, h))));
            });
        }
        let Some(l) = &self.level else { return };
        self.colliders(l, lo, hi, |c, p| self.of_mesh(l, p, lo, hi, |t, tri| {
            out.push(tuple(tri, self.mesh_sides(l, p, t, &tri), (LEVEL_SLOT | c as u32, t as u32)));
        }));
        for (k, t) in l.terrains.iter().enumerate() {
            let cells = t.width - 1;
            self.of_terrain(l, t, lo, hi, |id, tri| {
                let (x, y) = (id as i32 / 2 % cells, id as i32 / 2 / cells);
                let beside = if id & 1 == 0 { [(x, y, 1), (x, y + 1, 1), (x - 1, y, 1)] } else { [(x, y - 1, 0), (x + 1, y, 0), (x, y, 0)] };
                let across = beside.map(|(x, y, h)| {
                    if !(0..cells).contains(&x) || !(0..cells).contains(&y) {
                        return None;
                    }
                    let o = ((y * cells + x) * 2 + h) as usize;
                    let other = l.terrain_triangle(t, o);
                    (self.wants(l.terrain_slopes[t.slope as usize + o]) && self.shows(&other)).then(|| normal(&other))
                });
                out.push(tuple(tri, across, (LEVEL_SLOT | (l.placed.len() + k) as u32, id as u32)));
            });
        }
    }

    /// The normals across a triangle's edges, as `recompute_adj` finds them.
    fn mesh_sides(&self, l: &Level, p: &Placed, t: usize, tri: &[Vec3; 3]) -> [Option<Vec3>; 3] {
        let m = &l.meshes[p.mesh as usize];
        let mut beside = if p.flags & ODD != 0 { [LOOK; 3] } else { l.across(p.mesh as usize, t) };
        if p.flags & MIRRORED == 0 {
            beside.swap(0, 2);
        }
        std::array::from_fn(|k| match beside[k] {
            NONE => None,
            LOOK => {
                let key = edge_key(tri[k], tri[(k + 1) % 3]);
                let (mut found, near) = ([None; 2], Vec3::splat(2.0 * SLACK));
                self.of_mesh(l, p, tri[k] - near, tri[k] + near, |o, other| {
                    for e in 0..3 {
                        if found[1].is_none() && edge_key(other[e], other[(e + 1) % 3]) == key {
                            found[found[0].is_some() as usize] = Some((o, other));
                        }
                    }
                });
                let other = if found[0].is_some_and(|f| f.0 != t) { found[0] } else { found[1] };
                other.filter(|o| o.1 != *tri).map(|o| normal(&o.1))
            }
            o => {
                let other = l.triangle(p, m, o as usize);
                (self.wants(l.gone(p)[o as usize]) && self.shows(&other) && other != *tri).then(|| normal(&other))
            }
        })
    }

    /// The nearest front met on the way, unless `best` is as near.
    pub fn segment(&self, from: Vec3, to: Vec3, best: Option<(f32, Vec3)>) -> Option<(f32, Vec3)> {
        let (lo, hi) = (from.min(to), from.max(to));
        let mut found: Option<(f32, Vec3, Turn)> = None;
        self.each(lo, hi, |slot, id, t| {
            let n = normal(&t);
            if let Ok(f) = segment_triangle(t, n, from, to) {
                let turn = turn(&t, lo, slot, id);
                if found.as_ref().is_none_or(|b| f < b.0 || f == b.0 && turn < b.2) {
                    found = Some((f, n, turn));
                }
            }
        });
        found.map(|f| (f.0, f.1)).filter(|f| best.is_none_or(|b| f.0 < b.0)).or(best)
    }

    pub fn hit(&self, from: Vec3, dir: Vec3, len: f32, ground: bool, before: Option<f32>) -> Option<(f32, Vec3, (u32, u32))> {
        let to = from + dir * len;
        let (lo, hi) = (from.min(to), from.max(to));
        let mut found: Option<(f32, Vec3, Turn)> = None;
        self.each(lo, hi, |slot, id, t| {
            let Some((f, n)) = ray_triangle(t, from, dir, len, None) else { return };
            if ground && n.z.abs() < 0.7 || before.is_some_and(|b| f >= b) {
                return;
            }
            let turn = turn(&t, lo, slot, id);
            if found.as_ref().is_none_or(|b| f < b.0 || f == b.0 && turn < b.2) {
                found = Some((f, n, turn));
            }
        });
        found.map(|(f, n, t)| (f, n, (t.1, t.2)))
    }
}

/// What `Collision` leaves out as broken.
fn fits(t: &[Vec3; 3]) -> bool {
    let (lo, hi) = bounds(t);
    (hi - lo).truncate().max_element() <= 2000.0
}

/// The box around a world box in the mesh's own space, a little larger.
#[inline(always)]
fn inside(p: &Placed, lo: Vec3, hi: Vec3) -> ([f32; 3], [f32; 3]) {
    let r = p.rows.map(|r| Vec3::from(r).as_dvec3());
    let c = [r[1].cross(r[2]), r[2].cross(r[0]), r[0].cross(r[1])];
    let over = 1.0 / r[0].dot(c[0]);
    let middle = (lo.as_dvec3() + hi.as_dvec3()) * 0.5 - Vec3::from(p.at).as_dvec3();
    let half = (hi.as_dvec3() - lo.as_dvec3()) * 0.5 + SLACK as f64;
    let m = c.map(|c| c.dot(middle) * over);
    let e = c.map(|c| c.abs().dot(half) * over.abs());
    // Rounding to f32 is made up for in proportion
    let slack = |k: usize| (m[k].abs() + e[k]) * 1e-6;
    (std::array::from_fn(|k| (m[k] - e[k] - slack(k)) as f32), std::array::from_fn(|k| (m[k] + e[k] + slack(k)) as f32))
}

fn tuple(t: [Vec3; 3], across: [Option<Vec3>; 3], me: (u32, u32)) -> Tuple {
    let n = normal(&t);
    let edge = |k: usize| across[k].map(|m| if n.dot(m.cross(t[(k + 1) % 3] - t[k])) > 0.0 {
        let h = n + m;
        h * crate::gjk::rsq(h.length_squared())
    } else {
        n
    });
    let edges = [edge(0), edge(1), edge(2)];
    let mask = (0..3).filter(|&k| edges[k].is_some()).fold(0, |m, k| m | 1 << k);
    let sides = |k: usize| across[k].map(|m| (t[k], t[(k + 1) % 3], m));
    (t, 0, [n, edges[0].unwrap_or(n), edges[1].unwrap_or(n), edges[2].unwrap_or(n)], mask, me.0, Poly { first: me, n, edges: [sides(0), sides(1), sides(2), None] })
}

//! A whole map as one shared, read-only object: see `delirium::level`.

use std::borrow::Cow;
use std::sync::Arc;

use delirium::level::{Floor, Level};
use delirium::prelude::*;

use super::{NM_E_ARG, NM_E_PARSE, NmWorld, fail, put3, v3};

/// One handle to a level. Worlds keep the level itself alive, so handle and worlds may go in any order.
pub struct NmLevel(Arc<Level>);

/// Takes a RealMotion level bake (`len` bytes at a multiple of 16, or at least of 4). It is used where it lies: it may not move,
/// change or go before the handle and every world that shows the level are gone. `origin`: the point of the bake's space that
/// becomes zero. `layers`: bit mask of the game's layers to take. `opening`: also doors. Null on error. May run on any thread.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_level_create(data: *const u8, len: i64, origin: *const f32, layers: u32, opening: i32) -> *mut NmLevel {
    if data.is_null() || origin.is_null() || len <= 0 {
        fail(NM_E_ARG, "nm_level_create: no data or origin");
        return std::ptr::null_mut();
    }
    let d = unsafe { std::slice::from_raw_parts(data, len as usize) };
    let origin = unsafe { v3(origin) }.to_array();
    match std::panic::catch_unwind(|| unsafe { Level::new(d, origin, layers, opening != 0) }) {
        Ok(Ok(l)) => Box::into_raw(Box::new(NmLevel(Arc::new(l)))),
        Ok(Err(why)) => {
            fail(NM_E_PARSE, format!("nm_level_create: {why}"));
            std::ptr::null_mut()
        }
        Err(_) => {
            fail(NM_E_PARSE, "nm_level_create: failed");
            std::ptr::null_mut()
        }
    }
}

/// Gives up the handle. The memory goes with the last world that shows the level.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_level_destroy(l: *mut NmLevel) {
    if !l.is_null() {
        drop(unsafe { Box::from_raw(l) });
    }
}

/// `out`: up to `count` of bytes held next to the bake, triangles, edges whose neighbour is looked up when asked for, colliders where all are.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_level_info(l: *const NmLevel, out: *mut i64, count: i32) -> i32 {
    let Some(l) = (unsafe { l.as_ref() }) else { return fail(NM_E_ARG, "null level") };
    let all = [l.0.bytes() as i64, l.0.len() as i64, l.0.looks as i64, l.0.odd as i64];
    let n = all.len().min(count.max(0) as usize);
    if out.is_null() || n == 0 {
        return fail(NM_E_ARG, "nm_level_info: no room");
    }
    unsafe { std::ptr::copy_nonoverlapping(all.as_ptr(), out, n) };
    n as i32
}

/// Shows a level in world `w`, next to whatever else is in it; null takes it out. `above`: NaN for everything, else only
/// what a body on a level floor can bump into, which is nothing walkable and nothing that stays below this height.
/// Costs nothing, so a doll can have a world of its own.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_world_set_level(w: *mut NmWorld, l: *const NmLevel, above: f32) -> i32 {
    let Some(w) = (unsafe { w.as_mut() }) else { return fail(NM_E_ARG, "null world") };
    w.col.view.level = unsafe { l.as_ref() }.map(|l| l.0.clone());
    w.col.view.above = above.is_finite().then_some(above);
    0
}

/// The floor of `nm_world_add_floor` without storing it, one per world: a second call moves it. `half` 0 removes it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_world_set_floor(w: *mut NmWorld, x: f32, y: f32, z: f32, half: f32) -> i32 {
    let Some(w) = (unsafe { w.as_mut() }) else { return fail(NM_E_ARG, "null world") };
    w.col.view.floor = Floor::new(Vec3::new(x, y, z), half);
    if half != 0.0 && w.col.view.floor.is_none() {
        return fail(NM_E_ARG, "nm_world_set_floor: not finite, or half not in 0 to 1e5");
    }
    0
}

/// Halves edges over 25 m. `gjk` puts the nearest point of a triangle together from its corners, and with corners a
/// hundred metres off the rounding is no longer small against the centimetre or two it has to tell apart: normals and depths
/// flicker and a doll wanders. An edge is split or not whatever triangle it is seen from, so neighbours still meet.
pub(crate) fn split<'a>(p: &'a [[f32; 3]], t: &'a [[u32; 3]], m: Vec<u8>) -> (Cow<'a, [[f32; 3]]>, Cow<'a, [[u32; 3]]>, Vec<u8>) {
    const LIMIT: f32 = 25.0;
    fn longest(p: &[[f32; 3]], t: [u32; 3]) -> (f32, usize) {
        let at = |k: usize| Vec3::from(p[t[k % 3] as usize]);
        (0..3).map(|k| (at(k).distance_squared(at(k + 1)), k)).fold((0.0, 0), |a, b| if b.0 > a.0 { b } else { a })
    }
    // `Collision` leaves out what is over 2 km, so that is not worth the pieces
    let long = |l: f32| l > LIMIT * LIMIT && l <= 2000.0 * 2000.0;
    if !t.iter().any(|&t| long(longest(p, t).0)) {
        return (p.into(), t.into(), m);
    }
    let (mut points, mut out, mut kinds) = (p.to_vec(), vec![], vec![]);
    for (k, &whole) in t.iter().enumerate() {
        let mut rest = vec![whole];
        while let Some(t) = rest.pop() {
            let (length, e) = longest(&points, t);
            if !long(length) {
                out.push(t);
                kinds.push(m.get(k).copied().unwrap_or(0));
                continue;
            }
            let (a, b, c) = (t[e], t[(e + 1) % 3], t[(e + 2) % 3]);
            let (x, y) = (points[a as usize], points[b as usize]);
            points.push(std::array::from_fn(|k| (x[k] + y[k]) * 0.5));
            let middle = points.len() as u32 - 1;
            rest.extend([[middle, b, c], [a, middle, c]]);
        }
    }
    (points.into(), out.into(), kinds)
}

/// The triangles whose bounds meet the box from `lo` to `hi`: nine floats each into `out`, which has room for `max`. Returns how
/// many there are, which can be more.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_world_get_triangles(w: *const NmWorld, lo: *const f32, hi: *const f32, out: *mut f32, max: i32) -> i32 {
    let Some(w) = (unsafe { w.as_ref() }) else { return fail(NM_E_ARG, "null world") };
    if lo.is_null() || hi.is_null() || max < 0 || out.is_null() && max > 0 {
        return fail(NM_E_ARG, "nm_world_get_triangles: null vector or no room");
    }
    let (lo, hi) = (unsafe { v3(lo) }, unsafe { v3(hi) });
    // Larger boxes would take the search through the cells of loose meshes for ever
    if !((hi - lo).cmpge(Vec3::ZERO).all() && (hi - lo).max_element() <= 100.0 && lo.abs().max_element() <= 1e6) {
        return fail(NM_E_ARG, "nm_world_get_triangles: bad box");
    }
    let all = w.col.near(lo, hi);
    for (k, t) in all.triangles().iter().take(max as usize).enumerate() {
        for (c, p) in t.iter().enumerate() {
            unsafe { put3(out.add(k * 9 + c * 3), *p) };
        }
    }
    all.triangles().len() as i32
}

/// Whether a triangle really reaches into a box, not only its bounds.
#[cfg(feature = "probe")]
fn touches(c: Vec3, e: Vec3, t: [Vec3; 3]) -> bool {
    let (v, e) = (t.map(|p| (p - c).as_dvec3()), e.as_dvec3());
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|a| a.as_dvec3());
    let sides = [v[1] - v[0], v[2] - v[1], v[0] - v[2]];
    let crossed = axes.iter().flat_map(|a| sides.map(|s| a.cross(s)));
    !crossed.chain(axes).chain([sides[0].cross(sides[1])]).any(|a| {
        let (p, r) = (v.map(|x| x.dot(a)), a.abs().dot(e));
        p[0].min(p[1]).min(p[2]) > r || p[0].max(p[1]).max(p[2]) < -r
    })
}

/// For tests: what the dolls' queries find in a box (`kind` 0) or on a line from `a` to `b` (1 segment, 2 ray, 3 ground),
/// as a number to compare worlds by. `count`: how many triangles, or hits.
#[cfg(feature = "probe")]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn nm_world_probe(w: *const NmWorld, kind: i32, a: *const f32, b: *const f32, count: *mut i32) -> u64 {
    let Some(w) = (unsafe { w.as_ref() }) else { return 0 };
    if a.is_null() || b.is_null() || count.is_null() {
        return 0;
    }
    let (a, b) = (unsafe { v3(a) }, unsafe { v3(b) });
    let (mut hash, mut found) = (14695981039346656037u64, 0);
    let mut add = |v: u32| hash = (hash ^ v as u64).wrapping_mul(1099511628211);
    let vec = |v: Vec3, add: &mut dyn FnMut(u32)| v.to_array().iter().for_each(|x| add((x + 0.0).to_bits()));
    let line = b - a;
    match kind {
        0 => {
            let (lo, hi) = (a.min(b), a.max(b));
            let still = delirium::bvh::Frame { rows: [Vec3::X, Vec3::Y, Vec3::Z], t: (lo + hi) * 0.5 };
            // Slots differ from world to world, but not where a new one begins
            let (mut last, mut slot, mut firsts) = (u32::MAX, 0, vec![]);
            for (t, m, dirs, mask, inst, poly) in w.col.tris_in_part(lo, hi, &still, &still, (lo - hi) * 0.5, (hi - lo) * 0.5) {
                // Meshes are searched in their own space, which spares some that only their boxes bring in here
                if !touches((lo + hi) * 0.5, (hi - lo) * 0.5, t) {
                    continue;
                }
                if inst != last {
                    (last, slot) = (inst, slot + 1);
                }
                t.iter().chain(&dirs).for_each(|&v| vec(v, &mut add));
                [m as u32, mask as u32, slot, firsts.contains(&poly.first) as u32].iter().for_each(|&v| add(v));
                firsts.push(poly.first);
                vec(poly.n, &mut add);
                for e in poly.edges {
                    match e {
                        Some((p, q, n)) => [p, q, n].iter().for_each(|&v| vec(v, &mut add)),
                        None => add(7),
                    }
                }
                found += 1;
            }
        }
        1 => {
            if let Some((p, n)) = w.col.segment(a, b) {
                vec(p, &mut add);
                vec(n, &mut add);
                found = 1;
            }
        }
        2 => {
            if let Some((t, n)) = w.col.cast(a, line.normalize_or_zero(), line.length()) {
                add(t.to_bits());
                vec(n, &mut add);
                found = 1;
            }
        }
        _ => {
            if let Some(z) = w.col.ground(a, line.length()) {
                add(z.to_bits());
                found = 1;
            }
        }
    }
    unsafe { *count = found };
    hash
}

"""9.11: map-versus-world overlap counted on the map's own cells.
The old score (analysis.score_map) resamples the map onto the 5 cm cells of the true grid after the rigid fit, and the fit moves the
map by a fraction of a cell (and turns it by 0.5 to 1 deg), so a one-cell wall lands on one or two true cells, whichever the nearest-
cell rule picks. Here the true surface is drawn into the map's grid instead (nothing is resampled), and the outline is the set of map
cells that the true surface passes through, with the surface taken as known to BAND_M (a lidar endpoint on it falls in any
cell within that distance): a face 2 mm from a cell border makes both neighbours outline cells."""
import numpy as np
import analysis as A

mc = A.mapcmp
BAND_M = 0.01     # sensors.xacro: lidar range resolution 0.01 m and noise stddev 0.01 m; the surface is known to no better than this


def surface_pts(world, step=0.005, band=BAND_M):
    """Points every 5 mm along the visible true surface: each edge between an outline cell and a reachable free cell, sampled; with
    band > 0 also the copies of every point moved band m along the normal both ways (the surface known to within band)."""
    tr = A.truth(world)
    outline, reach = mc.visible_outline(tr, A.mw.A)
    res, pts = tr[1], []
    for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        mid = mc.centres(tr, outline & np.roll(reach, (-dr, -dc), axis=(0, 1))) + 0.5 * res * np.array([dc, dr])
        for o in np.arange(-res / 2 + step / 2, res / 2, step):
            for t in ((0.0,) if band == 0 else (-band, 0.0, band)):
                pts.append(mid + o * np.array([abs(dr), abs(dc)]) + t * np.array([dc, dr]))     # an edge between rows (dr) runs along x
    return np.vstack(pts)


def cells_of(pts, pose, slam):
    """Map cells (col, row) of world points, for the map placed at pose; the cells beyond the grid are returned too."""
    local = (pts - np.asarray(pose)[:2]) @ mc.registration.rot(pose[2])      # world -> map frame
    return np.floor((local - slam[2]) / slam[1]).astype(int).T


def native_iou(world, map_yaml, pose, pts=None, band=BAND_M):
    """IoU, precision and recall of the mapped occupied cells against the map cells the true surface passes through, with the
    map placed in the world at pose (the rigid fit). The comparison is on the map's grid; a cell of the surface that lies beyond
    the grid even for the surface itself (no band) is a missed cell, one that only the band reaches is not counted (the grid
    ends at the last hit, so a face at its edge puts the band across it). pose None (no fit) or no occupied cell: all 0."""
    slam = mc.load(map_yaml)
    occ = slam[0] == mc.OCC
    if pose is None or not occ.any():
        return dict(iou=0.0, precision=0.0, recall=0.0, mapped_per_outline=0.0)
    H, W = occ.shape
    inside = lambda c, r: (r >= 0) & (r < H) & (c >= 0) & (c < W)
    cc, rr = cells_of(surface_pts(world, band=band) if pts is None else pts, pose, slam)
    ok = inside(cc, rr)
    out = np.zeros((H, W), bool)
    out[rr[ok], cc[ok]] = True
    c0, r0 = cells_of(surface_pts(world, band=0.0) if pts is None else pts[:0], pose, slam)
    off = len(set(zip(c0[~inside(c0, r0)].tolist(), r0[~inside(c0, r0)].tolist())))
    hit, n_out = (occ & out).sum(), out.sum() + off
    return dict(iou=hit / ((occ | out).sum() + off), precision=hit / occ.sum(), recall=hit / n_out, mapped_per_outline=occ.sum() / n_out)


if __name__ == '__main__':
    # a map that is the true outline drawn on its own grid scores 1; moved one cell (5 cm) it scores far lower; no fit scores 0
    import tempfile, pathlib
    w, res = 'room', 0.05
    pts = surface_pts(w)
    lo = np.floor(pts.min(0) / res - 2) * res + 0.0137          # a grid that is not aligned with the world
    n = np.ceil((pts.max(0) - lo) / res).astype(int) + 2
    img = np.full((n[1], n[0]), 254, np.uint8)
    c, r = np.floor((pts - lo) / res).astype(int).T
    img[r, c] = 0
    d = pathlib.Path(tempfile.mkdtemp())
    (d / 'm.pgm').write_bytes(b'P5 %d %d 255\n' % (n[0], n[1]) + img[::-1].tobytes())
    (d / 'm.yaml').write_text(f'image: m.pgm\nresolution: {res}\norigin: [{lo[0]}, {lo[1]}, 0]\n')
    s = native_iou(w, d / 'm.yaml', np.zeros(3), pts)
    assert s['iou'] == 1.0, s
    s1 = native_iou(w, d / 'm.yaml', np.array([res, 0, 0.0]), pts)
    assert s1['iou'] < 0.6, s1
    assert native_iou(w, d / 'm.yaml', None)['iou'] == 0.0
    print('ok', s['iou'], round(s1['iou'], 3))

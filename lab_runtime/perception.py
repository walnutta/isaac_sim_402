"""Camera-based vessel localisation for the stir step.

A fixed overhead camera renders an instance-segmentation mask and a depth image. The vessel's
rim is its surface closest to the camera, so the rim ring is the masked pixels within a few
millimetres of the minimum depth. A circle fitted to that ring gives the opening's centre in
pixels, which is back-projected to world coordinates with the camera's pinhole model and the
measured depth. The simulator's true pose is used only to report the detection error.
"""
import math
import numpy as np

CAMERA_PATH = '/World/BenchOverheadCamera'


def fit_circle(points):
    """Algebraic least-squares circle fit with two rounds of outlier rejection (e.g. the spout)."""
    pts = np.asarray(points, dtype=float)
    keep = np.ones(len(pts), bool)
    for _ in range(3):
        x, y = pts[keep, 0], pts[keep, 1]
        a = np.column_stack([x, y, np.ones_like(x)])
        b = x * x + y * y
        c, *_ = np.linalg.lstsq(a, b, rcond=None)
        cx, cy = c[0] / 2, c[1] / 2
        r = math.sqrt(max(c[2] + cx * cx + cy * cy, 0.))
        residual = np.abs(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) - r)
        keep = residual < max(1.5, 2.5 * np.median(residual[keep]))
    return cx, cy, r, int(keep.sum())


def rim_center_pixels(mask, depth, band_m=.004):
    """Centre of the vessel opening in pixel coordinates from its mask and depth image."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 30: raise RuntimeError(f'Vessel not visible to the camera ({len(xs)} pixels)')
    z = depth[ys, xs]
    finite = np.isfinite(z) & (z > 0)
    ys, xs, z = ys[finite], xs[finite], z[finite]
    rim = z <= z.min() + band_m
    if rim.sum() < 20: raise RuntimeError('Too few rim pixels to fit the opening')
    cx, cy, r, used = fit_circle(np.column_stack([xs[rim], ys[rim]]))
    return {'u': cx, 'v': cy, 'radius_px': r, 'rim_pixels': used, 'rim_depth_m': float(np.median(z[rim]))}


def pixel_to_world(u, v, depth_m, camera_to_world, focal_mm, h_aperture_mm, width, height):
    """Back-project an image point at a z-depth (distance to image plane) into world coordinates.
    USD cameras look down their local -Z with +Y up; image v grows downward."""
    fx = focal_mm / h_aperture_mm * width
    fy = fx  # square pixels
    x = (u + .5 - width / 2) / fx * depth_m
    y = -(v + .5 - height / 2) / fy * depth_m
    return (np.asarray(camera_to_world) @ np.array([x, y, -depth_m, 1.]))[:3]


async def detect_vessel_center(stage, name='beaker', eye=(-3.45, -4.05, 1.95), target=None,
                               resolution=(640, 480), focal_mm=18.):
    """Render the overhead camera once and locate the opening of /World/<name>."""
    import omni.kit.app
    import omni.timeline
    import omni.replicator.core as rep
    from pxr import Gf, UsdGeom
    # The camera sensor only renders while the timeline plays; reading it on a stopped timeline
    # blocked Kit's main thread indefinitely (needed a simulator restart).
    if not omni.timeline.get_timeline_interface().is_playing():
        raise RuntimeError('Camera detection needs the simulation playing')
    target = target or (eye[0], eye[1], 0.)
    camera = UsdGeom.Camera.Define(stage, CAMERA_PATH)
    camera.GetFocalLengthAttr().Set(focal_mm)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 20))
    UsdGeom.Xformable(camera).MakeMatrixXform().Set(
        Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 1, 0)).GetInverse())
    width, height = resolution
    product = rep.create.render_product(CAMERA_PATH, resolution)
    seg = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation', init_params={'colorize': False})
    dep = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    seg.attach([product]); dep.attach([product])
    try:
        app = omni.kit.app.get_app()
        ids = depth = None
        for _ in range(20):
            await app.next_update_async()
            await rep.orchestrator.step_async(rt_subframes=1, pause_timeline=False)
            s, d = seg.get_data(), dep.get_data()
            if s is not None and d is not None and getattr(d, 'size', 0) and s.get('data') is not None and s['data'].size:
                ids, labels, depth = s['data'], s['info']['idToLabels'], np.asarray(d)
                if any(str(p).startswith('/World/' + name) for p in labels.values()): break
        if ids is None: raise RuntimeError('Overhead camera produced no data')
        wanted = [int(k) for k, p in labels.items() if str(p).startswith('/World/' + name)]
        mask = np.isin(ids, wanted)
        rim = rim_center_pixels(mask, depth)
        h_ap = float(camera.GetHorizontalApertureAttr().Get())
        cam_to_world = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(camera.GetPrim())).T
        world = pixel_to_world(rim['u'], rim['v'], rim['rim_depth_m'], cam_to_world, focal_mm, h_ap, width, height)
        radius_m = rim['radius_px'] * rim['rim_depth_m'] / (focal_mm / h_ap * width)
    finally:
        seg.detach(); dep.detach()
        try: product.destroy()
        except Exception: pass
    prim = stage.GetPrimAtPath('/World/' + name)
    truth = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).T[:3, 3]
    return {'center_m': world.tolist(), 'opening_radius_m': radius_m, 'pixels': int(mask.sum()), **rim,
            'camera': {'path': CAMERA_PATH, 'eye_m': list(eye), 'resolution': list(resolution), 'focal_mm': focal_mm},
            'true_center_xy_m': truth[:2].tolist(),
            'xy_error_mm': float(np.linalg.norm(world[:2] - truth[:2]) * 1000)}

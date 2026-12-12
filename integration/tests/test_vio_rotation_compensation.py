"""Rotation-curvature input compensation for the pinned frontend and the audit."""
import math
import os
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, os.environ.get('VIO_SOURCE_DIR', str(HERE.parent.parent/'vio')))
try:
    import numpy as np
    import cv2
except ImportError:  # pragma: no cover
    np = cv2 = None

F, W, H = 205.4696, 320, 240


def pair(deg_s, axis, shift_px=(0., 0.)):
    """prev, gray (pure camera rotation about an image axis + a ground shift), frontend gyro."""
    prev = cv2.GaussianBlur(np.random.default_rng(7).integers(0, 256, (H, W), dtype=np.uint8), (3, 3), 0)
    th = math.radians(deg_s)*.1
    c, s = math.cos(th), math.sin(th)
    r = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]) if axis == 'y' else np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    k = np.array([[F, 0, W/2], [0, F, H/2], [0, 0, 1.]])
    t = np.array([[1, 0, shift_px[0]], [0, 1, shift_px[1]], [0, 0, 1.]])
    gray = cv2.warpPerspective(prev, k@r@np.linalg.inv(k)@t, (W, H), borderMode=cv2.BORDER_REFLECT)
    gyro = [math.radians(deg_s), 0., 0.] if axis == 'y' else [0., -math.radians(deg_s), 0.]
    return prev, gray, gyro


@unittest.skipIf(np is None, 'NumPy/OpenCV required')
class RotationCompensationTests(unittest.TestCase):
    def test_centre_is_a_fixed_point_and_no_rotation_is_identity(self):
        from vio_rotation_compensation import curvature_homography, compensate_rotation
        m = curvature_homography((H, W), [.4, -.3, .1], F, .1)
        c = m@[W/2, H/2, 1.]
        self.assertAlmostEqual(c[0]/c[2], W/2, places=9)
        self.assertAlmostEqual(c[1]/c[2], H/2, places=9)
        img = np.zeros((H, W), np.uint8)
        self.assertIs(compensate_rotation(img, [0., 0., 1.], F, .1), img)   # yaw only: in-plane, nothing to do
        self.assertIs(compensate_rotation(img, [.1, 0., 0.], F, 0.), img)
        self.assertIsNone(compensate_rotation(None, [.1, 0., 0.], F, .1))

    def test_frontend_centre_flow_unbiased_under_fast_roll(self):
        # 20261212-tfx3 t 66.3: a roll onset biased the frontend flow ~2 px across the roll axis.
        from vio_frontend import FlowFrontend
        from vio_rotation_compensation import compensate_rotation
        shift = (1.5, -2.0)              # ground motion in px between the frames
        errors = {}
        for comp in (False, True):
            worst = 0.
            for deg_s, axis in ((25, 'y'), (25, 'x'), (-25, 'y'), (-25, 'x')):
                prev, gray, gyro = pair(deg_s, axis, shift)
                fe = FlowFrontend(F)
                fe.process(prev, 0., 5., gyro, np.eye(3))
                if comp:
                    fe.prev = compensate_rotation(fe.prev, gyro, F, .1)
                res = fe.process(gray, .1, 5., gyro, np.eye(3))
                self.assertIsNotNone(res)
                # v_cam = -(depth/f)*(flow - f*gyro); translation-only flow is `shift` per 0.1 s
                expected = -(5./F)*np.array(shift)/.1
                v_cam = np.array([res.v_xy[1], -res.v_xy[0]])  # NED with R=I: v_body=[-v_cam1, v_cam0]
                worst = max(worst, float(np.abs(v_cam-expected).max()*F*.1/5.))   # px per frame
            errors[comp] = worst
        self.assertLess(errors[True], .3, errors)
        self.assertLess(errors[True], errors[False], errors)

    def test_audit_keeps_support_with_compensation(self):
        from vio_quality_gate import measure_distributed_flow
        prev, gray, gyro = pair(30, 'y', (1., 1.))
        self.assertLess(min(measure_distributed_flow(prev, gray, .1)['span']), .8)
        self.assertGreater(min(measure_distributed_flow(prev, gray, .1, None, gyro, F)['span']), .9)

    def test_support_maps_back_to_the_real_previous_frame(self):
        from vio_rotation_compensation import curvature_homography, to_uncompensated
        gyro = [math.radians(60), math.radians(-40), 0.]
        pts = np.array([[0., 0.], [319., 239.], [160., 120.], [300., 20.]])
        fwd = cv2.perspectiveTransform(pts.reshape(-1, 1, 2), curvature_homography((H, W), gyro, F, .1)).reshape(-1, 2)
        self.assertGreater(np.abs(fwd-pts).max(), 3.)
        self.assertLess(np.abs(to_uncompensated(fwd, (H, W), gyro, F, .1)-pts).max(), 1e-6)
        self.assertIs(to_uncompensated(pts, (H, W), [0., 0., 1.], F, .1), pts)

    def test_compensation_does_not_inflate_a_narrow_support_band(self):
        # Independent review 2026-12-12: span measured in compensated coordinates was stretched
        # (+11 % at 60 deg/s), so a 0.37 band could pass the 0.4 threshold.
        from vio_quality_gate import measure_distributed_flow
        band = np.full((H, W), 128, np.uint8)
        rows = slice(int(.30*H), int(.70*H))     # texture only in 40 % of the height
        band[rows] = cv2.GaussianBlur(np.random.default_rng(11).integers(0, 256, (H, W), dtype=np.uint8), (3, 3), 0)[rows]
        for gyro in ([math.radians(60), 0., 0.], [math.radians(90), 0., 0.]):
            with self.subTest(gyro=gyro):
                th = gyro[0]*.1
                c, s = math.cos(th), math.sin(th)
                k = np.array([[F, 0, W/2], [0, F, H/2], [0, 0, 1.]])
                r = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
                gray = cv2.warpPerspective(band, k@r@np.linalg.inv(k), (W, H), borderMode=cv2.BORDER_REPLICATE)
                m = measure_distributed_flow(band, gray, .1, None, gyro, F)
                self.assertTrue(m.get('measured'), m)
                # real extent 0.40 (measured 0.396-0.398); compensated coordinates gave 0.425
                self.assertLessEqual(m['span'][1], .405, m)

    def test_audit_pair_in_a_worker_process_matches_in_process(self):
        import multiprocessing
        from concurrent.futures import ProcessPoolExecutor
        from vio_quality_gate import audit_pair, audit_warm_up, audit_worker_init, measure_distributed_flow
        prev, gray, gyro = pair(20, 'x', (2., 0.))
        local = measure_distributed_flow(prev, gray, .1, None, gyro, F)
        with ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn'), initializer=audit_worker_init) as pool:
            self.assertNotEqual(pool.submit(audit_warm_up).result(timeout=120), os.getpid())
            measured, periods, wall, cpu = pool.submit(audit_pair, prev, gray, .1, None, np.asarray(gyro), F).result(timeout=60)
        self.assertEqual(measured['cells'], local['cells'])
        self.assertEqual(measured['span'], local['span'])
        self.assertGreaterEqual(wall, 0.)
        self.assertIsInstance(periods, list)


if __name__ == '__main__':
    unittest.main()

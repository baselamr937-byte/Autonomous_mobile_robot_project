import unittest
import cv2
import numpy as np
from calibrate_camera import ground, intrinsics, world_rows, corners


class CalibrationTests(unittest.TestCase):
    def test_lens(self):
        K = np.array([[280.,0,160],[0,280,120],[0,0,1.]])
        D = np.array([-.13,.03,.001,.002,0.])
        board = np.zeros((54, 3), np.float32)
        board[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2)*.018
        views = []
        for i in range(16):
            r = np.array([.3*np.cos(i),.35*np.sin(i),.05*i])
            t = np.array([-.15+.05*(i%4),-.12+.04*(i//4),.45+.03*(i%3)])
            views.append(cv2.projectPoints(board, r, t, K, D)[0])
        lens = intrinsics(views, (320,240))
        np.testing.assert_allclose(lens['K'], K, atol=.01)
        with self.assertRaises(ValueError):
            intrinsics(views[:5], (320,240))

    def test_ground(self):
        xy = world_rows([.35,.85,1.70,.45,1.20])
        H = np.array([[160.,160,0],[0,14,59],[0,1.,0]])
        pts = cv2.perspectiveTransform(xy[:,None], H)[:,0]
        cfg, errors = ground(pts, (320,240))
        self.assertLess(max(errors), 1e-5)
        self.assertEqual(cfg['near']['lookahead_m'], .45)
        self.assertEqual(cfg['far']['lookahead_m'], 1.2)
        pts[-1,0] += 20
        with self.assertRaises(ValueError):
            ground(pts, (320,240))

    def test_board(self):
        squares = (np.indices((7,10)).sum(axis=0)%2*255).astype(np.uint8)
        image = np.pad(np.kron(squares, np.ones((20,20), np.uint8)), 28, constant_values=255)
        self.assertEqual(len(corners(cv2.cvtColor(image, cv2.COLOR_GRAY2BGR))), 54)


if __name__ == '__main__':
    unittest.main()

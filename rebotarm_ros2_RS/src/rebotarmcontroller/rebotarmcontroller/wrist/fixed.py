"""Register a fixed RGB-D camera against the same A4 board as the wrist.

A and B define the board pose in the base. C is a held-out check, never used
in the fit. A second, fresh RGB-D observation checks the camera transform.
"""
import cv2
import numpy as np

from .calibration import Calibration, board_points, require, transform


ANCHORS = (0, 8, 45)


def draw_anchors(preview, pixels):
    for index, label in zip(ANCHORS, 'ABC'):
        x, y = np.rint(pixels[index]).astype(int)
        center = (min(max(17, x), preview.shape[1]-18), y-22 if y > 40 else y+22)
        cv2.circle(preview, (x, y), 5, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.circle(preview, center, 14, (42, 39, 30), -1, cv2.LINE_AA)
        cv2.putText(preview, label, (center[0]-7, center[1]+7), cv2.FONT_HERSHEY_SIMPLEX,
                    .65, (245, 255, 255), 2, cv2.LINE_AA)


def reference(request):
    points = board_points(request.square_mm).astype(float)
    anchors = np.array(request.reference_xy_mm, float)
    require(anchors.size == 6 and np.isfinite(anchors).all() and
            -.2 <= request.table_z_mm/1000 <= .25 and 0 <= request.board_height_mm <= 40,
            'fixed_reference')
    a, b, c = anchors.reshape(3, 2)/1000
    length = np.linalg.norm(b-a)
    require(abs(length - 8*request.square_mm/1000) <= .003, 'fixed_reference')
    x, y = (b-a)/length
    rotation = np.array([[x, y, 0], [y, -x, 0], [0, 0, -1.]])
    origin = np.r_[a, (request.table_z_mm+request.board_height_mm)/1000] - rotation @ points[0]
    require(.10 <= origin[0] <= .55 and abs(origin[1]) <= .40, 'fixed_reference')
    check = np.linalg.norm((rotation @ points[ANCHORS[2]] + origin)[:2] - c)*1000
    require(check <= 4., 'fixed_check')
    return points, transform(rotation, origin), float(check)


def solve_fixed(request, pixels, depth):
    from scipy.optimize import least_squares

    points, base_board, check = reference(request)
    k, d = depth.intrinsic, depth.distortion
    z = depth.metres
    distances = []
    for u, v in np.rint(pixels).astype(int):
        region = z[v-3:v+4, u-3:u+4]
        valid = region[(region > .18) & (region < 1.35)]
        distances.append(np.median(valid) if len(valid) >= 20 else np.nan)
    distances = np.array(distances, float)
    ok, r, t = cv2.solvePnP(points, pixels, k, d)
    require(ok and t[2, 0] > 0, 'extrinsic')
    # A planar PnP pose alone can be ambiguous at low incidence. Fit the
    # reprojection and the optical Z measured around each corner together.
    mask = np.isfinite(distances)
    require(mask.sum() >= 41, 'depth_sparse')

    def residual(p):
        camera_z = points @ cv2.Rodrigues(p[:3])[0][2] + p[5]
        uv = cv2.projectPoints(points, p[:3], p[3:], k, d)[0].reshape(-1, 2)
        return np.r_[((uv - pixels)/.4).ravel(), (camera_z-distances)[mask]/.002]

    fit = least_squares(residual, np.r_[r.ravel(), t.ravel()], loss='soft_l1', max_nfev=60)
    require(fit.success and np.isfinite(fit.x).all(), 'extrinsic')
    camera_board = transform(fit.x[:3], fit.x[3:])
    predicted = points @ camera_board[2, :3] + camera_board[2, 3]
    depth_mm = float(np.quantile(abs((distances-predicted)[mask]), .9)*1000)
    rms = float(np.sqrt(np.mean(np.sum((fit.fun[:108]*.4).reshape(-1, 2)**2, axis=1))))
    require(depth_mm <= 5. and rms <= .85, 'fixed_fit')
    cal = Calibration(z.shape[::-1], request.square_mm, request.board_height_mm, k, d, None,
                      base_board, dict(count=1, rms_px=rms, max_mm=depth_mm, fit_px=rms,
                                       check_mm=check, reference_xy_mm=list(request.reference_xy_mm)),
                      base_board @ np.linalg.inv(camera_board))
    cal.validate()
    return cal


def verify_fixed(draft, current, pixels):
    require(draft.size == current.size and draft.square_mm == current.square_mm
            and draft.board_height_mm == current.board_height_mm
            and np.allclose(draft.base_board, current.base_board)
            and draft.metrics['reference_xy_mm'] == current.metrics['reference_xy_mm'],
            'board_changed')
    points = board_points(draft.square_mm).astype(float)
    camera_board = np.linalg.inv(draft.base_camera) @ draft.base_board
    uv = cv2.projectPoints(points, cv2.Rodrigues(camera_board[:3, :3])[0], camera_board[:3, 3],
                           draft.intrinsic, draft.distortion)[0].reshape(-1, 2)
    px = float(np.sqrt(np.mean(np.sum((uv-pixels)**2, axis=1))))
    delta = current.base_camera @ camera_board - draft.base_board
    mm = float(np.max(np.linalg.norm(points @ delta[:3, :3].T + delta[:3, 3], axis=1))*1000)
    require(mm <= 4. and px <= 1., 'verification')
    draft.metrics.update(count=2, verify_mm=max(mm, draft.metrics['check_mm']), verify_px=px)

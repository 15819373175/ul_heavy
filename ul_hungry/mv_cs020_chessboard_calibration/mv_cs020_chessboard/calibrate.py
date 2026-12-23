#!/usr/bin/env python3
"""Offline chessboard calibration for MV-CS020-10UC. Capture with Hikrobot MVS."""
import argparse
import csv
import hashlib
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

EXTENSIONS = {'.jpg', '.jpeg', '.png', '.bmp', '.tif', '.tiff'}


def object_points(cols, rows, spacing):
    pts = np.zeros((cols * rows, 3), np.float32)
    pts[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * spacing
    return pts


def read_image(path):
    return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_COLOR)


def write_image(path, image):
    ok, buf = cv2.imencode('.png', image)
    if not ok:
        raise RuntimeError('Cannot encode image: ' + str(path))
    buf.tofile(str(path))


def detect(gray, pattern):
    if hasattr(cv2, 'findChessboardCornersSB'):
        ok, corners = cv2.findChessboardCornersSB(
            gray, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            return True, corners
    ok, corners = cv2.findChessboardCorners(
        gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        corners = cv2.cornerSubPix(
            gray, corners, (7, 7), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 50, 0.001))
    return ok, corners


def scan(folder, group, args):
    paths = sorted(p for p in folder.iterdir()
                   if p.is_file() and p.suffix.lower() in EXTENSIONS)
    if not paths:
        raise ValueError('No supported images in: ' + str(folder))
    views, failures = [], []
    for path in paths:
        img = read_image(path)
        if img is None:
            raise ValueError('Unreadable image: ' + str(path))
        h, w = img.shape[:2]
        if (w, h) != (args.width, args.height):
            raise ValueError('{} is {}x{}, expected {}x{}. Do not mix resolutions or '
                             'silently resize images.'.format(
                                 path, w, h, args.width, args.height))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, pts = detect(gray, (args.cols, args.rows))
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if not ok or len(pts) != args.cols * args.rows:
            print('[FAIL] ' + str(path), flush=True)
            failures.append({'group': group, 'path': str(path.resolve()),
                             'sha256': digest, 'status': 'corners_not_found'})
            continue
        print('[OK] {}: {} corners'.format(path.name, len(pts)), flush=True)
        views.append({'path': path, 'points': pts, 'group': group, 'sha256': digest})
    return views, failures


def errors(obj, pts, rvec, tvec, matrix, distortion):
    projected = cv2.projectPoints(obj, rvec, tvec, matrix, distortion)[0]
    distances = np.linalg.norm(pts.reshape(-1, 2) - projected.reshape(-1, 2), axis=1)
    return distances, projected


def summarize(distances):
    if not distances:
        return None
    values = np.concatenate(distances)
    return {'mean_px': float(values.mean()),
            'rms_px': float(np.sqrt(np.mean(values ** 2))),
            'p95_px': float(np.percentile(values, 95)),
            'max_px': float(values.max()), 'point_count': int(values.size)}


def solve(views, validation, args):
    obj = object_points(args.cols, args.rows, args.square_mm)
    flags = 0 if args.estimate_k3 else cv2.CALIB_FIX_K3
    rms, matrix, distortion, rotations, translations = cv2.calibrateCamera(
        [obj.copy() for _ in views], [v['points'] for v in views],
        (args.width, args.height), None, None, flags=flags,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 100, 1e-9))
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all():
        raise ValueError('Non-finite calibration result. Check image quality and pose diversity.')
    if matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
        raise ValueError('Invalid focal lengths.')
    distances_by_group = {'train': [], 'validation': []}
    records, tilts = [], []
    for view, rvec, tvec in zip(views, rotations, translations):
        view['pose'] = (rvec, tvec)
    for view in validation:
        # Intrinsics remain fixed. Only this board's pose is estimated.
        ok, rvec, tvec = cv2.solvePnP(obj, view['points'], matrix, distortion,
                                    flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or not np.isfinite(tvec).all() or tvec[2, 0] <= 0:
            raise ValueError('Validation pose estimation failed: ' + str(view['path']))
        view['pose'] = (rvec, tvec)
    for view in views + validation:
        rvec, tvec = view['pose']
        d, projected = errors(obj, view['points'], rvec, tvec, matrix, distortion)
        view['projected'] = projected
        distances_by_group[view['group']].append(d)
        rotation = cv2.Rodrigues(rvec)[0]
        tilt = math.degrees(math.acos(float(np.clip(abs(rotation[2, 2]), 0, 1))))
        if view['group'] == 'train':
            tilts.append(tilt)
        records.append({'group': view['group'], 'path': str(view['path'].resolve()),
                        'sha256': view['sha256'], 'status': 'ok',
                        'mean_px': float(d.mean()),
                        'rms_px': float(np.sqrt(np.mean(d ** 2))),
                        'max_px': float(d.max()), 'tilt_deg': tilt})
    points = np.concatenate([v['points'].reshape(-1, 2) for v in views])
    coverage = cv2.contourArea(cv2.convexHull(points)) / (args.width * args.height)
    return matrix, distortion, {
        'opencv_version': cv2.__version__, 'opencv_rms_px': float(rms),
        'train': summarize(distances_by_group['train']),
        'validation': summarize(distances_by_group['validation']),
        'train_valid_images': len(views), 'validation_valid_images': len(validation),
        'corner_convex_hull_fraction': float(coverage),
        'train_max_tilt_deg': float(max(tilts)),
        'estimate_k3': bool(args.estimate_k3), 'records': records}


def export(output, views, validation, matrix, distortion, report, failures, args):
    output.mkdir(parents=True, exist_ok=False)
    report['created_at'] = datetime.now().astimezone().isoformat()
    report['image_size'] = [args.width, args.height]
    report['pattern_inner_corners'] = [args.cols, args.rows]
    report['square_size_mm'] = args.square_mm
    report['camera_matrix'] = matrix.tolist()
    report['distort_coeffs'] = distortion.reshape(-1).tolist()
    report['failed_detections'] = failures
    report['notes'] = [
        'Training and validation images must share the same lens, focus and image geometry.',
        'Validation uses fixed K and D and estimates only each image board pose.',
        'Small reprojection error alone does not prove metric accuracy.',
        'No gimbal or muzzle extrinsics are estimated. Pose translations use millimeters.']
    if report['train_max_tilt_deg'] < 15:
        report['notes'].append('Few tilted views: capture additional yaw and pitch variation.')
    if report['train']['mean_px'] > 0.5:
        report['notes'].append('Training mean error exceeds 0.5 px; inspect captures and board.')
    if not validation:
        report['notes'].append('No valid independent validation images; validation is incomplete.')
    (output / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    yaml = ('# MV-CS020-10UC chessboard intrinsics; NOT camera-to-gimbal extrinsics\n'
            '# Row-major K; distortion order: k1,k2,p1,p2,k3\n'
            '# mean_error_px is mean Euclidean point distance; rms_error_px is RMS\n'
            'image_width: {}\nimage_height: {}\npattern_cols: {}\npattern_rows: {}\n'
            'square_size_mm: {}\ncamera_matrix: {}\ndistort_coeffs: {}\n'
            'mean_error_px: {:.9g}\nrms_error_px: {:.9g}\n').format(
                args.width, args.height, args.cols, args.rows, args.square_mm,
                json.dumps(matrix.reshape(-1).tolist()),
                json.dumps(distortion.reshape(-1).tolist()),
                report['train']['mean_px'], report['train']['rms_px'])
    (output / 'intrinsics.yaml').write_text(yaml, encoding='utf-8')
    with (output / 'per_image.csv').open('w', newline='', encoding='utf-8-sig') as handle:
        fields = ['group', 'path', 'sha256', 'status', 'mean_px', 'rms_px', 'max_px', 'tilt_deg']
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(report['records'] + failures)
    overlay_dir = output / 'overlays'
    overlay_dir.mkdir()
    for index, view in enumerate(views + validation, 1):
        image = read_image(view['path'])
        cv2.drawChessboardCorners(image, (args.cols, args.rows), view['points'], True)
        for x, y in view['projected'].reshape(-1, 2):
            cv2.drawMarker(image, (round(float(x)), round(float(y))),
                           (0, 0, 255), cv2.MARKER_CROSS, 7, 1)
        write_image(overlay_dir / '{}_{:03d}.png'.format(view['group'], index), image)
    for index, view in enumerate((validation or views)[:3], 1):
        image = read_image(view['path'])
        corrected = cv2.undistort(image, matrix, distortion, None, matrix)
        # Full size, same K, no ROI crop. For inspection only; do not calibrate these again.
        write_image(output / 'undistorted_{:02d}.png'.format(index), corrected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', type=Path, default=Path('data/train'))
    parser.add_argument('--validation', type=Path, help='Independent images; never used to fit intrinsics')
    parser.add_argument('--output', type=Path, help='New output folder; existing folders are refused')
    parser.add_argument('--cols', type=int, default=11, help='INNER corners along the long side')
    parser.add_argument('--rows', type=int, default=8, help='INNER corners along the short side')
    parser.add_argument('--square-mm', type=float, default=30.0)
    parser.add_argument('--width', type=int, default=1624)
    parser.add_argument('--height', type=int, default=1240)
    parser.add_argument('--estimate-k3', action='store_true', help='Estimate k3 instead of fixing it to zero')
    args = parser.parse_args()
    if min(args.cols, args.rows) < 3 or min(args.width, args.height) < 1:
        parser.error('Invalid board or image dimensions')
    if not math.isfinite(args.square_mm) or args.square_mm <= 0:
        parser.error('--square-mm must be finite and positive')
    for folder in [args.images] + ([args.validation] if args.validation else []):
        if not folder.is_dir():
            parser.error('Image folder does not exist: ' + str(folder))
    if args.validation and args.images.resolve() == args.validation.resolve():
        parser.error('Training and validation must use different folders')
    output = args.output or Path('results') / datetime.now().strftime('run_%Y%m%d_%H%M%S_%f')
    if output.exists():
        parser.error('Output already exists; choose a new folder: ' + str(output))
    views, failures = scan(args.images, 'train', args)
    if len(views) < 10:
        raise ValueError('Only {} usable images. Need at least 10; recommend 25-35 varied views. '
                         'Expected {}x{} INNER corners.'.format(len(views), args.cols, args.rows))
    validation, validation_failures = scan(args.validation, 'validation', args) if args.validation else ([], [])
    overlap = {v['sha256'] for v in views}.intersection(v['sha256'] for v in validation)
    if overlap:
        raise ValueError('Identical file bytes appear in training and validation. Use independent captures.')
    matrix, distortion, report = solve(views, validation, args)
    export(output, views, validation, matrix, distortion, report,
           failures + validation_failures, args)
    print('\nTraining mean: {:.4f} px; RMS: {:.4f} px'.format(
        report['train']['mean_px'], report['train']['rms_px']))
    if report['validation']:
        print('Validation mean: {:.4f} px; RMS: {:.4f} px'.format(
            report['validation']['mean_px'], report['validation']['rms_px']))
    else:
        print('Independent validation is incomplete.')
    print('K =\n' + str(matrix))
    print('D = ' + str(distortion.reshape(-1)))
    print('Saved: ' + str(output.resolve()))
    print('Inspect per_image.csv, overlays and validation before using intrinsics.yaml.')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, RuntimeError, OSError, cv2.error) as exc:
        print('ERROR: ' + str(exc), file=sys.stderr)
        sys.exit(1)

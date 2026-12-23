#!/usr/bin/env python3
"""Interactive chessboard capture helper (Hikrobot USB3 camera via MVS SDK).

Run from the project root with the MVS SDK library path, e.g.:

  cd /home/robomaster/ul_heavy/mv_cs020_chessboard_calibration
  LD_LIBRARY_PATH=/opt/MVS/lib/64 python3 capture_dataset.py \
      --out mv_cs020_chessboard/data/train --split train --count 30 \
      --exposure 50000 --gain 20

For each shot: press Enter, the frame is grabbed, checked with the same
detector as calibrate.py (11x8 inner corners), and saved as original
1624x1240 Mono8 PNG. Close MVS first: only one process can open the camera.
"""
import argparse
import sys
import time
from ctypes import *
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, "/opt/MVS/Samples/64/Python/MvImport")
from MvCameraControl_class import *


def detect(gray, pattern):
    if hasattr(cv2, "findChessboardCornersSB"):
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


class Camera:
    def __init__(self, exposure_us, gain_db, width, height):
        self.width = width
        self.height = height
        MvCamera.MV_CC_Initialize()
        dev_list = MV_CC_DEVICE_INFO_LIST()
        ret = MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE, dev_list)
        if ret != 0 or dev_list.nDeviceNum == 0:
            raise RuntimeError("no USB3 camera found (ret=0x%x num=%d)" % (
                ret, dev_list.nDeviceNum))
        self.cam = MvCamera()
        info = cast(dev_list.pDeviceInfo[0], POINTER(MV_CC_DEVICE_INFO)).contents
        ret = self.cam.MV_CC_CreateHandle(info)
        if ret != 0:
            raise RuntimeError("create handle failed ret=0x%x" % ret)
        ret = self.cam.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0)
        if ret != 0:
            raise RuntimeError(
                "open device failed ret=0x%x (close MVS / other capture first; "
                "0x80000203 means camera busy)" % ret)
        self.cam.MV_CC_SetEnumValue("TriggerMode", MV_TRIGGER_MODE_OFF)
        self.cam.MV_CC_SetEnumValue("ExposureAuto", 0)
        self.cam.MV_CC_SetEnumValue("GainAuto", 0)
        # 0x01080001 = PixelType_Gvsp_Mono8
        ret = self.cam.MV_CC_SetEnumValue("PixelFormat", 0x01080001)
        if ret != 0:
            print("warning: set PixelFormat=Mono8 ret=0x%x" % ret)
        ret = self.cam.MV_CC_SetFloatValue("ExposureTime", float(exposure_us))
        print("ExposureTime=%g ret=0x%x" % (exposure_us, ret))
        ret = self.cam.MV_CC_SetFloatValue("Gain", float(gain_db))
        print("Gain=%g ret=0x%x" % (gain_db, ret))
        st = MVCC_FLOATVALUE()
        memset(byref(st), 0, sizeof(st))
        self.cam.MV_CC_GetFloatValue("ExposureTime", st)
        print("ExposureTime now = %.2f us" % st.fCurValue)
        memset(byref(st), 0, sizeof(st))
        self.cam.MV_CC_GetFloatValue("Gain", st)
        print("Gain now = %.2f dB" % st.fCurValue)
        st_i = MVCC_INTVALUE()
        memset(byref(st_i), 0, sizeof(st_i))
        self.cam.MV_CC_GetIntValue("Width", st_i)
        w = st_i.nCurValue
        memset(byref(st_i), 0, sizeof(st_i))
        self.cam.MV_CC_GetIntValue("Height", st_i)
        h = st_i.nCurValue
        print("Width x Height = %d x %d" % (w, h))
        if (w, h) != (width, height):
            raise RuntimeError(
                "camera outputs %dx%d but %dx%d is required; fix Width/Height/"
                "OffsetX/OffsetY in MVS first" % (w, h, width, height))

    def grab(self):
        ret = self.cam.MV_CC_StartGrabbing()
        if ret != 0:
            raise RuntimeError("start grabbing failed ret=0x%x" % ret)
        try:
            frame = MV_FRAME_OUT()
            img = None
            for _ in range(3):  # skip warm-up frames
                memset(byref(frame), 0, sizeof(frame))
                ret = self.cam.MV_CC_GetImageBuffer(frame, 2000)
                if ret != 0:
                    raise RuntimeError("get frame failed ret=0x%x" % ret)
                fi = frame.stFrameInfo
                if fi.enPixelType != 0x01080001:
                    self.cam.MV_CC_FreeImageBuffer(frame)
                    raise RuntimeError(
                        "unexpected pixeltype 0x%x (need Mono8 0x1080001)" % fi.enPixelType)
                buf = (c_ubyte * fi.nFrameLen)()
                memmove(buf, frame.pBufAddr, fi.nFrameLen)
                img = np.frombuffer(buf, dtype=np.uint8).reshape(
                    fi.nHeight, fi.nWidth).copy()
                self.cam.MV_CC_FreeImageBuffer(frame)
            return img
        finally:
            self.cam.MV_CC_StopGrabbing()

    def close(self):
        try:
            self.cam.MV_CC_CloseDevice()
            self.cam.MV_CC_DestroyHandle()
        finally:
            MvCamera.MV_CC_Finalize()


def validate(img, cols, rows):
    ok, corners = detect(img, (cols, rows))
    if not ok or corners is None or len(corners) != cols * rows:
        return False, {"corners": 0}
    x0, x1 = int(corners[:, 0, 0].min()), int(corners[:, 0, 0].max())
    y0, y1 = int(corners[:, 0, 1].min()), int(corners[:, 0, 1].max())
    roi = img[y0:y1 + 1, x0:x1 + 1]
    info = {
        "corners": len(corners),
        "w": x1 - x0, "h": y1 - y0,
        "margin": min(x0, img.shape[1] - 1 - x1, y0, img.shape[0] - 1 - y1),
        "sat": 100.0 * np.count_nonzero(roi >= 250) / roi.size,
        "p1": float(np.percentile(roi, 1)),
        "p99": float(np.percentile(roi, 99)),
        "lapvar": float(cv2.Laplacian(roi, cv2.CV_64F).var()),
    }
    return True, info


def next_index(out_dir, split):
    idx = 1
    while True:
        if not (out_dir / ("%s_%03d.png" % (split, idx))).exists():
            return idx
        idx += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--split", default="train")
    ap.add_argument("--count", type=int, default=30)
    ap.add_argument("--exposure", type=float, default=50000.0)
    ap.add_argument("--gain", type=float, default=20.0)
    ap.add_argument("--cols", type=int, default=11)
    ap.add_argument("--rows", type=int, default=8)
    ap.add_argument("--width", type=int, default=1624)
    ap.add_argument("--height", type=int, default=1240)
    ap.add_argument("--delay", type=float, default=0.5,
                    help="seconds to wait after Enter before grabbing")
    args = ap.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    cam = Camera(args.exposure, args.gain, args.width, args.height)
    saved = 0
    try:
        print("\nPress Enter to grab the next image, type q + Enter to quit.")
        while saved < args.count:
            try:
                ans = input("[%d/%d] Enter=capture, q=quit: " % (
                    saved + 1, args.count))
            except EOFError:
                break
            if ans.strip().lower() == "q":
                break
            if args.delay > 0:
                time.sleep(args.delay)
            try:
                img = cam.grab()
            except Exception as e:
                print("capture failed: %s" % e)
                continue
            ok, info = validate(img, args.cols, args.rows)
            if not ok:
                print("  [REJECT] chessboard %dx%d not fully detected; "
                      "fix framing and retry" % (args.cols, args.rows))
                continue
            print("  corners=%d bbox=%dx%d margin=%dpx board p1=%.0f p99=%.0f "
                  "sat=%.3f%% lapvar=%.1f" % (
                      info["corners"], info["w"], info["h"], info["margin"],
                      info["p1"], info["p99"], info["sat"], info["lapvar"]))
            warn = []
            if info["margin"] < 40:
                warn.append("margin<40px")
            if info["h"] < 400:
                warn.append("board small (h=%d)" % info["h"])
            if info["h"] > 1120:
                warn.append("board near full height (h=%d)" % info["h"])
            if info["sat"] > 0.1:
                warn.append("board saturation %.2f%%" % info["sat"])
            if info["p99"] > 235:
                warn.append("white squares may clip (p99=%.0f)" % info["p99"])
            if info["lapvar"] < 60:
                warn.append("possibly blurry (lapvar=%.0f)" % info["lapvar"])
            if warn:
                print("  [WARN] " + "; ".join(warn))
            idx = next_index(out_dir, args.split)
            path = out_dir / ("%s_%03d.png" % (args.split, idx))
            if not cv2.imwrite(str(path), img):
                print("  [ERROR] cannot save " + str(path))
                continue
            saved += 1
            print("  saved %s  (%d/%d)" % (path, saved, args.count))
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        cam.close()
    print("done: %d image(s) saved to %s" % (saved, out_dir))


if __name__ == "__main__":
    main()

"""Small, synchronous adapter for a sibling checkout of Visual-SLAM.

The estimator is initialized exclusively with optical calibration. Raw images
and a local frame counter are the only inputs to its motion estimate.
"""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from pathlib import Path

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"
sys.dont_write_bytecode = True

import cv2 as cv
import numpy as np


@dataclass(frozen=True)
class Calibration:
    width: int
    height: int
    focal: float
    baseline: float
    cx: float
    cy: float

    def __post_init__(self):
        if (not 128 <= self.width <= 4096 or not 80 <= self.height <= 2160
                or not 0 < self.baseline <= 3 or not 5 < self.focal <= 8192
                or not 0 <= self.cx < self.width or not 0 <= self.cy < self.height):
            raise ValueError("Invalid rectified camera calibration")

    @property
    def K(self):
        return np.array([[self.focal, 0., self.cx], [0., self.focal, self.cy], [0., 0., 1.]])

    @property
    def Q(self):
        return np.array([[1., 0., 0., -self.cx], [0., 1., 0., -self.cy],
                         [0., 0., 0., self.focal], [0., 0., 1. / self.baseline, 0.]])


class Stereo:
    """Owns one SharedSlam for one continuous camera trajectory."""

    def __init__(self, root: Path, calibration: Calibration, features=500, bundle=False):
        src = root.resolve() / "src"
        if not (src / "shared_slam.py").is_file():
            raise FileNotFoundError(f"Visual-SLAM checkout not found in {root}")
        sys.path.insert(0, str(src))
        from shared_slam import MappingConfig, SharedSlam, StereoCamera

        cv.setNumThreads(2)
        cv.setRNGSeed(42)
        self.camera = calibration
        cfg = MappingConfig(features=features, loop_mode="off", bundle_enabled=bundle,
                            stereo_depth_policy="supported")
        matcher = cv.StereoSGBM_create(minDisparity=0, numDisparities=96,
                                       blockSize=5, P1=200, P2=800, disp12MaxDiff=1,
                                       uniquenessRatio=10, speckleWindowSize=70,
                                       speckleRange=2)
        self.slam = SharedSlam(calibration.K, StereoCamera(matcher, calibration.Q,
                                                         calibration.baseline), cfg)
        self.index = 0

    def process(self, left, right):
        expected = (self.camera.height, self.camera.width)
        if any(image.shape != expected or image.dtype != np.uint8 for image in (left, right)):
            raise ValueError("Rectified images must be matching, calibrated mono8 arrays")
        pose, info = self.slam.process(self.index, left, right)
        self.index += 1
        # Already float pixels, not the fixed-point output of StereoSGBM.compute.
        disparity = self.slam.current_disparity
        if disparity is None or disparity.shape != expected:
            raise RuntimeError("This Visual-SLAM frontend did not produce a dense disparity image")
        return pose.copy(), info, disparity.copy()

    def close(self):
        self.slam.close(finish=False)

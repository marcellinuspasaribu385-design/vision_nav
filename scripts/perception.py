#!/usr/bin/env python3
"""Penyimpan hasil deteksi kamera untuk GateNavigator (blobs) dan CubeMission (shapes)."""


class Perception:
    def __init__(self):
        self.blobs = []
        self.shapes = []

    def update(self, det, robot_pose=None):
        self.blobs = det['blobs']
        self.shapes = det.get('shapes', [])

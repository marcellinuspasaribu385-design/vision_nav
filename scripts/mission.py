#!/usr/bin/env python3
"""State machine misi: gerbang (gate_nav) -> foto & parkir (cube_mission)."""
import config as C
from gate_nav import GateNavigator
from cube_mission import CubeMission


class Mission:
    SEARCH_GATE   = 'search_gate'
    APPROACH_GATE = 'approach_gate'

    def __init__(self, perception):
        self.perc = perception
        self.nav = GateNavigator()
        self.cube = None
        self.state = self.SEARCH_GATE
        self.gates_passed = 0
        if C.START_PHASE == 'foto':          # untuk uji: langsung ke misi foto
            self.gates_passed = C.NUM_GATES

    def update(self, pose):
        # === FASE GERBANG ===
        if self.gates_passed < C.NUM_GATES:
            self.nav.observe(self.perc.blobs, pose)
            v, w, passed = self.nav.step(pose)
            if passed:
                self.gates_passed += 1
            self.state = self.APPROACH_GATE if self.nav.lock else self.SEARCH_GATE
            return (v, w), 'cmd'

        # === FASE FOTO & FINISH ===
        if self.cube is None:
            self.cube = CubeMission()
        v, w, event = self.cube.step(pose, self.perc.shapes, self.perc.blobs)
        self.state = self.cube.state
        if event is not None:                # 'photo_blue' | 'photo_green' | 'done'
            return None, event
        return (v, w), 'cmd'

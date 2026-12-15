"""Quasi-static needle-in-tissue model for the reactive mock FBG stream.

The needle is an elastic beam (bending stiffness EI) along the robot's insertion axis:

- At the hub (s = 0) it is clamped in the robot's needle driver: at the robot's lateral position
  and parallel to the insertion axis.
- It passes through the needle guide, at the robot's lateral position, at y = guide_y.
- Inside the tissue (y > tissue_y) it lies in the track that its tip has cut. The tissue holds it
  there like springs (a Winkler foundation, stiffness k per length): pushing the needle sideways
  out of its track takes a force proportional to the distance.
- The tip cuts the track as it is inserted: an arc with the bevel's curvature, in the bevel's
  direction, from the current tip direction. A lateral robot move tilts the tip in its track,
  and the tip cuts on in the new direction (by the steering gain: 1 = fully).

The shape is the minimum of the bending energy plus the tissue's spring energy under the hub and
guide constraints. A lateral robot move bends the needle between the guide and the tissue and tilts
it inside the tissue about a point below the surface, so the tip moves the opposite way, and the
following insertion goes in the tilted direction. This is the lever effect in trajcontrol's
Jacobian (tip z / robot z is about -0.4 in the original initial Jacobian).

Coordinates are the robot's (base_link) in mm: x horizontal, y insertion, z vertical. In this
small-deflection model the two lateral axes (x and z) are independent; they are solved together
as two right-hand sides of one linear system.

Arc length s runs from the hub (s = 0) to the tip (s = needle length). With insertion I, the
point at s is at y = s - length + I: the tip is at y = I, so at y = 0 (the guide) with no
insertion, as the robot model's needle.
"""
import math

import numpy as np


class NeedleTissueModel:
    def __init__(self, needle_length_mm, needle_ei_nmm2=2.0e4, tissue_stiffness_kpa=100.0,
                 bevel_curvature_per_mm=0.001, bevel_direction_rad=math.pi / 2, steering_gain=1.0,
                 tissue_y_mm=0.0, guide_y_mm=0.0, node_spacing_mm=1.0):
        """needle_ei_nmm2: bending stiffness [N mm^2] (an 18 G steel needle: about 2.5e4).
        tissue_stiffness_kpa: force per needle length per mm of sideways displacement [kPa = 1e-3 N/mm^2].
        bevel_curvature_per_mm: curvature of the track the tip cuts [1/mm].
        bevel_direction_rad: direction the bevel bends the needle, in the needle frame's x-y plane:
            0 = needle +x (robot -x), pi/2 = needle +y (robot +z), as needle_joint in smart_template.xacro.
        steering_gain: how much a tilt of the tip from a lateral robot move turns the track (0..1).
        tissue_y_mm, guide_y_mm: tissue surface and needle guide on the insertion axis [mm]. With no
            tissue surface (None), the needle stays straight."""
        self.length = float(needle_length_mm)
        self.ei = float(needle_ei_nmm2)
        self.k = 1.0e-3 * float(tissue_stiffness_kpa)
        self.bevel = bevel_curvature_per_mm * np.array([-math.cos(bevel_direction_rad), math.sin(bevel_direction_rad)])
        self.steering_gain = float(steering_gain)
        self.tissue_y = math.inf if tissue_y_mm is None else float(tissue_y_mm)
        self.guide_y = float(guide_y_mm)

        self.nodes = max(int(math.ceil(self.length / node_spacing_mm)), 4) + 1
        self.h = self.length / (self.nodes - 1)
        self.s = np.arange(self.nodes) * self.h
        # Bending energy EI/2 * sum (u'')^2 h, with u'' at the interior nodes by central differences
        d2 = np.zeros((self.nodes - 2, self.nodes))
        for i in range(self.nodes - 2):
            d2[i, i:i + 3] = [1.0, -2.0, 1.0]
        self.bending = self.ei * self.h * (d2.T @ d2) / self.h ** 4

        self.lateral = np.zeros(2)   # robot (x, z)
        self.insertion = 0.0         # robot y
        self.track = []              # cut track: lateral (x, z) at depths 0, h, 2h, ... below the surface
        self.track_heading = np.zeros(2)  # direction the tip cuts next: lateral change per mm of depth
        self.u = np.zeros((self.nodes, 2))  # needle lateral (x, z) at each node

    # Robot motion

    def set_tissue_surface(self, tissue_y_mm):
        """Move the tissue surface (None: no tissue). A needle already past it is in the tissue as it is:
        its track is where it is now."""
        self.tissue_y = math.inf if tissue_y_mm is None else float(tissue_y_mm)
        self.track = []
        depth = self.insertion - self.tissue_y
        if depth >= 0.0:
            # Needle positions at depths 0, h, 2h, ... (arc length s = length - insertion + y)
            s_surface = self.length - self.insertion + self.tissue_y
            depths = np.arange(int(depth / self.h) + 1) * self.h
            self.track = [np.array([np.interp(s_surface + d, self.s, self.u[:, axis]) for axis in (0, 1)]) for d in depths]
            self.track_heading = self._tip_heading()
            self._cut()
        self._solve()

    def update(self, x_mm, insertion_mm, z_mm):
        """Move the robot to (x, insertion, z) from its last position, in steps of at most one node
        spacing so that the tip cuts its track along the way. Returns whether anything moved."""
        lateral = np.array([x_mm, z_mm], dtype=float)
        lateral_move = lateral - self.lateral
        insertion_move = float(insertion_mm) - self.insertion
        distance = max(abs(insertion_move), float(np.max(np.abs(lateral_move))))
        if distance < 1e-9:
            return False
        steps = int(math.ceil(distance / self.h))
        start_lateral, start_insertion = self.lateral.copy(), self.insertion
        for i in range(1, steps + 1):
            # Lateral move: tilts the tip in its track, so the tip cuts on in the new direction
            heading_before = self._tip_heading()
            self.lateral = start_lateral + lateral_move * i / steps
            self._solve()
            if self.track:
                self.track_heading = self.track_heading + self.steering_gain * (self._tip_heading() - heading_before)
            # Insertion: the tip cuts new track
            self.insertion = start_insertion + insertion_move * i / steps
            self._cut()
            self._solve()
        return True

    def _cut(self):
        depth = self.insertion - self.tissue_y
        if depth < 0.0:
            self.track = []  # out of the tissue: the next insertion makes a new track
            return
        if not self.track:
            # The tip reaches the surface: the track starts at the tip, in the tip's direction
            self.track = [self.u[-1].copy()]
            self.track_heading = self._tip_heading()
        while (len(self.track) - 1) * self.h < depth:
            # An arc with the bevel's curvature
            self.track.append(self.track[-1] + self.track_heading * self.h + 0.5 * self.bevel * self.h ** 2)
            self.track_heading = self.track_heading + self.bevel * self.h

    # Shape

    def _solve(self):
        """Minimum of bending + tissue energy, with the hub clamp and the guide as constraints."""
        n = self.nodes
        hessian = self.bending.copy()
        rhs = np.zeros((n, 2))

        # Tissue: k/2 * sum (u - track)^2 h over the needle inside the cut track
        if self.track:
            track = np.array(self.track)
            depth = self.s - self.length + self.insertion - self.tissue_y
            inside = np.nonzero((depth >= 0.0) & (depth <= (len(track) - 1) * self.h + 1e-9))[0]
            track_depth = np.arange(len(track)) * self.h
            target = np.column_stack([np.interp(depth[inside], track_depth, track[:, axis]) for axis in (0, 1)])
            hessian[inside, inside] += self.k * self.h
            rhs[inside] += self.k * self.h * target

        # Constraints: hub clamp (the first two nodes at the robot's lateral position: position and
        # direction), and the guide at the robot's lateral position, where the needle passes it
        rows = [np.eye(1, n, 0)[0], np.eye(1, n, 1)[0]]
        s_guide = self.length - self.insertion + self.guide_y
        if 2.0 * self.h < s_guide <= self.length:
            j = min(int(s_guide / self.h), n - 2)
            t = s_guide / self.h - j
            row = np.zeros(n)
            row[j], row[j + 1] = 1.0 - t, t
            rows.append(row)
        constraints = np.array(rows)
        m = len(rows)
        kkt = np.zeros((n + m, n + m))
        kkt[:n, :n] = hessian
        kkt[:n, n:] = constraints.T
        kkt[n:, :n] = constraints
        full_rhs = np.vstack([rhs, np.tile(self.lateral, (m, 1))])
        self.u = np.linalg.solve(kkt, full_rhs)[:n]

    def _tip_heading(self):
        return (self.u[-1] - self.u[-2]) / self.h

    def tip(self):
        """Tip (x, y, z) in the robot frame [mm]."""
        return np.array([self.u[-1, 0], self.insertion, self.u[-1, 1]])

    def segment_curvatures(self, boundaries_mm):
        """Mean curvature (x, z) [1/mm] of each segment between consecutive arc lengths: the change in
        direction over the segment divided by its length. Constant curvatures with these values
        over the segments reproduce the needle's direction at every segment end."""
        slope = np.gradient(self.u, self.h, axis=0)
        boundaries = np.asarray(boundaries_mm, dtype=float)
        slopes = np.column_stack([np.interp(boundaries, self.s, slope[:, axis]) for axis in (0, 1)])
        return np.diff(slopes, axis=0) / np.diff(boundaries)[:, np.newaxis]

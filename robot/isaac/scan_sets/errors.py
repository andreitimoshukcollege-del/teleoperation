"""What the scan is told wrongly: where the cameras stand, what the arm's joints read, and when a picture was taken.

Every size is one the real scans measured (the two Femtos 4.1 degrees and 22 mm apart on 20 December, the arm camera
32 mm off, most of it in how it is mounted on the wrist: with the joints as read, the arm's outline in the Femtos'
pictures is right to 3 pixels). A profile gives the sizes, the seed gives directions, signs and shares.
Convention: true = told + error for joints and clocks; the pose the scan is told = the true pose @ T_err. The Femtos stand
where the rig says and the scan is told another place; the arm camera's mount is told as the rig has it, because the scan
reads it from its own robot file, so there it is the true camera that moves (:meth:`Errors.true_rig`).
"""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from .rig import SCENE, STREAMS, direction, inv, load_rig, move, numbers, rigid, rng, turn

SPREAD = 0.2  # sizes vary by this share
# 20 December's arm camera, from its own frame: degrees about x y z, then millimetres. Fitted to the scan's own matches of that day (31.9 mm
# off as told, 6.5 with this, 4.2 with 3.11 degrees of yaw and 5.39 of shoulder, which is what the scan does about it). It is the mount and
# not the joints because the arm's outline in the Femtos' pictures fits the readings to 2.9 px and with those two angles only to 6 and 7.
MOUNT_1220 = (-1.002, 0.767, 3.681, 17.641, 23.589, 24.832)
# how much further than 3 December's file says the joints truly stood, degrees: what the scan with the arm's depth finds on that day
JOINTS_1203 = (0.68, 0.04, 0.0, 0.0, 0.0, 0.0)
PROFILES = {  # degrees, millimetres, milliseconds
    "none": dict(femto_deg=0.0, femto_mm=0.0, mount_deg=0.0, mount_mm=0.0, joint_deg=0.0, backlash_deg=0.0, wander_deg=0.0, femto_ms=0.0, arm_ms=0.0),
    "1220": dict(femto_deg=4.1, femto_mm=22.0, mount_deg=5.5, mount_mm=5.0, joint_deg=0.7, backlash_deg=0.3, wander_deg=0.25, femto_ms=4.0, arm_ms=25.0),
    "1215": dict(femto_deg=2.4, femto_mm=18.0, mount_deg=5.5, mount_mm=5.0, joint_deg=0.7, backlash_deg=0.3, wander_deg=0.25, femto_ms=4.0, arm_ms=25.0),
    "1220-shift": dict(femto_deg=4.1, femto_mm=22.0, mount_deg=3.0, mount_mm=15.0, joint_deg=1.0, backlash_deg=0.3, wander_deg=0.25, femto_ms=4.0, arm_ms=25.0),  # with a seed whose mount two joint angles make good, as on 20 December
    "board": dict(femto_deg=0.3, femto_mm=2.5, mount_deg=1.5, mount_mm=2.0, joint_deg=0.5, backlash_deg=0.3, wander_deg=0.25, femto_ms=4.0, arm_ms=25.0),
}
# "evening": one more evening of ours, each size drawn evenly between our best and our worst day, the Femtos' and the arm's mount apart:
# 3 December, whose boards calibrated it, and 20 December, whose arm camera that day's own matches put 3.9 degrees and 38.5 mm (MOUNT_1220), or
# with the joints free up to 5.5 degrees, from where its file says.
EVENING = {"femto_deg": (0.3, 4.1), "femto_mm": (2.5, 22.0), "mount_deg": (1.5, 5.5), "mount_mm": (2.0, 38.5), "joint_deg": (0.5, 1.0)}
# On 18 December the left Femto's colour picture lay 15 px beside what its calibration says, and no arm picture found points in common with it
# (0 of 171, with the right one 139). So on one evening in four one Femto's colour camera is turned by up to that against its own depth.
COLOUR_OFF_SHARE, COLOUR_OFF_PX = 0.25, (4.0, 15.0)


@dataclass
class Errors:
    profile: str
    seed: int
    joint_offsets: np.ndarray  # (6,) rad, motors 1 2 3 4 5 10
    play: dict  # backlash (6,) half width rad, start (6,) -1..1, wander (6, 3) rad, period_s and phase (6, 3)
    moves: dict  # stream -> (4, 4): where the scan is told a camera is = moves @ where it is, in the base frame
    outline_px: dict  # side -> what the calibration's own check says of a Femto (the scan holds on to the better one)
    clock_s: dict  # stream -> seconds
    sizes: dict
    told_arm: dict = None  # what a real calibration file says of the arm camera, where that is not what is true
    colour_off: dict = None  # side -> (4, 4): the Femto's colour camera truly stands turned by this from where the scan is told it is

    def told(self, rig) -> dict:
        """{stream: (4, 4)}, the poses the scan is told; rig: the true one. A Femto's depth camera is told as the real
        calibration does it, colour pose @ the factory's transform, so how it leans (rig.py) stays unknown to the scan."""
        out = {n: self.moves[n] @ c.T_parent_cam for n, c in rig.items()}
        for side, S in (self.colour_off or {}).items():
            out[f"{side}_color"] = out[f"{side}_color"] @ inv(S)
        if self.told_arm:
            out.update({f"arm_{s}": np.array(self.told_arm[s]) for s in ("color", "depth")})  # to the last digit
        if self.profile != "real-1220":
            for side in ("left", "right"):
                out[f"{side}_depth"] = out[f"{side}_color"] @ rigid(numbers()["cameras"][side]["T_color_depth"])
        return out

    def true_rig(self, rig) -> dict:
        """The rig with the arm's camera, and a Femto's turned colour camera, where they truly sit: rig has what the scan is told of both."""
        if self.told_arm:  # its colour camera stands where the file says, its depth camera where the factory put it
            Tc = np.array(self.told_arm["color"])
            own = {"arm_color": Tc, "arm_depth": Tc @ rigid(numbers()["cameras"]["arm"]["T_color_depth"])}
            return {n: replace(c, T_parent_cam=own[n]) if n in own else c for n, c in rig.items()}
        off = {f"{side}_color": S for side, S in (self.colour_off or {}).items()}
        return {n: replace(c, T_parent_cam=c.T_parent_cam @ off[n]) if n in off else c if c.parent == "base" else replace(c, T_parent_cam=inv(self.moves[n]) @ c.T_parent_cam) for n, c in rig.items()}

    def play_at(self, t, joints=None) -> np.ndarray:
        """(n, 6): how far the joints really are from reading + offset at times t. The arm's end hangs behind the
        reading by up to the backlash, on the side it came from, and wanders slowly. joints (.t, .q): the readings;
        without them the arm stands still."""
        p, t = self.play, np.atleast_1d(np.asarray(t, float))
        w, x = p["backlash"], p["backlash"] * p["start"]
        if joints is None:
            return np.repeat(x[None], len(t), 0)
        x = joints.q[0] + x
        lag = np.empty_like(joints.q)
        for i, q in enumerate(joints.q):
            x = np.clip(x, q - w, q + w)
            lag[i] = x - q
        out = np.stack([np.interp(t, joints.t, lag[:, j]) for j in range(6)], 1)
        a = 2 * np.pi * (t - joints.t[0])[:, None, None] / p["period_s"] + p["phase"]
        return out + (p["wander"] * np.sin(a)).sum(-1)

    def as_dict(self, rig=None) -> dict:
        """For truth.json, in numbers; with the rig also each camera's T_err."""
        d = {"profile": self.profile, "seed": self.seed, "asked": self.sizes,
             "what": "true = told + error for joints and clocks; told pose = true pose @ T_err; the arm camera's true mount is in cameras.wrist",
             "joint_offsets_deg": np.degrees(self.joint_offsets).round(4).tolist(), "motors": [1, 2, 3, 4, 5, 10],
             **({"colour_off_deg": {s: round(float(np.degrees(np.arccos(np.clip((np.trace(S[:3, :3]) - 1) / 2, -1, 1)))), 3) for s, S in self.colour_off.items()}}
                if self.colour_off is not None else {}),
             "play": {k: np.asarray(v).tolist() for k, v in self.play.items()}, "clock_s": dict(self.clock_s)}
        if rig is not None:
            d["T_err"] = {n: (inv(rig[n].T_parent_cam) @ T).tolist() for n, T in self.told(rig).items()}
        return d


def draw(profile="1220", seed=0, **sizes) -> Errors:
    """The errors of one scene. sizes: any of the profile's fields given one by one (exact then, not spread).
    "evening" draws the sizes too (EVENING).
    "real-1220" is no draw: the scan is told the file of 20 December (places "1220" only), and the arm's camera sits where that day's matches put it.
    "1203" is none either: the scan is told what the file of 3 December says of the arm: a depth camera 10 mm from where the
    factory put it, a scale and an offset, and joint offsets. The camera itself has none of the first two.
    "real-1203" is that and what the file does not know of the day: JOINTS_1203 and the usual play. The Femtos' colour cameras stand
    where the file says; how their depth leans is in the places "1203"."""
    names = {s: np.eye(4) for s in STREAMS}
    clock = {s: 0.0 for s in STREAMS}
    if profile == "real-1220":
        rig, told = load_rig("1220"), numbers()["told"]["1220"]
        for side in ("left", "right"):
            for s in ("color", "depth"):
                names[f"{side}_{s}"] = np.array(told[side][s]) @ inv(rig[f"{side}_{s}"].T_parent_cam)
        e, at = draw("none", seed), rig["arm_color"].T_parent_cam
        D = np.eye(4)
        D[:3, :3], D[:3, 3] = turn(np.array(MOUNT_1220[:3]) / np.linalg.norm(MOUNT_1220[:3]), np.radians(np.linalg.norm(MOUNT_1220[:3]))), np.array(MOUNT_1220[3:]) * 1e-3
        names["arm_color"] = names["arm_depth"] = at @ D @ inv(at)
        return Errors(profile, seed, np.zeros(6), e.play, names, {"left": 2.83, "right": 2.76}, clock, {})
    if profile in ("1203", "real-1203"):
        told, e = numbers()["told"]["1203"]["arm"], draw("none" if profile == "1203" else "1220", seed)
        true = np.array(told["color"]) @ rigid(numbers()["cameras"]["arm"]["T_color_depth"])
        names["arm_depth"] = np.array(told["depth"]) @ inv(true)
        off = np.array(told["joint_offsets_deg"]) + (0 if profile == "1203" else JOINTS_1203)
        return Errors(profile, seed, np.radians(off), e.play, names, {"left": 2.0, "right": 2.0}, clock, {}, told)
    z = dict(PROFILES["1220" if profile == "evening" else profile])
    unknown = set(sizes) - set(z)
    if unknown:
        raise ValueError(f"no error sizes {sorted(unknown)} ({', '.join(z)})")
    colour_off = None
    if profile == "evening":
        r = rng(seed, "errors evening")
        z.update({k: float(r.uniform(*v)) for k, v in EVENING.items()})
        r, colour_off = rng(seed, "errors colour off"), {}
        if r.random() < COLOUR_OFF_SHARE:
            side, a, px = ("left", "right")[r.integers(2)], r.uniform(0, 2 * np.pi), r.uniform(*COLOUR_OFF_PX)
            colour_off[side] = np.eye(4)
            colour_off[side][:3, :3] = turn([np.cos(a), np.sin(a), 0], np.arctan(px / numbers()["cameras"][side]["color"]["K"][0]))
        sizes = {**{k: z[k] for k in EVENING}, **sizes}  # drawn once: no spread on top
    r = rng(seed, "errors femto pair")
    for k in ("femto_deg", "femto_mm"):
        z[k] *= r.uniform(1 - SPREAD, 1 + SPREAD)
    z.update(sizes)
    axis, shift, share = direction(r), direction(r) * z["femto_mm"] * 1e-3, r.uniform(0.3, 0.7)
    for side, f in (("left", share), ("right", share - 1)):  # one turned by its share, the other back by the rest
        for s in ("color", "depth"):
            names[f"{side}_{s}"] = move(axis, f * np.radians(z["femto_deg"]), f * shift, SCENE)
    r = rng(seed, "errors joints")
    off = r.uniform(-1, 1, 6) * z["joint_deg"]
    off[5] = 0.0  # the gripper's motor moves no link the camera sits on
    r = rng(seed, "errors mount")
    for k in ("mount_deg", "mount_mm"):
        z[k] *= 1 if k in sizes else r.uniform(1 - SPREAD, 1 + SPREAD)
    at = np.array(numbers()["cameras"]["arm"]["T_link_color"])[:3, 3]  # both lenses are one body: turned about the colour lens
    names["arm_color"] = names["arm_depth"] = inv(move(direction(r), np.radians(z["mount_deg"]), direction(r) * z["mount_mm"] * 1e-3, at))
    r = rng(seed, "errors play")
    part = r.dirichlet(np.ones(3), 6)
    part[5] = 0
    w = np.full(6, np.radians(z["backlash_deg"]))
    w[5] = 0
    play = {"backlash": w, "start": r.uniform(-1, 1, 6), "wander": part * np.radians(z["wander_deg"]),
            "period_s": r.uniform(20, 60, (6, 3)), "phase": r.uniform(0, 2 * np.pi, (6, 3))}
    r = rng(seed, "errors clocks")
    for side in ("left", "right"):  # a Femto's two streams share its clock
        clock[f"{side}_color"] = clock[f"{side}_depth"] = float(r.uniform(-1, 1) * z["femto_ms"] * 1e-3)
    for s in ("arm_color", "arm_depth"):
        clock[s] = float(r.uniform(-1, 1) * z["arm_ms"] * 1e-3)
    outline = {side: round(2 + 0.5 * f * z["femto_deg"], 2) for side, f in (("left", share), ("right", 1 - share))}
    return Errors(profile, seed, np.radians(off), play, names, outline, clock, {k: v for k, v in z.items()}, colour_off=colour_off)

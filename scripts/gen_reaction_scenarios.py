#!/usr/bin/env python3
"""Generates the eight Reactions combination scenarios (issue #492).

Every combination of the three per-figure toggles -- Shoot on sight (S),
Return fire (R), Take cover (C) -- gets one scenario, tests/scenarios/
reactions_combo_<name>.yaml. All eight share one map: eight walled rooms
("lanes"), each staging one situation for a blue subject figure that carries
the combination under test; the red figures are passive stimuli. The rooms
are far enough apart (and walled) that no shot, sighting or hearing radius
crosses from one lane into another, so a single committed round exercises
every situation at once. Shot rolls are pinned to hits, so a shot that
reaches a figure downs it.

The expected outcome of each lane is derived from the rules here, so the
eight files stay consistent with each other and with the rule text:

  L1 walk_into_view  red walks out from behind a wall into the subject's
                     view, never looking at it (it can't see the subject)
  L2 idle_sees_me    red stands in view, facing the subject
  L3 heard_inside    red (in view) fires into a wall 13.5 m away: heard
  L4 heard_outside   same shot fired 16.5 m away: outside the 15 m radius
  L5 near_miss       a sniper 40 m out puts a round 1.2 m past the subject
  L6 shooter_hidden  heard shot from a red behind the subject (out of view)
  L7 moving          the subject walks toward an idle red in view
  L8 peeking         the subject peeks around a corner at a hidden red

Usage: scripts/gen_reaction_scenarios.py [out-dir]  (default tests/scenarios)
Re-run after changing the layout or the rules, and commit the result.
"""

import itertools
import os
import sys

LANE_SPACING = 32.0  # Room centre to room centre (z); > 2 x 15 m hearing.
ROOM_X = (-8.0, 44.0)
ROOM_HALF_Z = 6.0
WALL = 3.0  # Room wall height: blocks sight and bullets.

LANES = ["walk_into_view", "idle_sees_me", "heard_inside", "heard_outside", "near_miss",
         "shooter_hidden", "moving", "peeking"]


def fmt(v):
    if abs(v - round(v)) < 1e-9:
        return str(int(round(v)))
    return f"{v:g}"


def vec(*xs):
    return "[" + ", ".join(fmt(x) for x in xs) + "]"


def combo_name(s, r, c):
    on = [n for n, f in (("sight", s), ("return", r), ("cover", c)) if f]
    if not on:
        return "all_off"
    if len(on) == 3:
        return "all_on"
    return "_".join(on)


def toggles_text(s, r, c):
    def onoff(f):
        return "on" if f else "off"
    return f"Shoot on sight {onoff(s)}, Return fire {onoff(r)}, Take cover {onoff(c)}"


def build(s, r, c):
    n = len(LANES)
    obstacles, units, script, asserts = [], [], [], []
    lane_notes = []
    for k, lane in enumerate(LANES):
        zc = (k - (n - 1) / 2.0) * LANE_SPACING
        subj, red = 3 * k, 3 * k + 1  # Subjects carry assault rifles, reds sniper rifles.
        x0, x1 = ROOM_X
        cx, hx = (x0 + x1) / 2.0, (x1 - x0) / 2.0 + 0.4
        obstacles.append(f"    # Lane {k + 1} ({lane}) room walls.")
        obstacles.append(f"    - {{center: {vec(cx, zc + ROOM_HALF_Z + 0.2)}, half_extent: {vec(hx, 0.2)}, "
                         f"height: {fmt(WALL)}, climbable: false}}")
        obstacles.append(f"    - {{center: {vec(cx, zc - ROOM_HALF_Z - 0.2)}, half_extent: {vec(hx, 0.2)}, "
                         f"height: {fmt(WALL)}, climbable: false}}")
        obstacles.append(f"    - {{center: {vec(x0 - 0.2, zc)}, half_extent: {vec(0.2, ROOM_HALF_Z + 0.4)}, "
                         f"height: {fmt(WALL)}, climbable: false}}")
        obstacles.append(f"    - {{center: {vec(x1 + 0.2, zc)}, half_extent: {vec(0.2, ROOM_HALF_Z + 0.4)}, "
                         f"height: {fmt(WALL)}, climbable: false}}")
        if lane != "peeking":
            # Low barrier south of the subject: the nearest cover to dive to.
            obstacles.append(f"    - {{center: {vec(0, zc - 3)}, half_extent: {vec(2, 0.4)}, "
                             f"height: 1, climbable: false}}")

        subj_pos = (0.0, 0.0, zc)
        subj_yaw = 0.0
        red_pos, red_yaw = None, 180.0
        subj_action = {"action": "pass"}
        red_action = {"action": "pass"}
        # Expected outcome.
        fired = False
        red_alive = True
        on_cover = False
        subj_end = subj_pos
        red_end = None
        if lane == "walk_into_view":
            obstacles.append(f"    - {{center: {vec(9, zc + 3.75)}, half_extent: {vec(0.2, 2.25)}, "
                             f"height: {fmt(WALL)}, climbable: false}}")
            red_pos, red_yaw = (18.0, 0.0, zc + 4.5), -90.0
            red_action = {"action": "move", "destination": (18.0, 0.0, zc - 4.5)}
            fired, red_alive = s, not s
            if not s:
                red_end = red_action["destination"]
            note = ("red walks out from behind a wall into view, never facing the subject "
                    "(it can't see it): fires only with Shoot on sight")
        elif lane == "idle_sees_me":
            red_pos = (10.0, 0.0, zc)
            fired, red_alive = s, not s
            note = "red stands in view facing the subject: fires only with Shoot on sight"
        elif lane in ("heard_inside", "heard_outside", "shooter_hidden"):
            dist = {"heard_inside": 13.5, "heard_outside": 16.5, "shooter_hidden": 10.0}[lane]
            red_pos, red_yaw = (dist, 0.0, zc), 90.0
            red_action = {"action": "shoot", "at": (dist, 0.9, zc + 5.5)}
            if lane == "shooter_hidden":
                subj_yaw = 180.0
                fired, red_alive, on_cover = False, True, c
                note = ("red, behind the subject (out of its view), fires into a wall 10 m away: "
                        "heard, but there is no one to fire back at -- Take cover dives at once")
            elif lane == "heard_inside":
                fired = s or r
                red_alive = not fired
                on_cover = c
                note = ("red, in view 13.5 m away, fires into a wall: heard. Shoot on sight / "
                        "Return fire answer it; Take cover dives (after the return-fire burst)")
            else:
                fired, red_alive = s, not s
                note = ("same shot from 16.5 m: outside the 15 m hearing radius and nowhere "
                        "near the subject, so only Shoot on sight fires")
        elif lane == "near_miss":
            red_pos = (40.0, 0.0, zc)
            red_action = {"action": "shoot", "at": (0.0, 1.2, zc + 1.2)}
            fired = s or r
            red_alive = not fired
            on_cover = c
            note = ("a sniper 40 m out (far outside the hearing radius) puts a round 1.2 m past "
                    "the subject: a near miss, so Return fire / Take cover react")
        elif lane == "moving":
            red_pos = (14.0, 0.0, zc)
            subj_action = {"action": "move", "destination": (6.0, 0.0, zc)}
            subj_end = subj_action["destination"]
            fired, red_alive = s, not s
            note = ("the subject walks toward an idle red in view: Shoot on sight fires while it "
                    "walks, and it keeps walking to its destination either way")
        else:  # peeking
            obstacles.append(f"    - {{center: {vec(-3, zc)}, half_extent: {vec(3, 0.4)}, "
                             f"height: 2, climbable: false}}")
            subj_pos = (-0.5, 0.0, zc - 0.9)
            subj_yaw = 90.0
            subj_end = subj_pos
            red_pos, red_yaw = (0.55, 0.0, zc + 5.0), -90.0
            subj_action = {"action": "peek", "side": "left"}
            fired, red_alive = s, not s
            note = ("the subject peeks around a wall corner at a hidden red: the peek opens fire "
                    "only with Shoot on sight")

        units.append(f"  # Lane {k + 1} ({lane}).")
        units.append(f"  - {{id: {subj}, team: blue, position: {vec(*subj_pos)}, "
                     f"facing_degrees: {fmt(subj_yaw)}}}")
        units.append(f"  - {{id: {red}, team: red, position: {vec(*red_pos)}, "
                     f"facing_degrees: {fmt(red_yaw)}}}")
        lane_notes.append(f"  L{k + 1} {lane}: {note}.")

        for actor, act in ((subj, subj_action), (red, red_action)):
            script.append(f"  - action: {act['action']}")
            script.append(f"    actor: {actor}")
            if "destination" in act:
                script.append(f"    destination: {vec(*act['destination'])}")
            if "at" in act:
                script.append(f"    at: {vec(*act['at'])}")
            if "side" in act:
                script.append(f"    side: {act['side']}")

        asserts.append(f"  # L{k + 1} {lane}.")
        asserts.append(f"  - assert: {{unit: {subj}, fired: {str(fired).lower()}}}")
        asserts.append(f"  - assert: {{unit: {subj}, alive: true}}")
        asserts.append(f"  - assert: {{unit: {red}, alive: {str(red_alive).lower()}}}")
        if lane != "peeking":
            asserts.append(f"  - assert: {{unit: {subj}, on_cover: {str(on_cover).lower()}}}")
        if not on_cover:
            asserts.append(f"  - assert: {{unit: {subj}, position: {vec(*subj_end)}, tolerance: 0.05}}")
        if red_end is not None:
            asserts.append(f"  - assert: {{unit: {red}, position: {vec(*red_end)}, tolerance: 0.05}}")

    half = (n / 2.0) * LANE_SPACING + 4.0
    name = f"reactions_combo_{combo_name(s, r, c)}"
    out = []
    out.append(f"# Generated by scripts/gen_reaction_scenarios.py -- edit that, not this file.")
    out.append(f"name: {name}")
    out.append("tags: [reactions]")
    out.append("description: >")
    out.append(f"  Reactions combination (issue #492): every blue subject has {toggles_text(s, r, c)};")
    out.append("  every red figure has all three off. Eight walled lanes, far enough apart that nothing")
    out.append("  crosses between them, each stage one situation; shot rolls are pinned to hits.")
    out.extend(lane_notes)
    out.append("")
    out.append("reactions:")
    out.append(f"  blue: {{shoot_on_sight: {str(s).lower()}, return_fire: {str(r).lower()}, "
               f"take_cover: {str(c).lower()}}}")
    out.append("")
    out.append("shot_rolls: [0.0]")
    out.append("")
    out.append("camera:")
    out.append(f"  target: {vec(16, 0)}")
    out.append("")
    out.append("map:")
    out.append(f"  half_extent: {fmt(half)}")
    out.append("  obstacles:")
    out.extend(obstacles)
    out.append("")
    out.append("units:")
    out.extend(units)
    out.append("")
    out.append("script:")
    out.extend(script)
    out.append("  - action: commit")
    out.append("  - assert: {round: 2}")
    out.extend(asserts)
    return name, "\n".join(out) + "\n"


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "tests/scenarios"
    for s, r, c in itertools.product((False, True), repeat=3):
        name, text = build(s, r, c)
        with open(os.path.join(out_dir, name + ".yaml"), "w") as f:
            f.write(text)
        print(name)


if __name__ == "__main__":
    main()

-- demo.lua — canned motion for the canonical 6-DOF arm (headless runner).
--
-- Run:   headless.exe examples/robot/scripts/demo.lua
--
-- The `arm` module is bound by the C runner. Joint indices are 1-based
-- (1..6). Every command prints an `[input]` log line; every time slice prints
-- a `[state]` line and — when debugging is on — the world coordinates of each
-- keypoint plus motion info.

arm.debug(true)    -- verbose: keypoints + motion per slice
arm.dt(0.05)       -- 50 ms time slice
arm.speed(0.6)     -- 0.6 rad/s joint speed cap

print("== home pose ==")
arm.home()
arm.where()

print("== animate joint 2 toward +0.9 rad ==")
arm.debug(false)   -- concise: only the state/input lines
arm.move_joint(2, 0.9)

print("== IK: move the end effector to a world target ==")
arm.debug(true)    -- verbose again
arm.move_pose(0.60, 0.30, 0.25)

print("== animate a full joint-space pose ==")
arm.debug(false)
arm.move_q({-0.4, 0.5, -0.8, 0.3, 0.2, -0.1})

print("== single-step by hand, then report ==")
arm.debug(true)
arm.step()          -- likely already settled; returns false
arm.where()

print("== back home ==")
arm.home()
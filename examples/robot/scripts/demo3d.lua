-- demo3d.lua — 3D demo motion (frame-driven, non-blocking waypoints).
--
-- Loaded by the robot3d module in the 3D demo. Every home() / move_* call
-- enqueues a joint-space waypoint; the module plays them back on a loop, moving
-- the arm a little each frame until it settles, then dwelling before the next
-- waypoint. move_pose(x,y,z) takes a Y-up WORLD target (matching the scene
-- axes) and solves IK at load time. Joint indices are 1-based.

arm.debug(true)   -- log waypoint transitions (and IK misses) to the Event log
arm.speed(0.9)    -- joint speed cap (rad/s)
arm.hold(0.5)     -- dwell after each waypoint

arm.home()
arm.wait(0.8)

-- joint-space warm-up
arm.move_joint(2, 0.9)    -- shoulder up
arm.wait(0.4)
arm.move_joint(3, -1.1)   -- elbow down
arm.wait(0.4)

-- IK waypoints (Y-up world targets, verified reachable)
arm.move_pose(0.60, 0.30, 0.25)   -- reach out +X
arm.move_pose(0.20, 0.45, 0.45)   -- swing to +Z
arm.move_pose(0.55, 0.50, 0.00)   -- raise up
arm.move_pose(0.40, 0.55, -0.30)  -- high, -Z side
arm.move_pose(0.30, 0.60, -0.40)  -- higher
arm.wait(0.6)

-- a full joint-space pose
arm.move_q({-0.4, 0.5, -0.8, 0.6, 0.4, -0.2})
arm.wait(0.6)

arm.home()
arm.wait(0.8)
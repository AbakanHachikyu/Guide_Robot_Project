# Guide robot — Gazebo Harmonic world

Requires Gazebo Harmonic (gz-sim 8), physics and Ogre2 sensor plugins. 
From the directory containing guide_world.sdf:
```bash
export GZ_SIM_RESOURCE_PATH="$PWD/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
gz sim -r guide_world.sdf
```
Headless server (GPU lidar and RGB sensor still need rendering support):
```bash
gz sim -s -r --headless-rendering guide_world.sdf
```

All files needed for the world are local; no Fuel fetch at runtime. 
The actor is an unmodified CC BY 4.0 mesh from Mingfei's Gazebo Fuel actor; see models/guide_actor/ATTRIBUTION.txt.

- World: guide_world; robot: guide_robot; human: walking_person.
- Robot: rectangular blue chassis 0.56 × 0.40 m, actual overall width 0.585 m, two 0.12 m-radius driven wheels, free rear spherical caster. Wheel spacing 0.51 m.
- Camera is at x=0.305 m, z=0.80 m in robot model coordinates, forward +X, no tilt; 640×480 RGB8 at 20 Hz, horizontal FOV 90°, gz.msgs.Image on /camera/image_raw.
- Planar GPU lidar at x=0.23 m, z=0.49 m; 360°, 720 samples, 10 Hz, 0.08–12 m on /scan (gz.msgs.LaserScan). Robot visuals set visibility_flags=1, lidar visibility_mask=2 to suppress own chassis, wheels, mast, bumper and camera; all environmental visuals retain default flags, GUI/RGB retain default mask. (SDFormat 1.9.)
- Differential-drive commands: /cmd_vel (gz.msgs.Twist); /odom (gz.msgs.Odometry), /tf (gz.msgs.Pose_V).
- Human begins (2.1,0) facing +X and walks a radius-2.5 m circle centered at (2.1,2.5), 0.32 m/s, ~49 s lap. Skin and animation use the tutorial's walking DAE, root Z=1 m. Gazebo actors are scripted and do not have physical contact responses.
- Obstacles, solid and visible: red passenger car (5.7,-0.85), green backpack (3.25,1.35), tree trunk (1.0,1.75). Geometry places the car outside and the bag and tree inside the walking circle, not in the person's scripted path. Their placements can require the following robot to avoid cutting the corner.
- Gazebo camera /scan may render the actor as a visible object; do not rely on actor physics colliding with the robot. Control the robot to maintain a safe following distance.

Official reference:
https://gazebosim.org/docs/harmonic/actors/
https://gazebosim.org/docs/harmonic/sensors/
https://gazebosim.org/docs/harmonic/moving_robot/

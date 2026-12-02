# Robot profiles catalogue

> **Scope.** For task authors naming a `robots.<name>.profile` and developers selecting a robot for
> GUIDE's motion layer. One row per robot profile. Source of truth: the folders under
> `guide_motion/guide_motion/robots/` (each with `description.json`) and the `ROBOTS` dict in
> `guide_motion/guide_motion/description.py`. Back to the [robots README](README.md).

## Profiles

| Folder | What it is | Files | Arm / TCP / gripper |
|---|---|---|---|
| `fr3/` | Franka Research 3, built from Isaac 6.0 asset `Robots/FrankaRobotics/FrankaFR3/fr3.usd`. Hand and finger masses from franka_description, `fr3_link8` and `fr3_hand_tcp` set to 1 g frames. | `fr3.urdf`, `fr3.xrdf`, `fr3.usda`, `description.json` | 7 joints `fr3_joint1..7`, TCP `fr3_hand_tcp`, gripper `fr3_finger_joint1` (scale 0.5, metres), wrist camera `fr3_hand/wrist_camera`. |
| `panda/` | Franka Emika Panda, built from Isaac 6.0 asset `Robots/FrankaRobotics/FrankaPanda/franka.usd`. All link masses overridden with franka_description's `fer` values. | `panda.urdf`, `panda.xrdf`, `panda.usda`, `description.json` | 7 joints `panda_joint1..7`, TCP `panda_hand_tcp`, gripper `panda_finger_joint1` (scale 0.5, metres), wrist camera `panda_hand/wrist_camera`. |

# guide_msgs

> **Scope** - *For task authors and solver developers.* The ROS 2 interface package of GUIDE:
> every message and service the simulator and the solvers exchange, with all fields. Source of
> truth: `guide_msgs/msg/*.msg` and `guide_msgs/srv/*.srv`; the list of generated interfaces is
> `rosidl_generate_interfaces` in `guide_msgs/CMakeLists.txt`.

`guide_msgs` is an `ament_cmake` package (`rosidl_default_generators`; depends on
`builtin_interfaces` and `geometry_msgs`). It holds 2 messages and 12 services.

```mermaid
flowchart LR
    S["Solver<br/>(GUIDE-EX tree)"] -->|"Randomize, Reset, PoseRequest,<br/>IsSuccess, set_prompt, recording"| G["GUIDE node<br/>/Sim_id"]
    U["operator"] -->|Register| G
    U -->|Demonstration| S
    S -->|MotionTarget| G
```

Build and use:
```bash
colcon build --packages-select guide_msgs
ros2 interface show guide_msgs/srv/Randomize
```

## Catalogue

All 2 messages and 12 services, with the service-to-server map and every field, are in
[CATALOGUE.md](CATALOGUE.md).

## Known gaps

- `Scenario.msg` says it has "the same fields as Randomize's", but the two are separate
  definitions; a change to one is not propagated to the other.
- `StopRecording.save_episode`, `Pose.message`, `Attribute.value` and several response
  `message` fields have no comment in their `.srv`; their meaning above is taken from the
  field names.

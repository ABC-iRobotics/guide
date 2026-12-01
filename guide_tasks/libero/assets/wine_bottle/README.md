# wine_bottle

LIBERO's `wine_bottle`, converted for Isaac Sim by GUIDE. It is **not** covered by GUIDE's GPL-3.0 licence.

- **Origin:** TurboSquid purchase (LIBERO class TurbosquidObjects); which model is unverified.
- **Source:** `libero/libero/assets/turbosquid_objects/wine_bottle/wine_bottle.xml` in [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) at commit `8f1084e`.
- **Changes made for GUIDE:**
  - MuJoCo MJCF/OBJ/MSH converted to USD with `mujoco_usd_converter` (`guide_core/scripts/spike_libero_convert.py`).
  - Physics overrides authored by `guide_bench` (`assets.py`); the welds of a movable disabled, so `object` is the one rigid body (maximum depenetration velocity 2.0 m/s, MuJoCo's own mass properties); collision-only geometry is hidden from rendering.
  - The visual meshes (`wine_bottle_red_main_vis`, `wine_bottle_red_cork_vis`, `wine_bottle_red_logo_vis`) are rebound to MDL materials (`SHADERS`).
  - The model (mesh data and textures) is not included: it is moved out of this folder (`externalize`); see the note below.
- **Licence:** TurboSquid Royalty Free licence: 'Giving away the 3D Model file itself is not allowed'; a model may ship incorporated in a larger creation, not in an open format others can download. LIBERO's 'Datasets: CC BY 4.0' line cannot grant more than TurboSquid did
  - The licence text of this folder: [LICENSE](LICENSE); the record of provenance for all LIBERO assets: [../../LICENSE-ASSETS.md](../../LICENSE-ASSETS.md).

## Notes

UNVERIFIED, redistribution likely prohibited. GUIDE does not distribute the model: this folder holds only GUIDE's own physics and material definition (collision boxes, mass, material bindings); the mesh data and textures are converted locally from your own LIBERO checkout into guide_tasks/libero/goal/models/ (see its README.md; per the licence report 2026-10-19 (tracker doc libero-licences)).

# wooden_cabinet

LIBERO's `wooden_cabinet`, converted for Isaac Sim by GUIDE. It is **not** covered by GUIDE's GPL-3.0 licence.

- **Origin:** LIBERO (Lifelong Robot Learning); origin of meshes and textures unknown.
- **Source:** `libero/libero/assets/articulated_objects/wooden_cabinet.xml` in [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) at commit `8f1084e`.
- **Changes made for GUIDE:**
  - MuJoCo MJCF/OBJ/MSH converted to USD with `mujoco_usd_converter` (`guide_core/scripts/spike_libero_convert.py`).
  - Physics overrides authored by `guide_bench` (`assets.py`); the weld of the fixture to the world is kept and any joint gets the damping MuJoCo gives it.
  - The visual meshes (`base/wooden_cabinet_base_vis`, `base/cabinet_top/wooden_cabinet_top_vis`, `base/cabinet_middle/wooden_cabinet_middle_vis`, `base/cabinet_bottom/wooden_cabinet_bottom_vis`, `base/cabinet_top/wooden_cabinet_top_handle_vis`, `base/cabinet_middle/wooden_cabinet_middle_handle_vis`, `base/cabinet_bottom/wooden_cabinet_bottom_handle_vis`) are rebound to MDL materials (`SHADERS`).
- **Licence:** No licence file for LIBERO's assets; LIBERO's code is MIT (https://github.com/Lifelong-Robot-Learning/LIBERO/blob/master/LICENSE) and its README lists 'Datasets: CC BY 4.0', whose scope (demos only, or also assets) is unclear
  - The licence text of this folder: [LICENSE](LICENSE); the record of provenance for all LIBERO assets: [../../LICENSE-ASSETS.md](../../LICENSE-ASSETS.md). Legal text: <https://github.com/Lifelong-Robot-Learning/LIBERO/blob/master/LICENSE>.

## Notes

Origin and redistribution terms unverified (per the licence report 2026-10-19 (tracker doc libero-licences)).

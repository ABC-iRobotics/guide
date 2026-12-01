# glazed_rim_porcelain_ramekin

LIBERO's `glazed_rim_porcelain_ramekin`, converted for Isaac Sim by GUIDE. It is **not** covered by GUIDE's GPL-3.0 licence.

- **Origin:** Google Scanned Objects (Google LLC) via LIBERO, re-modelled; origin not proven.
- **Source:** `libero/libero/assets/stable_scanned_objects/glazed_rim_porcelain_ramekin/glazed_rim_porcelain_ramekin.xml` in [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) at commit `8f1084e`.
- **Changes made for GUIDE:**
  - MuJoCo MJCF/OBJ/MSH converted to USD with `mujoco_usd_converter` (`guide_core/scripts/spike_libero_convert.py`).
  - Physics overrides authored by `guide_bench` (`assets.py`); the welds of a movable disabled, so `object` is the one rigid body (maximum depenetration velocity 2.0 m/s, MuJoCo's own mass properties); collision-only geometry is hidden from rendering.
  - The visual meshes (`glazed_rim_porcelain_ramekin_vis`) are rebound to MDL materials (`SHADERS`).
- **Licence:** CC BY 4.0 if the Google Scanned Objects origin holds (unverified), https://creativecommons.org/licenses/by/4.0/legalcode
  - The licence text of this folder: [LICENSE](LICENSE); the record of provenance for all LIBERO assets: [../../LICENSE-ASSETS.md](../../LICENSE-ASSETS.md). Legal text: <https://creativecommons.org/licenses/by/4.0/legalcode>.

## Notes

Attribute both Google Scanned Objects and LIBERO (per the licence report 2026-10-19 (tracker doc libero-licences)).

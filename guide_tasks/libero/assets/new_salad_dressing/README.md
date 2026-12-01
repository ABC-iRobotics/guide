# new_salad_dressing

LIBERO's `new_salad_dressing`, converted for Isaac Sim by GUIDE. It is **not** covered by GUIDE's GPL-3.0 licence.

- **Origin:** NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified.
- **Source:** `libero/libero/assets/stable_hope_objects/new_salad_dressing/new_salad_dressing.xml` in [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) at commit `8f1084e`.
- **Changes made for GUIDE:**
  - MuJoCo MJCF/OBJ/MSH converted to USD with `mujoco_usd_converter` (`guide_core/scripts/spike_libero_convert.py`).
  - Physics overrides authored by `guide_bench` (`assets.py`); the welds of a movable disabled, so `object` is the one rigid body (maximum depenetration velocity 2.0 m/s, MuJoCo's own mass properties); collision-only geometry is hidden from rendering.
  - The visual meshes (`sald_dressing_body/textured_vis`) are rebound to MDL materials (`SHADERS`).
- **Licence:** CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode
  - The licence text of this folder: [LICENSE](LICENSE); the record of provenance for all LIBERO assets: [../../LICENSE-ASSETS.md](../../LICENSE-ASSETS.md). Legal text: <https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode>.

## Notes

NonCommercial and ShareAlike: not usable commercially, adaptations stay CC BY-NC-SA 4.0; likely incompatible with GPL terms, so kept as a separately licensed file (per the licence report 2026-10-19 (tracker doc libero-licences); BOP lists CC BY-SA 4.0, the stricter is assumed).

# Models GUIDE does not distribute

`wine_rack` and `wine_bottle` (LIBERO-Goal) and `wooden_tray`, `moka_pot`, `wooden_two_layer_shelf`, `porcelain_mug`, `red_coffee_mug`, `white_yellow_mug`, `desk_caddy`, `black_book` and `yellow_book` (LIBERO-90) are TurboSquid purchases, and TurboSquid's licence does not allow giving away the model
files. `../../assets/<asset>/` therefore hold only GUIDE's own definition of the asset (collision
boxes from LIBERO's MJCF, mass, material bindings). The mesh data and the textures are not in the repository: the committed
`.usda` files reference this folder, and the folders `models/<asset>/` are git-ignored.

Fill them once, from your own copy of LIBERO (https://github.com/Lifelong-Robot-Learning/LIBERO, commit 8f1084e):

    guide-bench assets libero --out <repo>/guide_tasks/libero --libero <LIBERO>/libero/libero

That converts LIBERO's original MJCF and meshes (`guide_core/scripts/spike_libero_convert.py`, needs `mujoco_usd_converter`) and puts
`GeometryLibrary.usdc`, `MaterialsLibrary.usdc` and `Textures/` into `models/<asset>/`. Until then registering a Goal task fails with
`scene recipe asset files are missing` and the names of the missing files, and `guide-bench translate` refuses the Goal suite and the LIBERO-90 tasks that use them (the tray: living room scenes 3 and 4; the moka pot: kitchen scene 3; the shelf: kitchen scene 9; the mugs: living room scenes 5 and 6, kitchen scene 6; the caddy and the books: study scenes 1-4).

The per-asset switch is `MODEL_EXTERNAL` in `guide_bench/readers/libero.py` (asset -> the suite whose `models/` folder holds it; an
asset used by several suites names one suite's folder).

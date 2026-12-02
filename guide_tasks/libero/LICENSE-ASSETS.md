# LIBERO assets in GUIDE: provenance and licences

The files under `assets/` are **not part of GUIDE and are not covered by GUIDE's GPL-3.0 licence.** They are under licences different from GUIDE's.

- Each asset keeps the licence of its source. The licences are listed below and in the `LICENSE` file in each asset's folder.
- The assets (except the meshes of the TurboSquid models `wine_rack`, `wine_bottle`, `wooden_tray`, `moka_pot`, `wooden_two_layer_shelf`, `porcelain_mug`, `red_coffee_mug`, `white_yellow_mug`, `desk_caddy`, `black_book` and `yellow_book`, see below) ship beside GUIDE as an aggregate, converted for Isaac Sim, so that the LIBERO tasks under `spatial/`, `goal/`, `object/`, `90/` and `10/` run without a LIBERO checkout (the TurboSquid meshes excepted).
- Check an asset's licence before you redistribute it or use it commercially: `cookies` and the other HOPE items (`cream_cheese` and the Object suite's groceries) are non-commercial and share-alike, and the terms of `wooden_cabinet`, `flat_stove`, `white_cabinet` and `microwave` are unverified.
- This file is a record of provenance, not legal advice.

The stages (`stage/`) and the task configurations (`spatial/`, `goal/`, `object/`) are GUIDE's own work under GUIDE's licence.

The wood of the cabinet (carcass and drawers), the metal of its handles (and of the white cabinet's handles and the microwave's button, feet and handle: the same `Steel_Stainless`) and the wood of the stage's table are NVIDIA Base materials (`NVIDIA/Materials/Base/Wood/Walnut.mdl`, `Metals/Steel_Stainless.mdl`, `Wood/Ash.mdl`), and the flat stove's body and burner plate are the vMaterials paint `Agent_Gray_Matte` (`NVIDIA/Materials/vMaterials_2/Paint/Carpaint/Carpaint_Solid.mdl`), all loaded by URL from NVIDIA's asset server when the scene is opened. They are under the NVIDIA Omniverse License, not GUIDE's GPL-3.0, and are not part of this repository. The floor of the Object suite's stage (`stage/floor.usda`) is the NVIDIA Base material `Stone/Porcelain_Tile_6_Linen.mdl` (a light porcelain tile, standing in for LIBERO's own `tile_grigia_caldera_porcelain_floor.png`, which is not shipped), likewise loaded by URL and under the NVIDIA Omniverse License. The tray's wood is `Wood/Oak.mdl` (tinted to LIBERO's crate wood) and the shelf's the same `Wood/Walnut.mdl` as the cabinet's, the moka pot's body is `Metals/Aluminum_Cast.mdl` and its handle, like the frypan's, `Plastics/Plastic_ABS.mdl`, and the frypan's pan is the vMaterials variant `Aluminum_Scratched_Dark_Matte` of `NVIDIA/Materials/vMaterials_2/Metal/Aluminum_Scratched.mdl`, all loaded by URL and under the NVIDIA Omniverse License as above: the three TurboSquid models carry none of their seller's textures. The mugs' glaze is `Stone/Porcelain_Smooth.mdl` (NVIDIA Base, by URL, under the NVIDIA Omniverse License as above); the red and the yellow-and-white mug put their own albedo (the seller's texture, local only) on it. The study's caddy is `Wood/Mahogany.mdl` and the books' surface `Wall_Board/Paper.mdl` under their own albedo (NVIDIA Base, by URL, as above). The other materials are Isaac Sim's own `OmniPBR` and `OmniPBR_ClearCoat` (BSD-3-Clause), referenced by name, and the dome light's HDRI (`NVIDIA/Assets/Skies/Indoor/studio_small_04_4k.hdr`) is likewise loaded by URL. The stage no longer ships LIBERO's table texture (`martin_novak_wood_table.png`); the table's wood is the Ash material above.

## Source

- **LIBERO:** Liu et al., "LIBERO: Benchmarking Knowledge Transfer for Lifelong Robot Learning", NeurIPS 2023
  Datasets and Benchmarks, https://github.com/Lifelong-Robot-Learning/LIBERO at commit 8f1084e, directory
  `libero/libero/assets/`.
  - LIBERO's code is MIT-licensed (text below).
  - Its README lists "Datasets: CC BY 4.0"; the scope of that line (demos only, or also assets) is unclear.
  - The repository has no separate licence or attribution file for its 3D assets.
- **Changes for GUIDE:**
  - MuJoCo MJCF/OBJ/MSH converted to USD with `mujoco_usd_converter` (`guide_core/scripts/spike_libero_convert.py`);
  - physics overrides authored by `guide_bench` (`assets.py`): the welds of movable objects disabled, and collision-only geometry hidden from rendering, and the visual meshes rebound to MDL materials.

## Per asset

| Asset | Origin | Licence | Notes |
|---|---|---|---|
| `plate` | Google Scanned Objects, Google LLC | CC BY 4.0, https://creativecommons.org/licenses/by/4.0/legalcode | The original model files carry Google LLC's CC BY 4.0 header. |
| `akita_black_bowl` | Google Scanned Objects (Google LLC) via LIBERO, re-modelled; origin not proven | CC BY 4.0 if the Google Scanned Objects origin holds (unverified), https://creativecommons.org/licenses/by/4.0/legalcode | Attribute both Google Scanned Objects and LIBERO. |
| `glazed_rim_porcelain_ramekin` | as above | as above | as above |
| `cookies` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | NonCommercial and ShareAlike: not usable commercially, adaptations stay CC BY-NC-SA 4.0; likely incompatible with GPL terms, so kept as a separately licensed file. BOP lists CC BY-SA 4.0; the stricter is assumed. |
| `cream_cheese` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file. |
| `wine_rack` | TurboSquid purchase by LIBERO (class `TurbosquidObjects`); which model is unverified | TurboSquid Royalty Free licence: giving away the model files themselves is not allowed. LIBERO's "Datasets: CC BY 4.0" line cannot grant more than TurboSquid did | **The model is not included.** `assets/wine_rack/` holds only GUIDE's own physics and material definition; the mesh data and textures are converted locally from your own LIBERO checkout into `goal/models/wine_rack/` (git-ignored, see `goal/models/README.md`). |
| `wine_bottle` | as above | as above | as above |
| `wooden_cabinet` | LIBERO (Lifelong Robot Learning); origin of meshes and textures unknown | No licence file for LIBERO's assets; LIBERO's code is MIT and its README lists "Datasets: CC BY 4.0", whose scope (demos only, or also assets) is unclear | Origin and redistribution terms unverified. |
| `flat_stove` | as above | as above | as above |
| `alphabet_soup` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `bbq_sauce` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `butter` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `chocolate_pudding` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `ketchup` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `milk` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `orange_juice` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `salad_dressing` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `tomato_sauce` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-Object). |
| `basket` | LIBERO class `Basket` (a `GoogleScannedObject`, folder `stable_scanned_objects`): Google Scanned Objects (Google LLC) via LIBERO; origin not proven | CC BY 4.0 if the Google Scanned Objects origin holds (unverified), https://creativecommons.org/licenses/by/4.0/legalcode | Attribute both Google Scanned Objects and LIBERO; LIBERO has no licence file for the model (LIBERO-Object). |
| `white_cabinet` | LIBERO (Lifelong Robot Learning); origin of meshes and textures unknown | No licence file for LIBERO's assets; LIBERO's code is MIT and its README lists "Datasets: CC BY 4.0", whose scope (demos only, or also assets) is unclear | Origin and redistribution terms unverified (LIBERO-90, K5). Its texture `white_wood.png` ships in the folder like the wooden cabinet's. |
| `microwave` | as above | as above | as above (LIBERO-90, K7: a static obstacle there). It has no texture of its own in the converted USD (LIBERO's metal is a cube texture the converter drops): plain colours and the NVIDIA steel above. |
| `white_bowl` | Google Scanned Objects (Google LLC) via LIBERO, re-modelled; origin not proven | CC BY 4.0 if the Google Scanned Objects origin holds (unverified), https://creativecommons.org/licenses/by/4.0/legalcode | Attribute both Google Scanned Objects and LIBERO (LIBERO-90, K7). |


| `new_salad_dressing` | NVIDIA HOPE dataset (Tyree et al., IROS 2022), https://github.com/swtyree/hope-dataset; whether LIBERO's mesh is HOPE verbatim or modified is unverified | CC BY-NC-SA 4.0, https://creativecommons.org/licenses/by-nc-sa/4.0/legalcode | As `cookies`: NonCommercial and ShareAlike, kept as a separately licensed file (LIBERO-90, L4). Its own label texture (`texture_map.png`, 2048 x 2048) is kept: it is what makes the bottle that bottle. |
| `chefmate_8_frypan` | Google Scanned Objects (Google LLC) via LIBERO; origin not proven | CC BY 4.0 if the Google Scanned Objects origin holds (unverified), https://creativecommons.org/licenses/by/4.0/legalcode | Attribute both Google Scanned Objects and LIBERO (LIBERO-90, K3 and K9: a scene prop beside the stove). The scan's texture is not used: the pan and its handle are NVIDIA materials (above). |
| `wooden_tray` | TurboSquid purchase by LIBERO (class `TurbosquidObjects`); which model is unverified | TurboSquid Royalty Free licence: giving away the model files themselves is not allowed. LIBERO's "Datasets: CC BY 4.0" line cannot grant more than TurboSquid did | **The model is not included** (LIBERO-90, L3 and L4). `assets/wooden_tray/` holds only GUIDE's own physics and material definition; the mesh data is converted locally from your own LIBERO checkout into `goal/models/wooden_tray/` (git-ignored). The seller's texture is not used: the wood is NVIDIA's `Wood/Oak.mdl`. |
| `moka_pot` | as above | as above | **The model is not included** (LIBERO-90, K3: a scene prop beside the stove). As `wooden_tray`; the metal is NVIDIA's `Metals/Aluminum_Cast.mdl` and the handle `Plastics/Plastic_ABS.mdl`. |
| `wooden_two_layer_shelf` | as above | as above | **The model is not included** (LIBERO-90, K9: a fixture beside the stove). As `wooden_tray`; the wood is NVIDIA's `Wood/Walnut.mdl`. |
| `porcelain_mug` | TurboSquid purchase by LIBERO (class `TurbosquidObjects`); which model is unverified | TurboSquid Royalty Free licence: giving away the model files themselves is not allowed. LIBERO's "Datasets: CC BY 4.0" line cannot grant more than TurboSquid did | **The model is not included** (LIBERO-90 and LIBERO-10, L5, L6, K6). As `wooden_tray`. The seller's texture is not used: the glaze is NVIDIA's `Stone/Porcelain_Smooth.mdl` (its normal and ORM maps). |
| `red_coffee_mug` | as above | as above | **The model is not included** (LIBERO-90 and LIBERO-10, L5, L6). As `wooden_tray`. The surface is NVIDIA's `Stone/Porcelain_Smooth.mdl` under the seller's own albedo texture (4096 x 4096, kept at its source resolution: the white ornament on the red is what identifies the mug); the texture stays in the git-ignored `goal/models/red_coffee_mug/`. |
| `white_yellow_mug` | as above | as above | **The model is not included** (LIBERO-90 and LIBERO-10, L5, K6). As `red_coffee_mug`: the yellow stripes are the mug's identity. |
| `desk_caddy` | as above | as above | **The model is not included** (LIBERO-90 and LIBERO-10, study scenes 1-3: a fixture with four compartments). As `wooden_tray`; the seller's texture is not used: the wood is NVIDIA's `Wood/Mahogany.mdl`, tinted darker. |
| `black_book` | as above | as above | **The model is not included** (LIBERO-90 and LIBERO-10, study scenes 1-4). As `red_coffee_mug`: NVIDIA's `Wall_Board/Paper.mdl` under the seller's own albedo (the black cover and the white page block identify the book). |
| `yellow_book` | as above | as above | **The model is not included** (LIBERO-90, study scene 4). As `black_book`: the yellow cover is the book's identity. |


The TurboSquid assets `wine_rack`, `wine_bottle`, `wooden_tray`, `moka_pot`, `wooden_two_layer_shelf`, `porcelain_mug`, `red_coffee_mug`, `white_yellow_mug`, `desk_caddy`, `black_book` and `yellow_book` are the exception to the aggregate above: their models are not part of this repository.

Attribution:
- "Google Scanned Objects, Google LLC, CC BY 4.0" (https://arxiv.org/abs/2204.11918);
- "HOPE, NVIDIA Corporation, CC BY-NC-SA 4.0";
- "LIBERO, Liu et al. 2023, Lifelong Robot Learning".

## LIBERO's licence (code)

    MIT License

    Copyright (c) 2023 Lifelong Robot Learning

    Permission is hereby granted, free of charge, to any person obtaining a copy
    of this software and associated documentation files (the "Software"), to deal
    in the Software without restriction, including without limitation the rights
    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
    copies of the Software, and to permit persons to whom the Software is
    furnished to do so, subject to the following conditions:

    The above copyright notice and this permission notice shall be included in all
    copies or substantial portions of the Software.

    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
    SOFTWARE.

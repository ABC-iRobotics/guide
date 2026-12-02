# libero catalogue

> **Scope** - *For task authors* who pick a LIBERO task or asset. It lists every task folder
> of the five suites with its language instruction, the tasks that are not converted, and every
> converted asset. Source of truth: `<suite>/<task>/config/task.yaml` (`language.task`) and the
> folders under `assets/`. Layout, mapping onto GUIDE and settings are in the [README](README.md).

## Suites

| Suite | LIBERO tasks | Converted | Stage | Arrangements |
|---|---:|---:|---|---:|
| `spatial` | 10 | 10 | `main_table.usda` | 10 x 100 |
| `object` | 10 | 10 | `floor.usda` | 10 x 100 |
| `goal` | 10 | 10 | `main_table.usda` | 10 x 100 |
| `10` | 10 | 8 | 5 x `living_room_table.usda`, 3 x `kitchen_table.usda` | 8 x 100 |
| `90` | 90 | 84 | 42 x `kitchen_table.usda`, 27 x `living_room_table.usda`, 15 x `study_table.usda` | 84 x 100 |
| **Total** | **130** | **122** | | **12200** |

Each task has 100 arrangements in `config/arrangements.yaml`: `demo_0` .. `demo_49` and `eval_0` ..
`eval_49`. Folder names in `10/` and `90/` carry LIBERO's scene prefix (`KITCHEN_SCENE<n>_`,
`LIVING_ROOM_SCENE<n>_`, `STUDY_SCENE<n>_`); the other suites use the instruction text alone. The
8 tasks marked **not converted** below have no folder; the reasons are in the README section
[Not converted](README.md#not-converted). The table is generated from the tree.

## Tasks

| Suite | Folder | Language instruction |
|---|---|---|
| `spatial` | `pick_up_the_black_bowl_between_the_plate_and_the_ramekin_and_place_it_on_the_plate` | pick up the black bowl between the plate and the ramekin and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_from_table_center_and_place_it_on_the_plate` | pick up the black bowl from table center and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_in_the_top_drawer_of_the_wooden_cabinet_and_place_it_on_the_plate` | pick up the black bowl in the top drawer of the wooden cabinet and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_next_to_the_cookie_box_and_place_it_on_the_plate` | pick up the black bowl next to the cookie box and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_next_to_the_plate_and_place_it_on_the_plate` | pick up the black bowl next to the plate and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_next_to_the_ramekin_and_place_it_on_the_plate` | pick up the black bowl next to the ramekin and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_on_the_cookie_box_and_place_it_on_the_plate` | pick up the black bowl on the cookie box and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_on_the_ramekin_and_place_it_on_the_plate` | pick up the black bowl on the ramekin and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_on_the_stove_and_place_it_on_the_plate` | pick up the black bowl on the stove and place it on the plate |
| `spatial` | `pick_up_the_black_bowl_on_the_wooden_cabinet_and_place_it_on_the_plate` | pick up the black bowl on the wooden cabinet and place it on the plate |
| `object` | `pick_up_the_alphabet_soup_and_place_it_in_the_basket` | pick up the alphabet soup and place it in the basket |
| `object` | `pick_up_the_bbq_sauce_and_place_it_in_the_basket` | pick up the bbq sauce and place it in the basket |
| `object` | `pick_up_the_butter_and_place_it_in_the_basket` | pick up the butter and place it in the basket |
| `object` | `pick_up_the_chocolate_pudding_and_place_it_in_the_basket` | pick up the chocolate pudding and place it in the basket |
| `object` | `pick_up_the_cream_cheese_and_place_it_in_the_basket` | pick up the cream cheese and place it in the basket |
| `object` | `pick_up_the_ketchup_and_place_it_in_the_basket` | pick up the ketchup and place it in the basket |
| `object` | `pick_up_the_milk_and_place_it_in_the_basket` | pick up the milk and place it in the basket |
| `object` | `pick_up_the_orange_juice_and_place_it_in_the_basket` | pick up the orange juice and place it in the basket |
| `object` | `pick_up_the_salad_dressing_and_place_it_in_the_basket` | pick up the salad dressing and place it in the basket |
| `object` | `pick_up_the_tomato_sauce_and_place_it_in_the_basket` | pick up the tomato sauce and place it in the basket |
| `goal` | `open_the_middle_drawer_of_the_cabinet` | open the middle drawer of the cabinet |
| `goal` | `open_the_top_drawer_and_put_the_bowl_inside` | open the top drawer and put the bowl inside |
| `goal` | `push_the_plate_to_the_front_of_the_stove` | push the plate to the front of the stove |
| `goal` | `put_the_bowl_on_the_plate` | put the bowl on the plate |
| `goal` | `put_the_bowl_on_the_stove` | put the bowl on the stove |
| `goal` | `put_the_bowl_on_top_of_the_cabinet` | put the bowl on top of the cabinet |
| `goal` | `put_the_cream_cheese_in_the_bowl` | put the cream cheese in the bowl |
| `goal` | `put_the_wine_bottle_on_the_rack` | put the wine bottle on the rack |
| `goal` | `put_the_wine_bottle_on_top_of_the_cabinet` | put the wine bottle on top of the cabinet |
| `goal` | `turn_on_the_stove` | turn on the stove |
| `10` | `KITCHEN_SCENE3_turn_on_the_stove_and_put_the_moka_pot_on_it` | turn on the stove and put the moka pot on it |
| `10` | `KITCHEN_SCENE4_put_the_black_bowl_in_the_bottom_drawer_of_the_cabinet_and_close_it` | put the black bowl in the bottom drawer of the cabinet and close it |
| `10` | `KITCHEN_SCENE6_put_the_yellow_and_white_mug_in_the_microwave_and_close_it` (**not converted**, [why](README.md#not-converted)) | put the yellow and white mug in the microwave and close it |
| `10` | `KITCHEN_SCENE8_put_both_moka_pots_on_the_stove` | put both moka pots on the stove |
| `10` | `LIVING_ROOM_SCENE1_put_both_the_alphabet_soup_and_the_cream_cheese_box_in_the_basket` | put both the alphabet soup and the cream cheese box in the basket |
| `10` | `LIVING_ROOM_SCENE2_put_both_the_alphabet_soup_and_the_tomato_sauce_in_the_basket` | put both the alphabet soup and the tomato sauce in the basket |
| `10` | `LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket` | put both the cream cheese box and the butter in the basket |
| `10` | `LIVING_ROOM_SCENE5_put_the_white_mug_on_the_left_plate_and_put_the_yellow_and_white_mug_on_the_right_plate` | put the white mug on the left plate and put the yellow and white mug on the right plate |
| `10` | `LIVING_ROOM_SCENE6_put_the_white_mug_on_the_plate_and_put_the_chocolate_pudding_to_the_right_of_the_plate` | put the white mug on the plate and put the chocolate pudding to the right of the plate |
| `10` | `STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_back_compartment_of_the_caddy` (**not converted**, [why](README.md#not-converted)) | pick up the book and place it in the back compartment of the caddy |
| `90` | `KITCHEN_SCENE10_close_the_top_drawer_of_the_cabinet` | close the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE10_close_the_top_drawer_of_the_cabinet_and_put_the_black_bowl_on_top_of_it` | close the top drawer of the cabinet and put the black bowl on top of it |
| `90` | `KITCHEN_SCENE10_put_the_black_bowl_in_the_top_drawer_of_the_cabinet` | put the black bowl in the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE10_put_the_butter_at_the_back_in_the_top_drawer_of_the_cabinet_and_close_it` | put the butter at the back in the top drawer of the cabinet and close it |
| `90` | `KITCHEN_SCENE10_put_the_butter_at_the_front_in_the_top_drawer_of_the_cabinet_and_close_it` | put the butter at the front in the top drawer of the cabinet and close it |
| `90` | `KITCHEN_SCENE10_put_the_chocolate_pudding_in_the_top_drawer_of_the_cabinet_and_close_it` | put the chocolate pudding in the top drawer of the cabinet and close it |
| `90` | `KITCHEN_SCENE1_open_the_bottom_drawer_of_the_cabinet` | open the bottom drawer of the cabinet |
| `90` | `KITCHEN_SCENE1_open_the_top_drawer_of_the_cabinet` | open the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE1_open_the_top_drawer_of_the_cabinet_and_put_the_bowl_in_it` | open the top drawer of the cabinet and put the bowl in it |
| `90` | `KITCHEN_SCENE1_put_the_black_bowl_on_the_plate` | put the black bowl on the plate |
| `90` | `KITCHEN_SCENE1_put_the_black_bowl_on_top_of_the_cabinet` | put the black bowl on top of the cabinet |
| `90` | `KITCHEN_SCENE2_open_the_top_drawer_of_the_cabinet` | open the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE2_put_the_black_bowl_at_the_back_on_the_plate` | put the black bowl at the back on the plate |
| `90` | `KITCHEN_SCENE2_put_the_black_bowl_at_the_front_on_the_plate` | put the black bowl at the front on the plate |
| `90` | `KITCHEN_SCENE2_put_the_middle_black_bowl_on_the_plate` | put the middle black bowl on the plate |
| `90` | `KITCHEN_SCENE2_put_the_middle_black_bowl_on_top_of_the_cabinet` | put the middle black bowl on top of the cabinet |
| `90` | `KITCHEN_SCENE2_stack_the_black_bowl_at_the_front_on_the_black_bowl_in_the_middle` | stack the black bowl at the front on the black bowl in the middle |
| `90` | `KITCHEN_SCENE2_stack_the_middle_black_bowl_on_the_back_black_bowl` | stack the middle black bowl on the back black bowl |
| `90` | `KITCHEN_SCENE3_put_the_frying_pan_on_the_stove` | put the frying pan on the stove |
| `90` | `KITCHEN_SCENE3_put_the_moka_pot_on_the_stove` | put the moka pot on the stove |
| `90` | `KITCHEN_SCENE3_turn_on_the_stove` | turn on the stove |
| `90` | `KITCHEN_SCENE3_turn_on_the_stove_and_put_the_frying_pan_on_it` | turn on the stove and put the frying pan on it |
| `90` | `KITCHEN_SCENE4_close_the_bottom_drawer_of_the_cabinet` | close the bottom drawer of the cabinet |
| `90` | `KITCHEN_SCENE4_close_the_bottom_drawer_of_the_cabinet_and_open_the_top_drawer` (**not converted**, [why](README.md#not-converted)) | close the bottom drawer of the cabinet and open the top drawer |
| `90` | `KITCHEN_SCENE4_put_the_black_bowl_in_the_bottom_drawer_of_the_cabinet` | put the black bowl in the bottom drawer of the cabinet |
| `90` | `KITCHEN_SCENE4_put_the_black_bowl_on_top_of_the_cabinet` | put the black bowl on top of the cabinet |
| `90` | `KITCHEN_SCENE4_put_the_wine_bottle_in_the_bottom_drawer_of_the_cabinet` | put the wine bottle in the bottom drawer of the cabinet |
| `90` | `KITCHEN_SCENE4_put_the_wine_bottle_on_the_wine_rack` (**not converted**, [why](README.md#not-converted)) | put the wine bottle on the wine rack |
| `90` | `KITCHEN_SCENE5_close_the_top_drawer_of_the_cabinet` | close the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE5_put_the_black_bowl_in_the_top_drawer_of_the_cabinet` | put the black bowl in the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE5_put_the_black_bowl_on_the_plate` | put the black bowl on the plate |
| `90` | `KITCHEN_SCENE5_put_the_black_bowl_on_top_of_the_cabinet` | put the black bowl on top of the cabinet |
| `90` | `KITCHEN_SCENE5_put_the_ketchup_in_the_top_drawer_of_the_cabinet` | put the ketchup in the top drawer of the cabinet |
| `90` | `KITCHEN_SCENE6_close_the_microwave` | close the microwave |
| `90` | `KITCHEN_SCENE6_put_the_yellow_and_white_mug_to_the_front_of_the_white_mug` | put the yellow and white mug to the front of the white mug |
| `90` | `KITCHEN_SCENE7_open_the_microwave` | open the microwave |
| `90` | `KITCHEN_SCENE7_put_the_white_bowl_on_the_plate` | put the white bowl on the plate |
| `90` | `KITCHEN_SCENE7_put_the_white_bowl_to_the_right_of_the_plate` | put the white bowl to the right of the plate |
| `90` | `KITCHEN_SCENE8_put_the_right_moka_pot_on_the_stove` | put the right moka pot on the stove |
| `90` | `KITCHEN_SCENE8_turn_off_the_stove` | turn off the stove |
| `90` | `KITCHEN_SCENE9_put_the_frying_pan_on_the_cabinet_shelf` (**not converted**, [why](README.md#not-converted)) | put the frying pan on the cabinet shelf |
| `90` | `KITCHEN_SCENE9_put_the_frying_pan_on_top_of_the_cabinet` (**not converted**, [why](README.md#not-converted)) | put the frying pan on top of the cabinet |
| `90` | `KITCHEN_SCENE9_put_the_frying_pan_under_the_cabinet_shelf` | put the frying pan under the cabinet shelf |
| `90` | `KITCHEN_SCENE9_put_the_white_bowl_on_top_of_the_cabinet` | put the white bowl on top of the cabinet |
| `90` | `KITCHEN_SCENE9_turn_on_the_stove` | turn on the stove |
| `90` | `KITCHEN_SCENE9_turn_on_the_stove_and_put_the_frying_pan_on_it` | turn on the stove and put the frying pan on it |
| `90` | `LIVING_ROOM_SCENE1_pick_up_the_alphabet_soup_and_put_it_in_the_basket` | pick up the alphabet soup and put it in the basket |
| `90` | `LIVING_ROOM_SCENE1_pick_up_the_cream_cheese_box_and_put_it_in_the_basket` | pick up the cream cheese box and put it in the basket |
| `90` | `LIVING_ROOM_SCENE1_pick_up_the_ketchup_and_put_it_in_the_basket` | pick up the ketchup and put it in the basket |
| `90` | `LIVING_ROOM_SCENE1_pick_up_the_tomato_sauce_and_put_it_in_the_basket` | pick up the tomato sauce and put it in the basket |
| `90` | `LIVING_ROOM_SCENE2_pick_up_the_alphabet_soup_and_put_it_in_the_basket` | pick up the alphabet soup and put it in the basket |
| `90` | `LIVING_ROOM_SCENE2_pick_up_the_butter_and_put_it_in_the_basket` | pick up the butter and put it in the basket |
| `90` | `LIVING_ROOM_SCENE2_pick_up_the_milk_and_put_it_in_the_basket` | pick up the milk and put it in the basket |
| `90` | `LIVING_ROOM_SCENE2_pick_up_the_orange_juice_and_put_it_in_the_basket` | pick up the orange juice and put it in the basket |
| `90` | `LIVING_ROOM_SCENE2_pick_up_the_tomato_sauce_and_put_it_in_the_basket` | pick up the tomato sauce and put it in the basket |
| `90` | `LIVING_ROOM_SCENE3_pick_up_the_alphabet_soup_and_put_it_in_the_tray` | pick up the alphabet soup and put it in the tray |
| `90` | `LIVING_ROOM_SCENE3_pick_up_the_butter_and_put_it_in_the_tray` | pick up the butter and put it in the tray |
| `90` | `LIVING_ROOM_SCENE3_pick_up_the_cream_cheese_and_put_it_in_the_tray` | pick up the cream cheese and put it in the tray |
| `90` | `LIVING_ROOM_SCENE3_pick_up_the_ketchup_and_put_it_in_the_tray` | pick up the ketchup and put it in the tray |
| `90` | `LIVING_ROOM_SCENE3_pick_up_the_tomato_sauce_and_put_it_in_the_tray` | pick up the tomato sauce and put it in the tray |
| `90` | `LIVING_ROOM_SCENE4_pick_up_the_black_bowl_on_the_left_and_put_it_in_the_tray` | pick up the black bowl on the left and put it in the tray |
| `90` | `LIVING_ROOM_SCENE4_pick_up_the_chocolate_pudding_and_put_it_in_the_tray` | pick up the chocolate pudding and put it in the tray |
| `90` | `LIVING_ROOM_SCENE4_pick_up_the_salad_dressing_and_put_it_in_the_tray` | pick up the salad dressing and put it in the tray |
| `90` | `LIVING_ROOM_SCENE4_stack_the_left_bowl_on_the_right_bowl_and_place_them_in_the_tray` | stack the left bowl on the right bowl and place them in the tray |
| `90` | `LIVING_ROOM_SCENE4_stack_the_right_bowl_on_the_left_bowl_and_place_them_in_the_tray` | stack the right bowl on the left bowl and place them in the tray |
| `90` | `LIVING_ROOM_SCENE5_put_the_red_mug_on_the_left_plate` | put the red mug on the left plate |
| `90` | `LIVING_ROOM_SCENE5_put_the_red_mug_on_the_right_plate` | put the red mug on the right plate |
| `90` | `LIVING_ROOM_SCENE5_put_the_white_mug_on_the_left_plate` | put the white mug on the left plate |
| `90` | `LIVING_ROOM_SCENE5_put_the_yellow_and_white_mug_on_the_right_plate` | put the yellow and white mug on the right plate |
| `90` | `LIVING_ROOM_SCENE6_put_the_chocolate_pudding_to_the_left_of_the_plate` | put the chocolate pudding to the left of the plate |
| `90` | `LIVING_ROOM_SCENE6_put_the_chocolate_pudding_to_the_right_of_the_plate` | put the chocolate pudding to the right of the plate |
| `90` | `LIVING_ROOM_SCENE6_put_the_red_mug_on_the_plate` | put the red mug on the plate |
| `90` | `LIVING_ROOM_SCENE6_put_the_white_mug_on_the_plate` | put the white mug on the plate |
| `90` | `STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_front_compartment_of_the_caddy` | pick up the book and place it in the front compartment of the caddy |
| `90` | `STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_left_compartment_of_the_caddy` | pick up the book and place it in the left compartment of the caddy |
| `90` | `STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_right_compartment_of_the_caddy` | pick up the book and place it in the right compartment of the caddy |
| `90` | `STUDY_SCENE1_pick_up_the_yellow_and_white_mug_and_place_it_to_the_right_of_the_caddy` | pick up the yellow and white mug and place it to the right of the caddy |
| `90` | `STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_back_compartment_of_the_caddy` (**not converted**, [why](README.md#not-converted)) | pick up the book and place it in the back compartment of the caddy |
| `90` | `STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_front_compartment_of_the_caddy` | pick up the book and place it in the front compartment of the caddy |
| `90` | `STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_left_compartment_of_the_caddy` | pick up the book and place it in the left compartment of the caddy |
| `90` | `STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_right_compartment_of_the_caddy` | pick up the book and place it in the right compartment of the caddy |
| `90` | `STUDY_SCENE3_pick_up_the_book_and_place_it_in_the_front_compartment_of_the_caddy` | pick up the book and place it in the front compartment of the caddy |
| `90` | `STUDY_SCENE3_pick_up_the_book_and_place_it_in_the_left_compartment_of_the_caddy` | pick up the book and place it in the left compartment of the caddy |
| `90` | `STUDY_SCENE3_pick_up_the_book_and_place_it_in_the_right_compartment_of_the_caddy` | pick up the book and place it in the right compartment of the caddy |
| `90` | `STUDY_SCENE3_pick_up_the_red_mug_and_place_it_to_the_right_of_the_caddy` | pick up the red mug and place it to the right of the caddy |
| `90` | `STUDY_SCENE3_pick_up_the_white_mug_and_place_it_to_the_right_of_the_caddy` | pick up the white mug and place it to the right of the caddy |
| `90` | `STUDY_SCENE4_pick_up_the_book_in_the_middle_and_place_it_on_the_cabinet_shelf` | pick up the book in the middle and place it on the cabinet shelf |
| `90` | `STUDY_SCENE4_pick_up_the_book_on_the_left_and_place_it_on_top_of_the_shelf` | pick up the book on the left and place it on top of the shelf |
| `90` | `STUDY_SCENE4_pick_up_the_book_on_the_right_and_place_it_on_the_cabinet_shelf` | pick up the book on the right and place it on the cabinet shelf |
| `90` | `STUDY_SCENE4_pick_up_the_book_on_the_right_and_place_it_under_the_cabinet_shelf` (**not converted**, [why](README.md#not-converted)) | pick up the book on the right and place it under the cabinet shelf |

## Assets

33 converted LIBERO objects under [`assets/`](assets/), one folder each. Provenance and
licences are in [`LICENSE-ASSETS.md`](LICENSE-ASSETS.md) and in each asset's `README.md`. For the
11 TurboSquid assets the repository holds only GUIDE's own definition, not the meshes (see
[`goal/models/README.md`](goal/models/README.md)).

| Asset | Notes |
|---|---|
| `akita_black_bowl` | [README](assets/akita_black_bowl/README.md) |
| `alphabet_soup` | [README](assets/alphabet_soup/README.md) |
| `basket` | [README](assets/basket/README.md) |
| `bbq_sauce` | [README](assets/bbq_sauce/README.md) |
| `black_book` | [README](assets/black_book/README.md); TurboSquid, mesh not distributed |
| `butter` | [README](assets/butter/README.md) |
| `chefmate_8_frypan` | [README](assets/chefmate_8_frypan/README.md) |
| `chocolate_pudding` | [README](assets/chocolate_pudding/README.md) |
| `cookies` | [README](assets/cookies/README.md) |
| `cream_cheese` | [README](assets/cream_cheese/README.md) |
| `desk_caddy` | [README](assets/desk_caddy/README.md); TurboSquid, mesh not distributed |
| `flat_stove` | [README](assets/flat_stove/README.md) |
| `glazed_rim_porcelain_ramekin` | [README](assets/glazed_rim_porcelain_ramekin/README.md) |
| `ketchup` | [README](assets/ketchup/README.md) |
| `microwave` | [README](assets/microwave/README.md) |
| `milk` | [README](assets/milk/README.md) |
| `moka_pot` | [README](assets/moka_pot/README.md); TurboSquid, mesh not distributed |
| `new_salad_dressing` | [README](assets/new_salad_dressing/README.md) |
| `orange_juice` | [README](assets/orange_juice/README.md) |
| `plate` | [README](assets/plate/README.md) |
| `porcelain_mug` | [README](assets/porcelain_mug/README.md); TurboSquid, mesh not distributed |
| `red_coffee_mug` | [README](assets/red_coffee_mug/README.md); TurboSquid, mesh not distributed |
| `salad_dressing` | [README](assets/salad_dressing/README.md) |
| `tomato_sauce` | [README](assets/tomato_sauce/README.md) |
| `white_bowl` | [README](assets/white_bowl/README.md) |
| `white_cabinet` | [README](assets/white_cabinet/README.md) |
| `white_yellow_mug` | [README](assets/white_yellow_mug/README.md); TurboSquid, mesh not distributed |
| `wine_bottle` | [README](assets/wine_bottle/README.md); TurboSquid, mesh not distributed |
| `wine_rack` | [README](assets/wine_rack/README.md); TurboSquid, mesh not distributed |
| `wooden_cabinet` | [README](assets/wooden_cabinet/README.md) |
| `wooden_tray` | [README](assets/wooden_tray/README.md); TurboSquid, mesh not distributed |
| `wooden_two_layer_shelf` | [README](assets/wooden_two_layer_shelf/README.md); TurboSquid, mesh not distributed |
| `yellow_book` | [README](assets/yellow_book/README.md); TurboSquid, mesh not distributed |

# TODO

Deferred work, newest first. Feature-specific lists live next to their design notes
(e.g. [docs/design/zoned-randomization-todo.md](docs/design/zoned-randomization-todo.md)).

## Open defects

Each component README lists its defects under *Known gaps*; the cross-component ones are in the
root [README.md](README.md#known-gaps).

## Test `scripts/install.sh`

The Docker build runs the README's install blocks verbatim (`docker/readme_steps.sh`), so they are
tested; [`scripts/install.sh`](scripts/install.sh) repeats them and is not. Run it in the image
build (`-y`), or generate its steps from the same README blocks.

## Inference in each robot's own base frame

The recorder writes each cartesian robot's pose in its own base frame (`dataset.cartesian_robots`,
README "Coordinates"). Inference must read it the same way: block_bin_eval's `BASE_OFFSET` still
assumes the scene frame of the datasets recorded before the base-frame change.

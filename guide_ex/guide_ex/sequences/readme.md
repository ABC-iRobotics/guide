# sequences

> **Scope** - *For task authors.* The SEQUENCE layer: a trajectory or an evasion within a
> subtask, made of steps and utilities. Up: [GUIDE-EX README](../../README.md). Across:
> [steps](../steps/readme.md), [subtasks](../subtasks/readme.md), [catalogue](../CATALOGUE.md).

The library's sequences are YAML recipes in this folder (`<Name>.yaml`). There is no Python
sequence leaf; one would go here, registered with `@node` (`recipe.registry.LEAF_PACKAGES`
already scans this folder). A task adds its own sequences under its `config/recipes/`, for
example block_bin's `ClearanceTargetPose`.

The list, with inputs, description and users, is in the generated [catalogue](../CATALOGUE.md):
rows with Level `SEQUENCE`. Static-arg defaults and child lists are in the recipe YAML files.

A recovery sequence takes its `resume_target` and `max_retries` from the `recover:` item that
refs it, for example `RetryViaHome`:

```yaml
recover:
  - {fail: any, node: {ref: RetryViaHome, alias: RestViaHome, resume_target: MoveToRest, max_retries: 1}}
```

## Known gaps

- `RetreatViaRest` hard-codes `resume_target: CheckClash`, a child name that only `Pick` has; a
  caller without that child is refused at load.
- Heights in `CarryToSupport` and `Release` are cube-sized constants (a 0.0515 m cube); a task
  with another object overrides the `TransformPose` children.

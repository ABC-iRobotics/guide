# subtasks

The SUBTASK layer of GUIDE-EX: a meaningful part of a task, such as picking an object up or
placing it, made of sequences and steps. The library's subtasks are YAML recipes in
this folder (`GoToRest`, `Pick`, `Place`, `PlaceOn`, `RegraspTurned`;
see `../CATALOGUE.md`); a task adds its own in its `config/recipes/` (e.g. cube_stack's
`StackPick`, named `Pick` in its tree).

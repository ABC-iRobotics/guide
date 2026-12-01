"""Events a running tree reports to whoever records it: intentional misses, failures caught by a
fallback, recoveries that resumed. The recorder stamps each on the next frame (SetPrompt's `event`),
so a dataset says where a failure began and where its recovery ended.

`sink` is set by the runner (solve.py) around a tree's execution; None drops events. `path` is the
composite chain being executed, outermost first; a ParallelExecuter branch inherits its parent's
(contextvars are copied into the branch threads)."""
import contextvars

sink = None  # callable(event: str) or None
path = contextvars.ContextVar("guide_ex_node_path", default=())


def emit(event: str) -> None:
    if sink is not None:
        sink(event)


def where(*names: str) -> str:
    """The running composite chain plus `names`, as node:node:node."""
    return ":".join((*path.get(), *names))

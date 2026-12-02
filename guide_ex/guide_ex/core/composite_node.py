from dataclasses import dataclass
from typing import Dict, List, Optional

from guide_ex.core import events
from guide_ex.core.base_node import BaseNode
from guide_ex.core.states import DemoStatus, ExecutionMode, ExecutionResult, Layer


def ranked(node: BaseNode) -> List[BaseNode]:
    """The nodes `node` puts at its parent's level: itself, or for a UTILITY node the nodes it runs
    (a ParallelExecuter's branches, which rank as its parent's children). Other utilities: none."""
    if node.level != Layer.UTILITY:
        return [node]
    return [n for branch in getattr(node, "branches", ()) for n in ranked(branch)]


def is_subtask(node: BaseNode) -> bool:
    return any(n.level == Layer.SUBTASK for n in ranked(node))


class HandBack(BaseException):
    """Raised through the tree once the expert has solved the subtask it took over (solve.takeover).
    BaseException: no `except Exception` on the way up turns it into a failure."""


class HandBackAfter:
    """solve.takeover's run: the expert enters the tree at the subtask the policy was told (`target`, its
    prompt), taking the SUBTASK children before it as done (skipped), and hands back once that subtask is
    accepted -- after a recovery from its recover list when the state is off its start (a dropped cube is
    picked again). A SUBTASK is the target when it reads the prompt from its parent's context. No sibling
    the target (the scene is elsewhere): the first subtask accepted."""

    def __init__(self, target: str):
        self.target = target
        self.node = None  # the target, once entered

    def is_target(self, node: BaseNode, context: dict) -> bool:
        return bool(self.target) and any(context.get(k) == self.target
                                         for k in getattr(node, "dynamic_map", {}).values())

    def skips(self, children: list, index: int, context: dict) -> bool:
        """Whether children[index], a subtask, comes before the target: done by the policy."""
        if self.node is not None or self.is_target(children[index], context):
            self.node = self.node or children[index]
            return False
        return any(is_subtask(c) and self.is_target(c, context) for c in children[index + 1:])

    def accepted(self, node: BaseNode) -> None:
        if self.node is None or node is self.node:
            raise HandBack(node.name)


hand_back: Optional[HandBackAfter] = None  # set by solve.takeover around the expert's run


@dataclass
class Recover:
    """One item of a child's `recover:` list: run `node` (a RecoveryNode, which measures what it needs
    itself) when the child fails (`fail`: "any", or a substring of its error_message) or ends PERFECT
    with the boolean `post` (over the parent's context) false; then resume at node.resume_target."""
    node: "RecoveryNode"
    fail: Optional[str] = None
    post: Optional[str] = None

    @property
    def trigger(self) -> str:
        return "fail" if self.fail is not None else "post"

    def matches(self, result: ExecutionResult, context: dict) -> bool:
        if result.status == DemoStatus.FAILURE:
            return self.fail is not None and (self.fail == "any" or self.fail in result.error_message)
        return self.post is not None and not eval(self.post, {"__builtins__": {}}, context)


class CompositeNode(BaseNode):
    claims_robots = False  # its leaves claim

    def __init__(
        self,
        name: str,
        level: Layer,
        children: Optional[List[BaseNode]] = None,
        recover: Dict[str, List[Recover]] = None,
        overrides: Dict[str, BaseNode] = None,
        mode: str = "normal",
        condition_expr: Optional[str] = None,
        true_branch: Optional[BaseNode] = None,
        false_branch: Optional[BaseNode] = None,
        max_loops: int = 10,
        **kwargs,
    ):

        super().__init__(name, **kwargs)
        self.level = level
        self.children: List[BaseNode] = children or []
        # child name -> its recover list, in priority order
        self.recover: Dict[str, List[Recover]] = recover or {}

        self.mode = ExecutionMode(mode)
        self.condition_expr = condition_expr
        self.true_branch = true_branch
        self.false_branch = false_branch
        self.max_loops = max_loops

        # VALIDATION: Children must be strictly lower
        for child in (n for c in self.children for n in ranked(c)):
            if child.level >= self.level:
                raise ValueError(
                    f"[Architecture Violation] '{self.name}' ({self.level.name}) "
                    f"cannot contain child '{child.name}' ({child.level.name})."
                )

        # VALIDATION: Recovery Node can be up to the SAME level as the parent
        for recovery_node in (r.node for items in self.recover.values() for r in items):
            if recovery_node.level > self.level:
                raise ValueError(
                    f"[Architecture Violation] Recovery '{recovery_node.name}' ({recovery_node.level.name}) "
                    f"cannot be higher than its container '{self.name}' ({self.level.name})."
                )

        # VALIDATION: Branches can be up to the SAME level as the parent
        for branch, branch_name in [
            (self.true_branch, "true_branch"),
            (self.false_branch, "false_branch"),
        ]:
            if branch and branch.level > self.level:
                raise ValueError(
                    f"[Architecture Violation] Branch '{branch_name}' ({branch.level.name}) "
                    f"cannot be higher than its container '{self.name}' ({self.level.name})."
                )

        # VALIDATION: Override Nodes must be strictly lower or same level
        if overrides is not None:
            for node in overrides.values():
                if node.level > self.level:
                    raise ValueError(
                        f"[Architecture Violation] Override '{node.name}' ({node.level.name}) "
                        f"cannot be higher than its container '{self.name}' ({self.level.name})."
                    )

        self._apply_override(overrides)

    def _get_child_index(self, name: str) -> int:
        for i, child in enumerate(self.children):
            if child.name == name:
                return i
        return -1

    def _extract_scoped(
        self, target_name: str, overrides: Dict[str, BaseNode]
    ) -> Dict[str, BaseNode]:
        """Return the overrides addressed to `target_name`'s subtree, with the `target_name.` prefix stripped."""
        prefix = f"{target_name}."
        return {k.removeprefix(prefix): v for k, v in overrides.items() if k.startswith(prefix)}

    def _apply_override(self, overrides: Dict[str, BaseNode]):
        """Recursively replace children, recovery nodes and branches named in `overrides` (dot-notation paths)."""
        if not overrides:
            return

        # 1. Children
        for i, child in enumerate(self.children):
            if overrides.get(child.name):
                self.children[i] = overrides[child.name]
            self.children[i]._apply_override(self._extract_scoped(self.children[i].name, overrides))

        # 2. Recovery nodes
        for item in (r for items in self.recover.values() for r in items):
            if overrides.get(item.node.name):
                item.node = overrides[item.node.name]
            item.node._apply_override(self._extract_scoped(item.node.name, overrides))

        # 3. Branches
        for branch_attr in ["true_branch", "false_branch"]:
            branch = getattr(self, branch_attr)
            if branch:
                if overrides.get(branch.name):
                    setattr(self, branch_attr, overrides[branch.name])
                # Re-read the attribute: it may have just been replaced
                getattr(self, branch_attr)._apply_override(
                    self._extract_scoped(getattr(self, branch_attr).name, overrides)
                )

    def _evaluate_condition(self, context: dict, iteration: int) -> bool:
        """Safely evaluates the condition expression using the provided context."""
        if not self.condition_expr:
            return False
        eval_context = {**context, "_iteration": iteration}
        try:
            return bool(eval(self.condition_expr, {"__builtins__": {}}, eval_context))
        except Exception as e:
            self.logger.error(
                f"[{self.name}] Failed to evaluate condition '{self.condition_expr}': {e}"
            )
            raise

    def execute(self, context: dict) -> ExecutionResult:
        token = events.path.set((*events.path.get(), self.name))
        try:
            return super().execute(context)
        finally:
            events.path.reset(token)

    def run(self, **kwargs) -> ExecutionResult:
        self.logger.info(f"\n[STARTING] {self.level.name}: {self.name} (Mode: {self.mode.value})")

        local_context = {**kwargs}
        retry_counts = {}  # per recover item, over the whole run (loop iterations included)

        current_iteration = 0
        loop_limit = self.max_loops if self.mode == ExecutionMode.LOOP else 1

        while current_iteration < loop_limit:

            # --- 1. CHILDREN EXECUTION (Safely skips if empty) ---
            if self.children:
                self.logger.debug(
                    f"[{self.name}] Executing children sequence (Iteration {current_iteration})"
                )

            current_index = 0
            sequence_failed = False
            failure = ""

            while current_index < len(self.children):
                child = self.children[current_index]
                if hand_back is not None and is_subtask(child) and hand_back.skips(self.children, current_index,
                                                                                  local_context):
                    self.logger.info(f"  [HANDOVER] '{child.name}' skipped: the policy did it")
                    current_index += 1
                    continue

                result = child.execute(local_context)
                local_context.update(result.outputs)

                # Recovery: the first item of the child's recover list that matches its result
                try:
                    item = next((r for r in self.recover.get(child.name, ()) if r.matches(result, local_context)), None)
                except Exception as e:
                    self.logger.error(f"  [FATAL] '{child.name}' post condition failed to evaluate: {e}")
                    return ExecutionResult(DemoStatus.FAILURE, error_message=str(e), outputs=local_context)
                if item is not None:
                    recovery = item.node
                    if retry_counts.get(id(item), 0) >= recovery.max_retries:
                        self.logger.error(
                            f"  [FATAL] '{child.name}' failed. Max retries exceeded."
                        )
                        return ExecutionResult(DemoStatus.FAILURE, error_message=result.error_message,
                                               outputs=local_context)

                    retry_counts[id(item)] = retry_counts.get(id(item), 0) + 1
                    events.emit(f"{item.trigger}:{events.where(child.name)}")
                    why = "failed" if item.trigger == "fail" else f"post {item.post!r} false"
                    self.logger.warning(f"  [WARN] '{child.name}' {why}. Executing Recovery: {recovery.name}...")

                    recovery_res = recovery.execute(local_context)
                    if recovery_res.status == DemoStatus.FAILURE:
                        return ExecutionResult(DemoStatus.FAILURE, error_message=recovery_res.error_message,
                                               outputs=local_context)

                    local_context.update(recovery_res.outputs)
                    events.emit(f"recover:{events.where(child.name)}")

                    resume_idx = self._get_child_index(recovery.resume_target)
                    if resume_idx != -1:
                        current_index = resume_idx
                        continue
                    else:
                        self.logger.error(
                            f"  [FATAL] Recovery target '{recovery.resume_target}' not found."
                        )
                        return ExecutionResult(DemoStatus.FAILURE, outputs=local_context)
                if result.status == DemoStatus.FAILURE:
                    self.logger.error(
                        f"  [FATAL] '{child.name}' failed with no fallback. Sequence aborted."
                    )
                    failure = result.error_message
                    sequence_failed = True
                    break

                if hand_back is not None and is_subtask(child):
                    hand_back.accepted(child)
                current_index += 1

            # Abort composite execution if a child failed without recovery
            if sequence_failed:
                return ExecutionResult(DemoStatus.FAILURE, error_message=failure, outputs=local_context)

            # --- 2. BLOCK-LEVEL EVALUATION (Mode Specific) ---

            if self.mode == ExecutionMode.NORMAL:
                return ExecutionResult(DemoStatus.PERFECT, outputs=local_context)

            elif self.mode == ExecutionMode.CONDITION:
                if not self.condition_expr:
                    self.logger.error(
                        f"[{self.name}] Mode is CONDITION but no condition_expr provided."
                    )
                    return ExecutionResult(DemoStatus.FAILURE, outputs=local_context)

                try:
                    is_true = self._evaluate_condition(local_context, current_iteration)
                    self.logger.info(
                        f"[{self.name}] Condition '{self.condition_expr}' evaluated to {is_true}"
                    )
                except Exception:
                    return ExecutionResult(DemoStatus.FAILURE, outputs=local_context)

                # Execute the corresponding branch if provided
                branch_node = self.true_branch if is_true else self.false_branch
                if branch_node:
                    self.logger.info(f"[{self.name}] Executing branch node: {branch_node.name}")
                    branch_res = branch_node.execute(local_context)
                    local_context.update(branch_res.outputs)

                    if branch_res.status != DemoStatus.PERFECT:
                        return ExecutionResult(DemoStatus.FAILURE, error_message=branch_res.error_message,
                                               outputs=local_context)

                return ExecutionResult(DemoStatus.PERFECT, outputs=local_context)

            elif self.mode == ExecutionMode.LOOP:
                if self.condition_expr:
                    try:
                        exit_condition = self._evaluate_condition(local_context, current_iteration)
                    except Exception:
                        return ExecutionResult(DemoStatus.FAILURE, outputs=local_context)

                    if exit_condition:
                        self.logger.info(f"[{self.name}] Loop exit condition met.")
                        return ExecutionResult(DemoStatus.PERFECT, outputs=local_context)

                if current_iteration + 1 >= self.max_loops:
                    self.logger.error(
                        f"[{self.name}] Max loops ({self.max_loops}) reached. Aborting loop."
                    )
                    return ExecutionResult(DemoStatus.FAILURE, outputs=local_context)

                self.logger.debug(f"[{self.name}] Condition false. Continuing loop...")

            current_iteration += 1

        return ExecutionResult(DemoStatus.PERFECT, outputs=local_context)


class RecoveryNode(CompositeNode):
    def __init__(
        self,
        name: str,
        level: Layer,
        children: List[BaseNode],
        resume_target: str,
        max_retries: int = 3,
        recover: Dict[str, List[Recover]] = None,
        **kwargs,
    ):
        super().__init__(name, level, children, recover, **kwargs)
        self.resume_target = resume_target
        self.max_retries = max_retries

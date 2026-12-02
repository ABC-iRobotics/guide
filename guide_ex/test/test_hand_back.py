"""solve.takeover's hand-back: the expert enters at the subtask whose prompt the policy was told, takes the
subtasks before it as done, returns to its start through the recover list when needed, and hands back once
it is accepted."""

import pytest

from guide_ex.core import composite_node
from guide_ex.core.base_node import BaseNode
from guide_ex.core.composite_node import CompositeNode, HandBack, HandBackAfter, Recover, RecoveryNode
from guide_ex.core.states import DemoStatus, ExecutionResult, Layer

PROMPTS = {"pick": "Pick it up.", "place": "Place it."}


class Step(BaseNode):
    """Logs its alias; fails while `fails` is above 0."""
    level = Layer.STEP

    def __init__(self, alias, log, fails=0):
        super().__init__("Step", alias)
        self.log, self.fails = log, fails

    def run(self, **_) -> ExecutionResult:
        self.log.append(self.name)
        if self.fails:
            self.fails -= 1
            return ExecutionResult(DemoStatus.FAILURE, error_message="dropped")
        return ExecutionResult(DemoStatus.PERFECT)


def task(log, place_fails=0):
    pick = CompositeNode("Pick", Layer.SUBTASK, [Step("Grasp", log)], dynamic_map={"pick": "pick"})
    place = CompositeNode("Place", Layer.SUBTASK, [Step("Release", log, place_fails)], dynamic_map={"place": "place"})
    home = CompositeNode("Home", Layer.SUBTASK, [Step("GoHome", log)])
    repick = RecoveryNode("Repick", Layer.SUBTASK, [Step("SetDown", log)], resume_target="Pick")
    return CompositeNode("PutOn", Layer.TASK, [pick, place, home], {"Place": [Recover(repick, fail="any")]},
                         dynamic_map={"pick": "pick", "place": "place"})


def run(target, place_fails=0):
    log = []
    composite_node.hand_back = HandBackAfter(target)
    try:
        with pytest.raises(HandBack) as handed:
            task(log, place_fails).execute(dict(PROMPTS))
    finally:
        composite_node.hand_back = None
    return str(handed.value), log


def test_the_subtasks_before_the_target_are_skipped_and_it_hands_back_after_the_target():
    assert run("Place it.") == ("Place", ["Release"])


def test_a_target_off_its_start_returns_there_through_its_recovery():
    assert run("Place it.", place_fails=1) == ("Place", ["Release", "SetDown", "Grasp", "Release"])


def test_no_subtask_reads_the_prompt_hands_back_after_the_first_one():
    assert run("Return home.") == ("Pick", ["Grasp"])


def test_without_a_hand_back_the_tree_runs_through():
    log = []
    assert task(log).execute(dict(PROMPTS)).status == DemoStatus.PERFECT and log == ["Grasp", "Release", "GoHome"]

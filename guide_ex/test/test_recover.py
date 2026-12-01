"""A child's `recover:` list: fail (any | substring of the error, through composites), post (a false
expression after a PERFECT result), first match wins, retries per item, and its loader checks."""

import pytest

from guide_ex.core import events
from guide_ex.core.base_node import BaseNode
from guide_ex.core.composite_node import CompositeNode, Recover, RecoveryNode
from guide_ex.core.states import DemoStatus, ExecutionResult, Layer
from guide_ex.recipe import RecipeError, load


class Scripted(BaseNode):
    """Returns the next of `script`: an error string fails with it, a dict succeeds with it as outputs."""
    level = Layer.STEP

    def __init__(self, alias, script):
        super().__init__("Scripted", alias)
        self.script = list(script)

    def run(self, **_) -> ExecutionResult:
        step = self.script.pop(0)
        if isinstance(step, str):
            return ExecutionResult(DemoStatus.FAILURE, error_message=step)
        return ExecutionResult(DemoStatus.PERFECT, outputs=step)


def fix(name, resume="Grasp", retries=3):
    return RecoveryNode(name, Layer.SEQUENCE, [Scripted(f"{name}Step", [{}] * 5)], resume_target=resume,
                        max_retries=retries)


def run(script, recover):
    # Grasp inside a SEQUENCE: its error reaches the recover list through a composite
    grasp = CompositeNode("Grasp", Layer.SEQUENCE, [Scripted("Close", script)])
    tree = CompositeNode("Pick", Layer.SUBTASK, [grasp], {"Grasp": recover})
    got = []
    events.sink = got.append
    try:
        return tree.execute({}), got
    finally:
        events.sink = None


def test_the_first_matching_item_recovers_and_a_substring_matches_through_a_composite():
    items = [Recover(fix("Unreachable"), fail="no IK"), Recover(fix("Regrasp"), fail="slipped"),
             Recover(fix("Anything"), fail="any")]
    result, got = run(["gripper slipped", {"holding": True}], items)
    assert result.status == DemoStatus.PERFECT
    assert got == ["fail:Pick:Grasp", "recover:Pick:Grasp"]
    assert [i.node.children[0].script.__len__() for i in items] == [5, 4, 5]  # only Regrasp ran


def test_a_false_post_condition_recovers_after_a_perfect_result():
    items = [Recover(fix("Regrasp"), post="holding")]
    result, got = run([{"holding": False}, {"holding": True}], items)
    assert result.status == DemoStatus.PERFECT and got == ["post:Pick:Grasp", "recover:Pick:Grasp"]


def test_retries_count_per_item_and_an_unmatched_failure_carries_its_error_up():
    items = [Recover(fix("Regrasp", retries=1), fail="slipped")]
    result, _ = run(["slipped", "slipped"], items)
    assert result.status == DemoStatus.FAILURE and result.error_message == "slipped"  # retries spent
    result, _ = run(["no IK"], items)
    assert result.status == DemoStatus.FAILURE and result.error_message == "no IK"  # nothing matched


def test_the_loader_reads_recover_lists_and_refuses_bad_items():
    fixer = {"node_type": "RecoveryNode", "name": "Again", "level": "STEP", "resume_target": "A",
             "children": [{"ref": "WaitForSeconds", "alias": "Breathe", "static_args": {"seconds": 0.1}}]}
    a = {"ref": "WaitForSeconds", "alias": "A", "static_args": {"seconds": 0.1}}
    seq = {"node_type": "CompositeNode", "name": "Seq", "level": "SEQUENCE"}
    items = [{"post": "ok", "node": fixer}, {"fail": "any", "node": fixer}]
    tree = load({**seq, "children": [{**a, "recover": items}]})
    assert [(r.trigger, r.post or r.fail, r.node.name) for r in tree.recover["A"]] == \
        [("post", "ok", "Again"), ("fail", "any", "Again")]
    for item, message in [({"guard": "ok", "node": fixer}, "not implemented yet"),
                          ({"fail": "any", "post": "ok", "node": fixer}, "exactly one of"),
                          ({"fail": "any"}, "a recover item is"),
                          ({"post": "ok ==", "node": fixer}, "post 'ok =='")]:
        with pytest.raises(RecipeError, match=message):
            load({**seq, "children": [{**a, "recover": [item]}]})
    with pytest.raises(RecipeError, match="`recover` goes on an item of a composite's `children`"):
        load({**a, "recover": [{"fail": "any", "node": fixer}]})

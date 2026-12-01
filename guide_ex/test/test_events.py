"""A running tree reports its misses, caught failures and recoveries with the node path they happened at."""
from guide_core.types.geometry import Point, Pose
from guide_ex.core import events
from guide_ex.core.base_node import BaseNode
from guide_ex.core.composite_node import CompositeNode, Recover, RecoveryNode
from guide_ex.core.states import DemoStatus, ExecutionResult, Layer
from guide_ex.utility.pose import MissPose


class FailsOnce(BaseNode):
    level = Layer.STEP

    def __init__(self, alias=None):
        super().__init__("FailsOnce", alias)
        self.calls = 0

    def run(self, **_) -> ExecutionResult:
        self.calls += 1
        return ExecutionResult(DemoStatus.FAILURE if self.calls == 1 else DemoStatus.PERFECT)


class Noop(BaseNode):
    level = Layer.STEP

    def __init__(self):
        super().__init__("Noop")

    def run(self, **_) -> ExecutionResult:
        return ExecutionResult(DemoStatus.PERFECT)


def test_a_tree_reports_miss_failure_and_recovery_at_their_node_paths():
    miss = MissPose(alias="MissGrasp", static_args={
        "pose": Pose(position=Point([0.4, 0.0, 0.02])), "key": "red",
        "miss": {"at": {"red": {"axes": "xy", "r": [0.01, 0.02]}}}})
    regrasp = RecoveryNode("Regrasp", Layer.SEQUENCE, [Noop()], resume_target="Grasp")
    pick = CompositeNode("Pick", Layer.SUBTASK, [miss, FailsOnce(alias="Grasp")],
                         {"Grasp": [Recover(regrasp, fail="any")]})
    tree = CompositeNode("Episode", Layer.TASK, [pick])

    got = []
    events.sink = got.append
    try:
        assert tree.execute({}).status == DemoStatus.PERFECT
    finally:
        events.sink = None
    assert got == ["miss:Episode:Pick:MissGrasp:red", "fail:Episode:Pick:Grasp", "recover:Episode:Pick:Grasp"]
    assert events.path.get() == ()

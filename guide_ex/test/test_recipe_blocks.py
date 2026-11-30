"""The library's shared blocks: callers fit them with parameters, not copies."""

from guide_ex.core.composite_node import RecoveryNode
from guide_ex.recipe import load

VALUES = {"robot": {"gripper_joint": "fr3_finger_joint1",
                    "home": {f"fr3_joint{i}.pos": 0.0 for i in range(1, 8)}}}


def test_retry_via_home_caller_sets_target():
    carry = load({"ref": "CarryToSupport"}, values=VALUES)

    retry = carry.fallbacks["MoveOverSupport"]
    assert isinstance(retry, RecoveryNode)
    assert (retry.node_type, retry.resume_target, retry.max_retries) == ("RetryViaHome", "MoveOverSupport", 2)
    assert [type(c).__name__ for c in retry.children] == ["MoveToJointConfiguration"]

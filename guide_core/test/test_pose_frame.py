import numpy as np
import pytest

from guide_core.ros.guide_ros import pose_frame


class _Scene:
    _config = {"robots": {
        "psm1": {"path": "/psm1", "base_name": "psm_base_link"},
        "psm2": {"path": "/psm2", "base_name": "psm_base_link"},
        "fr3": {"path": "/fr3", "base_name": "fr3_link0"},
    }}


SCENES = [_Scene()]


def test_qualified_picks_robot():
    assert pose_frame(SCENES, "/Scene_0/x", "psm2/psm_base_link") == "/Scene_0/psm2/psm_base_link"


def test_bare_ambiguous_hints():
    with pytest.raises(ValueError, match="psm1/psm_base_link"):
        pose_frame(SCENES, "/Scene_0/x", "psm_base_link")


def test_unique_bare_resolves():
    assert pose_frame(SCENES, "/Scene_0/x", "fr3_link0") == "/Scene_0/fr3/fr3_link0"


def test_an_all_zero_clean_point_is_unset():
    from types import SimpleNamespace as NS

    from guide_core.ros.guide_ros import target_from_msg

    def msg(c):
        v = NS(x=0.0, y=0.0, z=0.0)
        return NS(mode=0, pose=NS(position=v, orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0)),
                  twist=NS(linear=v, angular=v), joints=[], gripper_width=0.0, clean=NS(x=c[0], y=c[1], z=c[2]))

    assert np.isnan(target_from_msg(msg((0.0, 0.0, 0.0))).clean).all()
    assert target_from_msg(msg((0.0, 0.0, 0.1))).clean.tolist() == [0.0, 0.0, 0.1]

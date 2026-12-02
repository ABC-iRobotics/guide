"""indicators: a top-level init.yaml list of {prim, joint, above}; a bad one fails the registration."""

import pytest

from guide_core.scene.scene_recorder import indicators

ENTRY = {"prim": "/objects/stove/burner", "joint": "/objects/stove/button", "above": 0.5}


def test_a_missing_section_is_empty():
    assert indicators({}) == [] and indicators({"indicators": None}) == []


def test_the_list_is_read():
    assert indicators({"indicators": [{**ENTRY, "above": 1}]}) == [{**ENTRY, "above": 1.0}]


@pytest.mark.parametrize("bad", [
    {"prim": "burner"}, {"joint": ""}, {"joint": None}, {"above": "0.5"}, {"above": True}, {"below": 0.5},
])
def test_a_bad_entry_raises(bad):
    with pytest.raises(ValueError, match="indicators"):
        indicators({"indicators": [{**ENTRY, **bad}]})


@pytest.mark.parametrize("bad", [{"prim": "/a"}, [{"prim": "/a", "joint": "/b"}], [ENTRY, "x"]])
def test_a_bad_section_raises(bad):
    with pytest.raises(ValueError, match="indicators"):
        indicators({"indicators": bad})

"""python -m guide_core.tools.arrangement: a recorded episode's Replicator draws as an arrangement."""
import json

import yaml

from guide_core.tools import arrangement as tool


def dataset(tmp_path, *lines):
    meta = tmp_path / "ds" / "meta"
    meta.mkdir(parents=True)
    (meta / "guide_episodes.jsonl").write_text("".join(json.dumps(line) + "\n" for line in lines))
    return tmp_path / "ds"


def test_an_episodes_single_draws_become_the_arrangement(tmp_path):
    ds = dataset(
        tmp_path,
        {"episode_index": 3, "values": {"replicator/plate_position": [[0.0, 0.0, 0.0]]}},
        {"episode_index": 3, "values": {"color": "red", "replicator/plate_position": [[0.05, 0.2, 0.0033]],
                                         "replicator/cabinet_top_state": [-0.12]}},  # the last line wins
    )
    out = tmp_path / "arrangements.yaml"
    out.write_text("# header\ndemo_0: {p: [1, 2, 3]}")  # no trailing newline
    assert tool.main([str(ds), "3", str(out), "demo_3"]) == 0
    text = out.read_text()
    assert text.startswith("# header\ndemo_0: {p: [1, 2, 3]}\ndemo_3: {") and text.count("\n") == 3
    assert yaml.safe_load(text) == {"demo_0": {"p": [1, 2, 3]},
                                    "demo_3": {"plate_position": [0.05, 0.2, 0.0033], "cabinet_top_state": -0.12}}


def test_an_id_the_file_has_is_refused(tmp_path, capsys):
    ds = dataset(tmp_path, {"episode_index": 0, "values": {"replicator/p": [[0, 0, 0]]}})
    out = tmp_path / "arrangements.yaml"
    assert tool.main([str(ds), "0", str(out), "demo_0"]) == 0  # created
    before = out.read_text()
    assert tool.main([str(ds), "0", str(out), "demo_0"]) == 2
    assert "already has an arrangement 'demo_0'" in capsys.readouterr().err and out.read_text() == before


def test_a_distribution_drawn_for_several_prims_is_refused(tmp_path, capsys):
    ds = dataset(tmp_path, {"episode_index": 0, "values": {"replicator/blocks_position": [[0, 0, 0], [1, 1, 1]]}})
    assert tool.main([str(ds), "0", str(tmp_path / "x.yaml"), "demo_0"]) == 2
    assert "blocks_position (2 samples)" in capsys.readouterr().err
    assert not (tmp_path / "x.yaml").exists()


def test_a_missing_episode_or_sidecar_is_refused(tmp_path, capsys):
    ds = dataset(tmp_path, {"episode_index": 0, "values": {"replicator/p": [[0, 0, 0]]}})
    assert tool.main([str(ds), "7", str(tmp_path / "x.yaml"), "demo_7"]) == 2
    assert tool.main([str(tmp_path / "nowhere"), "0", str(tmp_path / "x.yaml"), "demo_0"]) == 2
    assert not (tmp_path / "x.yaml").exists()
    err = capsys.readouterr().err
    assert "no episode 7" in err and "guide_episodes.jsonl" in err

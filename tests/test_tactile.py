"""Tactile sensors: the background reader (simulated array) and OpenTacSensor against a fake
board (the real opentac manifest code lays the taxels out)."""

from __future__ import annotations

import json
import threading
import time
import types
from pathlib import Path

import numpy as np
import pytest

from franka_control_client.tactile import SimTactileSensor

DESIGN_ZIP = Path(__file__).resolve().parents[2] / "StudydriveDownload-phawdk-chrome-2.0.4.zip"


def test_sim_sensor_reads_tares_and_stops():
    s = SimTactileSensor("tactile_left", hz=200.0)
    with pytest.raises(ValueError):
        s.get_image()
    s.start(wait_first_frame_s=2.0)
    try:
        time.sleep(0.5)
        img = s.get_image()
        assert img.shape == (29, 6) and img.dtype == np.float32
        assert 120 < s.rate_hz < 260
        f1 = s.get_frame()
        time.sleep(0.05)
        assert s.get_frame()["seq"] > f1["seq"]
        base = s.tare(0.2)
        assert base.shape == (29, 6)
        assert np.allclose(s.get_image(subtract_baseline=True), s.get_image() - base, atol=4095)
    finally:
        t0 = time.perf_counter()
        s.stop()
        assert time.perf_counter() - t0 < 1.0 and not s.is_running


# ------------------------------------------------------------- OpenTac, fake board
try:
    import opentac
    import opentac.device  # noqa: F401
except ImportError:
    opentac = None


@pytest.fixture
def manifest():
    if opentac is None:
        pytest.skip("opentac not installed")
    if not DESIGN_ZIP.is_file():
        pytest.skip(f"{DESIGN_ZIP} missing")
    return opentac.load_manifest(str(DESIGN_ZIP))


def make_fake_board(manifest, fail_first: bool = False, stored: bool = True):
    from opentac.frame import Frame

    state = {"opens": 0, "closed": 0}

    class FakeBoard:
        def __init__(self, port=None, **kw):
            state["opens"] += 1
            self.stored = {"config_id": manifest.config_id, "active": manifest.n} if stored else None
            self.manifest = manifest if stored else None
            self._closed = threading.Event()
            self.rebooted = False

        def frames(self):
            n = manifest.n
            k = 0
            while not self._closed.is_set():
                if fail_first and state["opens"] == 1 and k == 3:
                    raise OSError("device unplugged")
                taxels = np.arange(n, dtype=float) + k
                taxels[0] = np.nan  # a taxel not read
                k += 1
                time.sleep(0.005)
                yield Frame(taxels=taxels, t=time.time())

        def setup(self, source):
            self.stored = {"config_id": manifest.config_id, "active": manifest.n}
            self.manifest = manifest

        def close(self):
            state["closed"] += 1
            self._closed.set()

    fake = types.SimpleNamespace(Sensor=FakeBoard, load_manifest=opentac.load_manifest)
    return fake, state


def test_opentac_sensor_layout_nan_and_stop(monkeypatch, manifest):
    from franka_control_client.tactile import opentac_sensor

    fake, state = make_fake_board(manifest)
    monkeypatch.setattr(opentac_sensor, "_opentac", lambda: fake)
    s = opentac_sensor.OpenTacSensor("tactile_left", "/dev/fake", manifest=DESIGN_ZIP)
    assert s.shape == (29, 6)
    s.start(wait_first_frame_s=2.0)
    try:
        f = s.get_frame()
        k = f["image"][~np.isnan(f["image"])]
        from opentac.frame import Frame

        n = manifest.n
        taxels = np.arange(n, dtype=float)
        expected = np.nan_to_num(Frame(taxels=taxels, t=0.0).image(manifest), nan=0.0)
        img = f["image"]
        offset = img[expected > 0][0] - expected[expected > 0][0]  # frames count up by k
        assert np.allclose(img[expected > 0], expected[expected > 0] + offset)
        assert not np.isnan(k).any() and img.min() == 0.0  # NaN taxel -> nan_value
    finally:
        s.stop()
    assert state["closed"] >= 1 and not s.is_running


def test_opentac_sensor_reconnects(monkeypatch, manifest):
    from franka_control_client.tactile import opentac_sensor

    fake, state = make_fake_board(manifest, fail_first=True)
    monkeypatch.setattr(opentac_sensor, "_opentac", lambda: fake)
    s = opentac_sensor.OpenTacSensor("tactile_right", "/dev/fake", manifest=DESIGN_ZIP, retry_s=0.05)
    s.start(wait_first_frame_s=2.0)
    try:
        deadline = time.time() + 3
        while state["opens"] < 2 and time.time() < deadline:
            time.sleep(0.02)
        assert state["opens"] >= 2
        seq = s.get_frame()["seq"]
        time.sleep(0.1)
        assert s.get_frame()["seq"] > seq  # reading again after the reconnect
    finally:
        s.stop()


def test_opentac_sensor_without_skin(monkeypatch, manifest):
    from franka_control_client.tactile import opentac_sensor

    fake, _ = make_fake_board(manifest, stored=False)
    monkeypatch.setattr(opentac_sensor, "_opentac", lambda: fake)
    with pytest.raises(RuntimeError, match="opentac setup"):
        opentac_sensor.OpenTacSensor("t", "/dev/fake")  # no manifest, no skin
    s = opentac_sensor.OpenTacSensor("t", "/dev/fake", manifest=DESIGN_ZIP, setup_if_missing=True)
    s.start(wait_first_frame_s=2.0)
    s.stop()


# ------------------------------------------------------- data collection GUI (simulation)
def test_sim_session_records_tactile_and_converts(tmp_path):
    pytest.importorskip("torch")
    pytest.importorskip("cv2")
    pytest.importorskip("lerobot")
    from franka_control_client.data_collection_gui.config import CollectionConfig
    from franka_control_client.data_collection_gui.irl_format import detect_layout, load_tensor, summarize_episode
    from franka_control_client.data_collection_gui.irl_to_lerobot import ConvertOptions, convert
    from franka_control_client.data_collection_gui.session import CollectionSession, State

    with pytest.raises(ValueError):
        CollectionConfig.from_dict({"tactile": [{"name": "bad name", "port": "/dev/x"}]})
    with pytest.raises(ValueError):
        CollectionConfig.from_dict({"tactile": [{"name": "tactile_left"}]})  # real robot: needs a port
    cfg = CollectionConfig.from_dict(dict(
        sim=True, mode="vr", data_dir=str(tmp_path), task="t", record_hz=50,
        cameras=[{"name": "cam", "hz": 10}], save_irl=True, save_lerobot=False,
        tactile=[{"name": "tactile_left"}, {"name": "tactile_right"}],
    ))
    s = CollectionSession(cfg)

    def wait(cond, timeout=20):
        t0 = time.time()
        while not cond():
            assert time.time() - t0 < timeout, s.state
            time.sleep(0.02)

    try:
        s.connect()
        wait(lambda: s.state == State.IDLE)
        st = s.status(0)["tactile"]
        assert set(st) == {"tactile_left", "tactile_right"} and st["tactile_left"]["shape"] == [29, 6]
        assert s.tactile_frame("tactile_left").shape == (29 * 16, 6 * 16, 3)
        s.start()
        time.sleep(1.5)
        s.finish(save=True, reason="test")
        wait(lambda: s.state == State.IDLE)
        ep = Path(s.episodes()["episodes"][0]["path"])
    finally:
        if s.state == State.IDLE:
            s.disconnect()
        s.shutdown()

    layout = detect_layout(ep)
    assert layout.tactile == ["tactile_left", "tactile_right"] and layout.leader == "MQ3"
    assert summarize_episode(ep)["tactile"] == ["tactile_left", "tactile_right"]
    n = len(load_tensor(ep / "timestamps.pt"))
    left = load_tensor(ep / "Tactile" / "tactile_left.pt")
    seq = load_tensor(ep / "Tactile" / "tactile_left_seq.pt")
    assert left.shape == (n, 29, 6) and seq.shape == (n,) and np.all(np.diff(seq) >= 0)
    meta = json.loads((ep / "metadata.json").read_text())
    assert meta["tactile"]["tactile_left"]["shape"] == [29, 6] and meta["tactile"]["tactile_left"]["new_frames"] > 20

    out = tmp_path / "lerobot"
    result = convert([ep], out, ConvertOptions(fps=10, image_size=(64, 48), use_videos=False))
    assert result["written"] and result["written"][0]["tactile"] == ["tactile_left", "tactile_right"]
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    ds = LeRobotDataset("local/lerobot", root=out)
    assert "observation.tactile_left" not in ds.meta.camera_keys
    item = ds[3]
    assert tuple(item["observation.tactile_left"].shape) == (29, 6)
    assert tuple(item["observation.tactile_right"].shape) == (29, 6)
    no_tac = convert([ep], tmp_path / "lr2", ConvertOptions(fps=10, image_size=(64, 48), use_videos=False, tactile=False))
    assert no_tac["written"][0]["tactile"] == []

    from franka_control_client.data_collection_gui.lerobot_viewer import DatasetView

    series = DatasetView(out).episode(0)["series"]
    assert series["observation.tactile_left"]["names"] == ["sum", "max", "mean"]

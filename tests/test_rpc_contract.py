from __future__ import annotations

import json
import subprocess
import tempfile
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SMART_FARM_DIR = REPO_ROOT / "smart_farm"
TESTS_DIR = REPO_ROOT / "tests"


@pytest.fixture(scope="module")
def firmware_cli() -> Path:
    build_dir = Path(tempfile.mkdtemp(prefix="smart_farm_test_"))
    binary = build_dir / "test_farm_logic"
    cmd = [
        "g++",
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-Werror",
        f"-I{SMART_FARM_DIR}",
        str(SMART_FARM_DIR / "farm_logic.cpp"),
        str(SMART_FARM_DIR / "rpc_protocol.cpp"),
        str(TESTS_DIR / "test_farm_logic.cpp"),
        "-o",
        str(binary),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"C++ build failed:\n{proc.stderr}"
    return binary


def test_cpp_suite_t01_to_t12(firmware_cli: Path) -> None:
    proc = subprocess.run([str(firmware_cli)], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, proc.stdout + proc.stderr


def test_emit_tick_matches_server_rpc_contract(firmware_cli: Path) -> None:
    proc = subprocess.run(
        [str(firmware_cli), "--emit-tick", "0", "1", "0", "1", "0"],
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    assert payload["function"] == "tick"
    kwargs = payload["kwargs"]
    assert isinstance(kwargs["temperature_c"], float)
    assert isinstance(kwargs["humidity_pct"], float)
    assert 0.0 <= kwargs["humidity_pct"] <= 100.0
    assert kwargs["components"] == {
        "alarme": False,
        "pompe": True,
        "led": False,
        "ventilateur": True,
        "porte": False,
    }


def test_emit_tick_omits_climate_on_dht_error(firmware_cli: Path) -> None:
    proc = subprocess.run(
        [str(firmware_cli), "--emit-tick-no-dht"],
        capture_output=True,
        text=True,
        check=True,
    )
    payload = json.loads(proc.stdout)
    kwargs = payload["kwargs"]
    assert "temperature_c" not in kwargs
    assert "humidity_pct" not in kwargs
    assert set(kwargs["components"].keys()) == {"alarme", "pompe", "led", "ventilateur", "porte"}


@pytest.mark.parametrize(
    ("raw_json", "expected_bits"),
    [
        (
            '{"status":"ok","function":"noop","kwargs":{}}',
            ("status_ok=1", "type=0", "has_forecast=0"),
        ),
        (
            '{"status":"ok","function":"noop","kwargs":{"temperature_night_c":12.3,"humidity_night_pct":78.5,"cycle_date":"2026-12-14"}}',
            ("status_ok=1", "type=0", "has_forecast=1", "t=12.30", "h=78.5", "date=2026-12-14"),
        ),
        (
            '{"status":"ok","function":"set_output","kwargs":{"name":"pompe","on":true}}',
            ("status_ok=1", "type=1", "name=pompe", "has_on=1", "on=1"),
        ),
        (
            '{"status":"ok","function":"set_output","kwargs":{"name":"ventilateur","on":false}}',
            ("status_ok=1", "type=1", "name=ventilateur", "has_on=1", "on=0"),
        ),
        (
            '{"status":"ok","function":"alert","kwargs":{"on":true,"reason":"renard","name":"alarme"}}',
            ("status_ok=1", "type=2", "name=alarme", "has_on=1", "on=1", "reason=renard"),
        ),
        (
            '{"status":"ok","function":"alert","kwargs":{"on":false}}',
            ("status_ok=1", "type=2", "name=alarme", "has_on=1", "on=0"),
        ),
        (
            '{"status":"error","function":"noop","kwargs":{"detail":"unknown component: servo"}}',
            ("status_ok=0", "type=0", "detail=unknown component: servo"),
        ),
    ],
)
def test_cpp_parses_server_responses(
    firmware_cli: Path, raw_json: str, expected_bits: tuple[str, ...]
) -> None:
    proc = subprocess.run(
        [str(firmware_cli), "--parse-response", raw_json],
        capture_output=True,
        text=True,
        check=True,
    )
    for bit in expected_bits:
        assert bit in proc.stdout

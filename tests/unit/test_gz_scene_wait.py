"""scripts/gz_scene_wait.py 단위시험(#758). Gazebo 없이 출력 해석과 기다림 판단만 본다."""
import importlib.util
import sys
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("gz_scene_wait_under_test", _ROOT / "scripts" / "gz_scene_wait.py")
mod = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = mod
_spec.loader.exec_module(mod)

# gz service --reptype gz.msgs.Scene 출력 모양(줄임). 최상위 model 블록은 들여쓰기가 없다
_SCENE_WITH_AMR = '''name: "scene"
ambient {
  r: 0.4
}
model {
  name: "ur5e_2f85"
  id: 9
  link {
    name: "base_link"
    visual {
      name: "amr1"
    }
  }
  model {
    name: "robotiq_2f85"
  }
}
model {
  name: "overview_cam"
  id: 40
}
model {
  name: "amr1"
  id: 77
}
'''
_SCENE_WITHOUT_AMR = _SCENE_WITH_AMR.split('model {\n  name: "amr1"')[0]


def test_top_level_models_lists_only_top_level_names():
    """최상위 모델 이름만 뽑고, 중첩 모델·링크·시각 요소 이름은 뺀다."""
    assert mod.top_level_models(_SCENE_WITH_AMR) == ["ur5e_2f85", "overview_cam", "amr1"]
    assert mod.top_level_models(_SCENE_WITHOUT_AMR) == ["ur5e_2f85", "overview_cam"]


@pytest.mark.parametrize("text", ["", None, "Service call timed out\n", 'visual {\n  name: "amr1"\n}\n'])
def test_top_level_models_empty_on_error_or_no_model(text):
    """빈 출력·오류 글·모델 블록이 없는 출력에서는 아무 이름도 내지 않는다."""
    assert mod.top_level_models(text) == []


class _Fake:
    """정해 둔 응답을 차례로 돌려주는 가짜 서비스와 가짜 시계."""

    def __init__(self, replies):
        self.replies = list(replies)
        self.now = 0.0
        self.asked = []
        self.slept = []

    def query(self, world):
        """한 번 물을 때마다 응답 하나를 꺼내고 시계를 0.2 s 민다."""
        self.asked.append(world)
        self.now += 0.2
        return self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]

    def clock(self):
        """가짜 벽시계."""
        return self.now

    def sleep(self, seconds):
        """자지 않고 시계만 민다."""
        self.slept.append(seconds)
        self.now += seconds


def _wait(fake, timeout_s=5.0):
    """가짜를 끼워 기다림을 돌린다."""
    return mod.wait_for_model("w758", "amr1", timeout_s, 1.0, query=fake.query, clock=fake.clock, sleep=fake.sleep)


def test_wait_returns_once_model_appears():
    """서비스가 처음에 없거나 모델이 아직 없으면 다시 묻고, 최상위 모델이 보이면 바로 끝낸다."""
    fake = _Fake([(1, ""), (0, _SCENE_WITHOUT_AMR), (0, _SCENE_WITH_AMR)])

    found, took, tries = _wait(fake)

    assert found and tries == 3
    assert fake.asked == ["w758"] * 3
    assert took == pytest.approx(2.6)


def test_wait_gives_up_at_wall_clock_limit():
    """끝내 안 보이면 상한을 넘기기 전에 멈추고 실패를 돌려준다."""
    fake = _Fake([(0, _SCENE_WITHOUT_AMR)])

    found, took, tries = _wait(fake, timeout_s=5.0)

    assert not found
    assert took == pytest.approx(5.0) and tries == 5


def test_nested_model_with_same_name_does_not_count():
    """팔 안에 같은 이름의 시각 요소·중첩 모델이 있어도 최상위 모델이 아니면 기다림을 끝내지 않는다."""
    nested = 'model {\n  name: "ur5e_2f85"\n  model {\n    name: "amr1"\n  }\n}\n'
    fake = _Fake([(0, nested)])

    found, _took, _tries = _wait(fake, timeout_s=3.0)

    assert not found


def test_scene_info_uses_read_only_scene_service(monkeypatch):
    """장면 정보 서비스(scene/info)만 부르고, 전체 상태를 퍼뜨리는 /state·gz model은 부르지 않는다."""
    seen = []

    def fake_run(cmd, **kwargs):
        """명령만 적고 빈 성공을 돌려준다."""
        seen.append((cmd, kwargs))
        return type("P", (), {"returncode": 0, "stdout": ""})()

    monkeypatch.setattr(mod.subprocess, "run", fake_run)
    mod.scene_info("w758")

    cmd, kwargs = seen[0]
    assert cmd[:4] == ["gz", "service", "-s", "/world/w758/scene/info"]
    assert "model" not in cmd and not any(c.endswith("/state") for c in cmd)
    assert kwargs["timeout"] > mod.QUERY_TIMEOUT_MS / 1000.0   # 응답 상한보다 길게 프로세스 상한을 둔다


def test_scene_info_timeout_is_failure(monkeypatch):
    """gz 프로세스가 멈춰 시간을 넘기면 예외 대신 실패 코드로 돌려준다."""
    def hang(cmd, **kwargs):
        """언제나 시간 초과."""
        raise mod.subprocess.TimeoutExpired(cmd, kwargs["timeout"])

    monkeypatch.setattr(mod.subprocess, "run", hang)

    assert mod.scene_info("w758") == (124, "")


@pytest.mark.parametrize("found, code", [(True, 0), (False, 1)])
def test_main_exit_codes(monkeypatch, capsys, found, code):
    """찾으면 0, 못 찾으면 1과 「오류:」 줄을 표준 오류에 남긴다."""
    monkeypatch.setattr(mod, "wait_for_model", lambda *a, **k: (found, 1.0, 2))

    assert mod.main(["--world", "w758", "--model", "amr1", "--timeout-s", "60"]) == code
    err = capsys.readouterr().err
    assert ("오류:" in err) == (not found)


@pytest.mark.parametrize("bad", [["--timeout-s", "0"], ["--interval-s", "-1"]])
def test_main_rejects_non_positive(bad):
    """상한·간격이 0 이하면 인자 오류(종료 코드 2)."""
    with pytest.raises(SystemExit) as e:
        mod.main(["--world", "w", "--model", "m", *bad])
    assert e.value.code == 2

import errno
from pathlib import Path

import pytest

from openpilot.common.hardware.comma import hardware


@pytest.mark.parametrize("initial_min,expected_min", [(2803200, 825600), (1209600, 1209600)])
def test_enable_cpu_with_boot_frequency_floor(monkeypatch, tmp_path, initial_min, expected_min):
  sysfs = Path("/sys/devices/system/cpu")
  for n, minimum, maximum in [(0, 300000, 1766400), (4, initial_min, 2803200)]:
    policy = tmp_path / "cpufreq" / f"policy{n}"
    policy.mkdir(parents=True)
    for key, value in (("cpuinfo_min_freq", 825600 if n == 4 else 300000),
                       ("scaling_min_freq", minimum), ("scaling_max_freq", maximum)):
      (policy / key).write_text(str(value))

  def resolve(path):
    return tmp_path / Path(path).relative_to(sysfs)

  def write(value, path):
    path = Path(path)
    if path.name not in ("scaling_min_freq", "scaling_max_freq"):
      return
    target = resolve(path) if path.is_relative_to(sysfs) else path
    if target.name == "scaling_max_freq" and int(value) < int(target.with_name("scaling_min_freq").read_text()):
      raise OSError(errno.EINVAL, "CPU maximum below policy minimum")
    target.write_text(value)

  monkeypatch.setattr(hardware, "Path", resolve)
  monkeypatch.setattr(hardware, "sudo_write", write)
  monkeypatch.setattr(hardware, "affine_irq", lambda *_: None)
  board = hardware.HardwareComma()
  board.amplifier = None

  board.set_power_save(False)
  assert (tmp_path / "cpufreq/policy4/scaling_min_freq").read_text() == str(expected_min)
  assert (tmp_path / "cpufreq/policy0/scaling_min_freq").read_text() == "300000"
  for n in (0, 4):
    assert (tmp_path / f"cpufreq/policy{n}/scaling_max_freq").read_text() == "1689600"

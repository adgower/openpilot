#!/usr/bin/env python3

import os
import signal
import unittest
from unittest.mock import Mock, patch

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.params import Params
import openpilot.system.manager.manager as manager
from openpilot.system.manager.process import PythonProcess
from openpilot.system.manager.process_config import managed_processes, procs
from openpilot.common.hardware import HARDWARE

os.environ['FAKEUPLOAD'] = "1"


def test_signal_when_process_exits_before_group_lookup():
  process = PythonProcess("test", "test", lambda *_: False)
  process.proc = Mock(pid=1234, exitcode=None)
  with patch("os.getpgid", side_effect=ProcessLookupError), patch("os.kill") as kill, patch("os.killpg") as killpg:
    process.signal(signal.SIGINT)
    kill.assert_not_called()
    killpg.assert_not_called()


class TestManager(OpenpilotTestCase):
  def setup_method(self):
    HARDWARE.set_power_save(False)

    # ensure clean CarParams
    params = Params()
    params.clear_all()

  def teardown_method(self):
    manager.manager_cleanup()

  def test_duplicate_procs(self):
    assert len(procs) == len(managed_processes), "Duplicate process names"

  def test_set_params_with_default_value(self):
    params = Params()
    params.clear_all()

    os.environ['PREPAREONLY'] = '1'
    manager.main()
    for k in params.all_keys():
      default_value = params.get_default_value(k)
      if default_value is not None:
        assert params.get(k) == default_value
    assert params.get("OpenpilotEnabledToggle")
    assert params.get("RouteCount") == 0


if __name__ == "__main__":
  unittest.main()

import json
from dataclasses import FrozenInstanceError
from unittest.mock import patch

import pytest
import requests

from opendbc.car.structs import CarParams
from openpilot.system.ford_fw_status import ENVELOPE_URL, collect_firmware_status, send_firmware_status


def response(did, part, *, addr=0x730, ecu="eps"):
  return {"ecu": ecu, "address": addr, "request": [b"\x3e\x00", b"\x22" + did.to_bytes(2, "big")], "fwVersion": part}


def current(*entries):
  cp = CarParams.new_message(brand="ford", carFingerprint="LINCOLN_NAVIGATOR_MK4", fingerprintSource="fw",
                             carVin="1ABCDE234FG567890", carFw=list(entries))
  return {"CarParams": cp.to_bytes(), "DongleId": "0000000000001000", "GitBranch": "test", "GitCommit": "abcdef1234567890", "Version": "vtest"}


def test_confirmed_envelope_is_the_preview_snapshot_without_serial_or_raw_response():
  strategy = response(0xF188, b"\x00ABCD-14D003-AA\x00")
  params = current(strategy, strategy, response(0xF10A, b"ABCD-14D004-BC"), response(0xF124, b"ABCD-14D005-CD"),
                   response(0xF188, b"ABCD-12A650-FF", addr=0x7e0, ecu="engine"), response(0xDE01, b"private-as-built"))
  report = collect_firmware_status(params)
  assert report.complete and report.can_send and not report.conflicts
  for value in ("ABCD-14D003-AA", "ABCD-14D004-BC", "ABCD-14D005-CD", "1ABCDE234FG5", "0000000000001000"):
    assert value in report.preview
  params.update(DongleId="changed")
  with pytest.raises(FrozenInstanceError):
    report.payload = "changed"
  with patch("requests.post") as post:
    post.return_value.status_code = 202
    ok, message = send_firmware_status(report)
    assert ok and "0000000000001000" in message
    post.assert_called_once()
    assert post.call_args.args == (ENVELOPE_URL,)
    args = post.call_args.kwargs
    assert args["allow_redirects"] is False and args["timeout"] == 10
    assert args["headers"]["Content-Type"] == "application/x-sentry-envelope"
    header, item, event = map(json.loads, args["data"].splitlines())
    assert header["event_id"] == event["event_id"]
    assert item["type"] == "event" and item["length"] == len(args["data"].splitlines()[2])
    assert event["extra"]["fw_status"] == report.payload
    body = json.loads(report.payload)
    assert body["schema"] == 1 and body["fingerprintSource"] == "fw" and not body["fuzzy"]
    assert body["pscm"] == {"strategy": "ABCD-14D003-AA", "dataFile": "ABCD-14D004-BC", "calibration": "ABCD-14D005-CD"}
    assert len(body["modules"]) == 4 and body["modules"][-1] == {
      "ecu": "engine", "address": "0x7e0", "subAddress": 0, "did": "F188", "partNumber": "ABCD-12A650-FF"}
    assert event["tags"]["dongle_id"] == "0000000000001000" and body["vinPrefix"] == "1ABCDE234FG5"
    assert all(value not in args["data"] for value in (b"1ABCDE234FG567890", b"private-as-built", b"changed"))


def test_partial_and_ambiguous_reports():
  strategy = response(0xF188, b"ABCD-14D003-AA")
  extra = response(0xF10A, b"ABCD-14D004-BC")
  with patch("requests.post") as post:
    old = collect_firmware_status(current(strategy))
    assert not old.can_send and not send_firmware_status(old)[0]
    incomplete = collect_firmware_status(current(strategy, extra))
    assert incomplete.can_send and not incomplete.complete and "F124): No answer" in incomplete.preview
    conflicting = collect_firmware_status(current(strategy, extra, response(0xF188, b"ABCD-14D003-BB")))
    assert not conflicting.can_send and conflicting.conflicts == ("F188",)
    assert not send_firmware_status(conflicting)[0]
    post.assert_not_called()


def test_current_car_params_only():
  with pytest.raises(ValueError, match="current vehicle data"):
    collect_firmware_status({"CarParamsPersistent": current()["CarParams"]})
  with pytest.raises(ValueError, match="Ford or Lincoln"):
    collect_firmware_status({"CarParams": CarParams.new_message(brand="mock").to_bytes()})
  with pytest.raises(ValueError):
    collect_firmware_status({"CarParams": b"malformed"})


@pytest.mark.parametrize("status", [301, 403, 429, 503, None])
def test_no_network_retry_or_redirect_after_failed_send(status):
  report = collect_firmware_status(current(response(0xF10A, b"ABCD-14D004-BC")))
  with patch("requests.post") as post:
    if status is None:
      post.side_effect = requests.Timeout()
    else:
      post.return_value.status_code = status
    assert not send_firmware_status(report)[0]
    post.assert_called_once()

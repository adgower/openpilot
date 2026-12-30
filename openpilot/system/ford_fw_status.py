"""Manual Ford firmware reports compatible with BluePilot's fw-status project.

Wire format: BluePilotDev/bluepilot, bluepilot/system/fw_status/report.py at 54fbfd805.
No vehicle queries or network requests are made when collecting a preview.
"""
import json
import re
import uuid
from dataclasses import dataclass
from datetime import UTC, datetime

import fastcapnp as capnp

from opendbc.car.structs import CarParams
from openpilot.common.hardware import HARDWARE

ENVELOPE_URL = "https://glitchtip.bluepilot.dev/api/2/envelope/"
# Public client ingestion key published with BluePilot's device reporter; it cannot read reports.
PUBLIC_INGEST_KEY = "e0b6abb5b797478f9bfa53e52700b1b9"
PSCM_ADDRESS = 0x730
PSCM_FIELDS = {0xF188: "strategy", 0xF10A: "dataFile", 0xF124: "calibration"}
PART_NUMBER = re.compile(rb"[A-HJ-NP-Z][0-9A-HJ-NP-Z]{3}-[0-9A-HJ-NP-Z]{5,6}-[A-HJ-NP-Z]{2,}")


@dataclass(frozen=True)
class FirmwareReport:
  # This immutable snapshot is used for both the preview and the confirmed HTTP request.
  payload: str
  conflicts: tuple[str, ...] = ()

  @property
  def complete(self) -> bool:
    return not self.conflicts and all(json.loads(self.payload)["pscm"].values())

  @property
  def can_send(self) -> bool:
    pscm = json.loads(self.payload)["pscm"]
    return not self.conflicts and bool(pscm["dataFile"] or pscm["calibration"])

  @property
  def preview(self) -> str:
    r = json.loads(self.payload)
    p = r["pscm"]
    lines = [r["fingerprint"]]
    if self.conflicts:
      lines.append(f"Conflicting PSCM replies for {', '.join(self.conflicts)}. Submission unavailable.")
    return "\n".join([*lines, f"Strategy (F188): {p['strategy'] or 'No answer'}",
                      f"Data file (F10A): {p['dataFile'] or 'No answer'}", f"Calibration (F124): {p['calibration'] or 'No answer'}",
                      f"Dongle ID: {r['dongleId'] or 'Unavailable'}", f"VIN prefix: {r['vinPrefix'] or 'Unavailable'}",
                      f"BluePilot also receives {len(r['modules'])} module part-number entries, the fingerprint details and software build."])


def collect_firmware_status(params) -> FirmwareReport:
  raw = params.get("CarParams")
  if not raw:
    raise ValueError("No current vehicle data. Start the vehicle once, then open the report while parked.")
  try:
    with CarParams.from_bytes(raw) as cp:
      if cp.brand != "ford":
        raise ValueError("Firmware reporting is available after a Ford or Lincoln is recognized.")
      fingerprint, source, fuzzy = cp.carFingerprint, str(cp.fingerprintSource), cp.fuzzyFingerprint
      vin = cp.carVin.strip().upper()
      pscm = dict.fromkeys(PSCM_FIELDS.values(), "")
      conflicts = set()
      modules = {}
      for fw in cp.carFw:
        request = bytes(fw.request[-1]) if len(fw.request) else b""
        if len(request) != 3 or request[0] != 0x22:
          continue
        did = int.from_bytes(request[1:], "big")
        if did not in PSCM_FIELDS or not (part := PART_NUMBER.search(bytes(fw.fwVersion))):
          continue
        number = part.group().decode("ascii")
        if fw.address == PSCM_ADDRESS:
          field = PSCM_FIELDS[did]
          if pscm[field] and pscm[field] != number:
            conflicts.add(f"{did:04X}")
          else:
            pscm[field] = number
        key = (fw.address, fw.subAddress, did)
        if key not in modules:
          modules[key] = {"ecu": str(fw.ecu), "address": hex(fw.address), "subAddress": fw.subAddress, "did": f"{did:04X}", "partNumber": number}
  except capnp.KjException as exc:
    raise ValueError("Unable to read the current vehicle fingerprint. Try again after the next startup.") from exc

  report = {
    "schema": 1, "reportedAt": datetime.now(UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
    "fingerprint": fingerprint, "fingerprintSource": source, "fuzzy": fuzzy,
    "vinPrefix": vin[:12] if re.fullmatch(r"[A-HJ-NPR-Z0-9]{17}", vin) and vin != "0" * 17 else "",
    "dongleId": params.get("DongleId") or "",
    "pscm": pscm, "modules": list(modules.values()),
    "build": {"version": params.get("Version") or "", "branch": params.get("GitBranch") or "",
              "commit": params.get("GitCommit") or "", "device": HARDWARE.get_device_type()},
  }
  return FirmwareReport(json.dumps(report, separators=(",", ":")), tuple(sorted(conflicts)))


def send_firmware_status(report: FirmwareReport) -> tuple[bool, str]:
  import requests

  if report.conflicts:
    return False, "Conflicting steering-module part numbers. Submit after a fresh Ford firmware query."
  if not report.can_send:
    return False, "No PSCM data-file or calibration response yet. Collect fresh Ford firmware before submitting."
  r = json.loads(report.payload)
  p, build = r["pscm"], r["build"]
  event_id, now = uuid.uuid4().hex, datetime.now(UTC)
  event = {
    "event_id": event_id, "timestamp": now.isoformat(), "platform": "python", "level": "info", "logger": "bluepilot.fw_status",
    "message": {"formatted": f"Firmware status: {r['fingerprint']} PSCM {p['strategy'] or 'no answer'} / {p['dataFile'] or 'no data file'}"},
    "fingerprint": ["fw-status", r["fingerprint"], p["strategy"] or "-", p["dataFile"] or "-"],
    "release": build["version"] or None,
    "tags": {"kind": "fw_status", "car_fingerprint": r["fingerprint"], "pscm_strategy": p["strategy"] or "-",
             "pscm_data_file": p["dataFile"] or "-", "pscm_calibration": p["calibration"] or "-",
             "dongle_id": r["dongleId"] or "-", "branch": build["branch"] or "-", "commit": (build["commit"] or "-")[:12]},
    "extra": {"fw_status": report.payload},
  }
  body = json.dumps(event, separators=(",", ":")).encode()
  header = json.dumps({"event_id": event_id, "sent_at": now.strftime("%Y-%m-%dT%H:%M:%SZ")}).encode()
  item = json.dumps({"type": "event", "length": len(body), "content_type": "application/json"}).encode()
  headers = {"Content-Type": "application/x-sentry-envelope",
             "X-Sentry-Auth": f"Sentry sentry_version=7, sentry_client=bluepilot-fw-status/1, sentry_key={PUBLIC_INGEST_KEY}"}
  try:
    response = requests.post(ENVELOPE_URL, data=b"\n".join((header, item, body, b"")), headers=headers, timeout=10, allow_redirects=False)
  except requests.RequestException:
    return False, "Delivery could not be confirmed. Check Wi-Fi and try again later."
  if 200 <= response.status_code < 300:
    if r["dongleId"]:
      return True, f"BluePilot accepted the report. Your dongle ID for Discord #tuning-database is {r['dongleId']}."
    return True, "BluePilot accepted the report. No dongle ID was available."
  return False, f"BluePilot answered HTTP {response.status_code}. Try again later."

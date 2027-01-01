# -*- coding: utf-8 -*-
"""Try several waysto bind CycloneDDS on Windows and count discovered participants."""
import os
import socket
import subprocess
import time
import uuid

from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsParticipant
from cyclonedds.domain import Domain, DomainParticipant

CFG = """<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        {iface}
      </Interfaces>
    </General>
  </Domain>
</CycloneDDS>"""


def adapter_names():
    out = subprocess.run(["powershell", "-NoProfile", "-Command",
                          "Get-NetAdapter | Where-Object Status -eq 'Up' | Select-Object -ExpandProperty Name"],
                         capture_output=True, text=True, encoding="utf-8", errors="replace").stdout
    return [l.strip() for l in out.splitlines() if l.strip()]


def try_bind(label, iface_xml):
    cfg_path = os.path.join(os.environ.get("TEMP", "."), f"cdds_{uuid.uuid4().hex}.xml")
    with open(cfg_path, "w", encoding="utf-8") as f:
        f.write(CFG.format(iface=iface_xml))
    os.environ["CYCLONEDDS_URI"] = "file:///" + cfg_path.replace("\\", "/")
    try:
        dom = Domain(0)
        dp = DomainParticipant(0)
        r = BuiltinDataReader(dp, BuiltinTopicDcpsParticipant)
        time.sleep(4.0)
        samples = r.take(N=100)
        names = []
        for s in samples:
            try:
                names.append(getattr(s.data, "name", "?"))
            except Exception:
                names.append("?")
        print(f"  [{label}] participants={len(samples)} {names[:6]}")
        return len(samples)
    except Exception as e:
        print(f"  [{label}] FAIL {type(e).__name__}: {str(e)[:160]}")
        return -1


print("adapters:", adapter_names())
print("\n== binding trials ==")
for name in adapter_names():
    try_bind(f'name="{name}"', f'<NetworkInterface name="{name}" priority="default" multicast="default"/>')
try_bind('address=192.168.123.222', '<NetworkInterface address="192.168.123.222" priority="default" multicast="default"/>')
try_bind('autodetermine', '<NetworkInterface autodetermine="true" priority="default" multicast="default"/>')
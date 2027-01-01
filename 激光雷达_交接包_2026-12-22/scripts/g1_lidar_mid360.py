# -*- coding: utf-8 -*-
r"""
Livox MID-360 direct UDP client (no Livox-SDK2, no ROS).

Why: G1's new firmware does not start the lidar driver, and the Jetson has no
livox process. The MID-360 itself is a plain UDP device - it only sends
heartbeat until the host tells it where to push point cloud. So we speak the
protocol directly from Windows.

Protocol (Livox wiki, MID-360 v1.4.12):
  control frame  : 0xAA 0x00 len[2] seq[4] cmd_id[2] cmd_type sender resv[6] crc16[2] crc32[4] data
  device discover: UDP broadcast to 192.168.123.120:56000, cmd_id 0x0000
  param config   : cmd_id 0x0100, key/value list
  point cloud    : lidar 56300 -> host 56301, 36-byte header, dot_num points
  IMU            : lidar 56400 -> host 56401

Usage:
    python scripts/g1_lidar_mid360.py --discover
    python scripts/g1_lidar_mid360.py --status
    python scripts/g1_lidar_mid360.py --start --seconds 5 --save out/lidar.pcd
    python scripts/g1_lidar_mid360.py --stop

Read-only by default except --start/--stop which change the lidar's push target
and work state. --stop restores standby mode.
"""
import argparse
import os
import socket
import struct
import time
import zlib

LIDAR_IP = "192.168.123.120"
HOST_IP = "192.168.123.222"

CMD_PORT = 56100          # lidar control listen port
DISCOVERY_PORT = 56000    # broadcast discovery port (lidar side)
POINT_PORT = 56301        # host receiving port for point cloud
IMU_PORT = 56401          # host receiving port for IMU
STATE_PORT = 56201        # host receiving port for push/state

# ---------------------------------------------------------------- CRC ----
def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: init 0xFFFF, poly 0x1021, no reflection."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


# ------------------------------------------------------------- frames ----
_seq = [0]


def build_cmd(cmd_id: int, data: bytes = b"") -> bytes:
    _seq[0] = (_seq[0] + 1) & 0xFFFFFFFF
    length = 24 + len(data)
    head = struct.pack(
        "<BBHIHBB6s",
        0xAA, 0x00, length, _seq[0], cmd_id,
        0x00,      # cmd_type: REQ
        0x00,      # sender_type: host
        b"\x00" * 6,
    )
    c16 = crc16_ccitt_false(head)          # crc16 covers sof..resv (18 bytes)
    c32 = crc32(data) if data else 0
    return head + struct.pack("<HI", c16, c32) + data


def parse_cmd(pkt: bytes):
    if len(pkt) < 24 or pkt[0] != 0xAA:
        return None
    length, seq, cmd_id, cmd_type, sender = struct.unpack("<HIHBB", pkt[2:12])
    return {
        "length": length, "seq": seq, "cmd_id": cmd_id,
        "cmd_type": cmd_type, "sender": sender, "data": pkt[24:length],
    }


def kv(key: int, value: bytes) -> bytes:
    return struct.pack("<HH", key, len(value)) + value


def ip_port_cfg(ip: str, port: int) -> bytes:
    return socket.inet_aton(ip) + struct.pack("<HH", port, 0)


# ------------------------------------------------------------ actions ----
def discover(timeout=2.0):
    """Broadcast 0x0000 and read the ACK (dev type / SN / ip / cmd port)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((HOST_IP, 0))
    s.settimeout(timeout)
    s.sendto(build_cmd(0x0000), (LIDAR_IP, DISCOVERY_PORT))
    try:
        while True:
            pkt, addr = s.recvfrom(2048)
            f = parse_cmd(pkt)
            if not f or f["cmd_id"] != 0x0000:
                continue
            d = f["data"]
            ret = d[0]
            dev_type = d[1]
            sn = d[2:18].split(b"\x00")[0].decode("ascii", "replace")
            ip = ".".join(str(x) for x in d[18:22])
            cmd_port = struct.unpack("<H", d[22:24])[0]
            print(f"  from {addr[0]}:{addr[1]}")
            print(f"  ret_code={ret} dev_type=0x{dev_type:02x} sn={sn} ip={ip} cmd_port={cmd_port}")
            return {"ip": ip, "cmd_port": cmd_port, "sn": sn, "dev_type": dev_type}
    except socket.timeout:
        print("  no discovery ACK (lidar off, wrong IP, or firewall)")
        return None
    finally:
        s.close()


def query(keys, timeout=2.0):
    """0x0101 query parameters by key list."""
    data = struct.pack("<HH", len(keys), 0) + b"".join(struct.pack("<H", k) for k in keys)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((HOST_IP, 0))
    s.settimeout(timeout)
    s.sendto(build_cmd(0x0101, data), (LIDAR_IP, CMD_PORT))
    try:
        while True:
            pkt, _ = s.recvfrom(4096)
            f = parse_cmd(pkt)
            if not f or f["cmd_id"] != 0x0101 or f["cmd_type"] != 0x01:
                continue
            d = f["data"]
            ret = d[0]
            n = struct.unpack("<H", d[1:3])[0]
            print(f"  ret_code={ret} keys_returned={n}")
            off = 3
            out = {}
            for _ in range(n):
                k, ln = struct.unpack("<HH", d[off:off + 4])
                v = d[off + 4: off + 4 + ln]
                out[k] = v
                off += 4 + ln
                print(f"    0x{k:04x} len={ln:<3} hex={v.hex()}")
            return out
    except socket.timeout:
        print("  no query ACK")
        return None
    finally:
        s.close()


def configure(keys_payload, timeout=2.0):
    """0x0100 set parameters; keys_payload is list of kv(key, value)."""
    data = struct.pack("<HH", len(keys_payload), 0) + b"".join(keys_payload)
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((HOST_IP, 0))
    s.settimeout(timeout)
    s.sendto(build_cmd(0x0100, data), (LIDAR_IP, CMD_PORT))
    try:
        while True:
            pkt, _ = s.recvfrom(2048)
            f = parse_cmd(pkt)
            if not f or f["cmd_id"] != 0x0100 or f["cmd_type"] != 0x01:
                continue
            ret = f["data"][0]
            err_key = struct.unpack("<H", f["data"][1:3])[0]
            print(f"  ret_code={ret} error_key=0x{err_key:04x}")
            return ret == 0
    except socket.timeout:
        print("  no config ACK")
        return False
    finally:
        s.close()


def start_stream(seconds=5.0, save_path=None):
    """Point the lidar at us, enable sampling, receive packets."""
    print("[1/3] point cloud target ->", f"{HOST_IP}:{POINT_PORT}")
    configure([
        kv(0x0005, ip_port_cfg(HOST_IP, STATE_PORT)),
        kv(0x0006, ip_port_cfg(HOST_IP, POINT_PORT)),
        kv(0x0007, ip_port_cfg(HOST_IP, IMU_PORT)),
        kv(0x001C, b"\x01"),          # imu_data_en = 1
        kv(0x0000, b"\x01"),          # pcl_data_type = 1 (cartesian 32-bit)
    ])

    print("[2/3] work_tgt_mode -> 0x01 (sampling)")
    configure([kv(0x001A, b"\x01")])

    print(f"[3/3] listening on {HOST_IP}:{POINT_PORT} for {seconds}s ...")
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((HOST_IP, POINT_PORT))
    s.settimeout(1.0)

    packets = 0
    points = 0
    frames = set()
    first_dot = None
    samples = []
    t_end = time.time() + seconds
    while time.time() < t_end:
        try:
            pkt, addr = s.recvfrom(65535)
        except socket.timeout:
            continue
        if len(pkt) < 36:
            continue
        ver = pkt[0]
        length = struct.unpack("<H", pkt[1:3])[0]
        dot_num = struct.unpack("<H", pkt[5:7])[0]
        frame_cnt = pkt[9]
        data_type = pkt[10]
        packets += 1
        points += dot_num
        frames.add(frame_cnt)
        if first_dot is None and data_type == 1:
            first_dot = pkt[36:36 + 14]
        if data_type == 1:
            for i in range(min(dot_num, 96)):
                base = 36 + i * 14
                x, y, z = struct.unpack("<iii", pkt[base:base + 12])
                refl = pkt[base + 12]
                if x == 0 and y == 0 and z == 0:
                    continue
                samples.append((x, y, z, refl))
    s.close()

    print(f"\n  packets={packets} points={points} frames={len(frames)}")
    if first_dot is not None:
        x, y, z = struct.unpack("<iii", first_dot[:12])
        print(f"  first point: x={x}mm y={y}mm z={z}mm refl={first_dot[12]}")
    if samples:
        xs = [p[0] for p in samples]
        ys = [p[1] for p in samples]
        zs = [p[2] for p in samples]
        near = [p for p in samples if 0 < (p[0]**2 + p[1]**2 + p[2]**2) ** 0.5 < 1500]
        print(f"  x range: {min(xs)}..{max(xs)} mm")
        print(f"  y range: {min(ys)}..{max(ys)} mm")
        print(f"  z range: {min(zs)}..{max(zs)} mm")
        print(f"  points within 1.5 m: {len(near)}")
        if save_path:
            os.makedirs(os.path.dirname(save_path) or ".", exist_ok=True)
            with open(save_path, "w", encoding="ascii") as f:
                f.write("VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 1\n"
                        "TYPE F F F U\nCOUNT 1 1 1 1\n"
                        f"WIDTH {len(samples)}\nHEIGHT 1\n"
                        f"POINTS {len(samples)}\nDATA ascii\n")
                for x, y, z, r in samples:
                    f.write(f"{x/1000.0:.4f} {y/1000.0:.4f} {z/1000.0:.4f} {r}\n")
            print(f"  saved {len(samples)} points -> {save_path}")
    else:
        print("  [NO POINTS] lidar accepted config but sent nothing")
    return packets > 0


def standby():
    print("work_tgt_mode -> 0x02 (standby)")
    configure([kv(0x001A, b"\x02")])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--discover", action="store_true", help="broadcast 0x0000 device query")
    ap.add_argument("--status", action="store_true", help="query product/sn/work state")
    ap.add_argument("--start", action="store_true", help="configure push target and receive points")
    ap.add_argument("--stop", action="store_true", help="set standby")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--save")
    a = ap.parse_args()

    if a.discover:
        print("== discovery ==")
        discover()
    elif a.status:
        print("== status ==")
        query([0x8000, 0x8001, 0x8006, 0x8002, 0x8005, 0x8007])
    elif a.start:
        start_stream(a.seconds, a.save)
    elif a.stop:
        standby()
    else:
        ap.print_help()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
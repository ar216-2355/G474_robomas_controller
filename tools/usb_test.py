#!/usr/bin/env python3
"""
G474_robomas_controller の USB CDC 通信を CAN 機器なしで検証するツール。

ボードは何もしなくても 10ms 周期で USBFeedbackPacket (header=0x5A5A) を
送り続けるので、それを受信してチェックサムと受信レートを検証する。
--setpid を付けると CMD_SET_PID を1台分送信し、
pid_configured_mask に反映されるかで双方向通信も確認できる。

使い方:
    pip install pyserial   (または: pip3 install --user pyserial)
    python3 tools/usb_test.py /dev/tty.usbmodemXXXX
    python3 tools/usb_test.py /dev/tty.usbmodemXXXX --setpid 1
"""
import argparse
import glob
import struct
import sys
import time

import serial

FEEDBACK_HEADER = 0x5A5A
FEEDBACK_FMT = "<HBHB" + "ffhB" * 16 + "H"
FEEDBACK_SIZE = struct.calcsize(FEEDBACK_FMT)

CTRL_HEADER = 0xA5A5
CMD_SET_PID = 0x02
CTRL_SIZE = 85  # header(2) + command_id(1) + payload(80) + checksum(2)


def checksum(data: bytes) -> int:
    return sum(data) & 0xFFFF


def build_set_pid_packet(motor_id: int) -> bytes:
    # PIDConfig: motor_id(B) + 10 floats
    payload = struct.pack(
        "<Bffffffffff",
        motor_id,
        1.0, 0.1, 0.0, 1000.0, 5000.0,   # speed kp,ki,kd,i_limit,output_limit
        1.0, 0.0, 0.0, 1000.0, 5000.0,   # position kp,ki,kd,i_limit,output_limit
    )
    payload += b"\x00" * (80 - len(payload))
    body = struct.pack("<HB", CTRL_HEADER, CMD_SET_PID) + payload
    return body + struct.pack("<H", checksum(body))


def find_port() -> str:
    candidates = glob.glob("/dev/tty.usbmodem*")
    if not candidates:
        sys.exit("USBシリアルポートが見つかりません。ケーブル接続を確認してください。")
    if len(candidates) > 1:
        print("複数のポートが見つかりました:", candidates)
    return candidates[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", help="例: /dev/tty.usbmodem1234")
    ap.add_argument("--setpid", type=int, metavar="MOTOR_ID",
                     help="指定したモーターIDにダミーPIDを送って双方向通信を確認する (1-16)")
    args = ap.parse_args()

    port = args.port or find_port()
    ser = serial.Serial(port, baudrate=115200, timeout=0.5)
    print(f"接続: {port}")

    if args.setpid:
        pkt = build_set_pid_packet(args.setpid)
        ser.write(pkt)
        print(f"CMD_SET_PID をモーター{args.setpid}へ送信しました ({len(pkt)} bytes)")

    buf = bytearray()
    ok_count = 0
    ng_count = 0
    last_report = time.time()
    last_state = None

    print("受信中... Ctrl+C で終了")
    try:
        while True:
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)

            # ヘッダ 0x5A 0x5A を探して1パケットずつ切り出す (ファームウェアの同期方式と同じ考え方)
            while True:
                idx = buf.find(bytes([0x5A, 0x5A]))
                if idx < 0:
                    if len(buf) > 4096:
                        buf.clear()
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < FEEDBACK_SIZE:
                    break

                candidate = bytes(buf[:FEEDBACK_SIZE])
                body, recv_checksum = candidate[:-2], struct.unpack("<H", candidate[-2:])[0]
                if checksum(body) == recv_checksum:
                    fields = struct.unpack(FEEDBACK_FMT, candidate)
                    header, system_state, pid_mask, _reserved = fields[0:4]
                    motors = fields[4:-1]
                    ok_count += 1
                    del buf[:FEEDBACK_SIZE]

                    if system_state != last_state:
                        names = {0: "EMERGENCY", 1: "READY", 2: "DRIVE"}
                        print(f"[state] -> {names.get(system_state, system_state)}")
                        last_state = system_state

                    if args.setpid and ok_count % 20 == 0:
                        bit = (pid_mask >> (args.setpid - 1)) & 1
                        print(f"  pid_configured_mask=0x{pid_mask:04X} "
                              f"(motor {args.setpid} configured: {bool(bit)})")
                else:
                    ng_count += 1
                    del buf[:2]  # ヘッダだけ捨てて再探索(ファームウェアと同じ自己修復)

            now = time.time()
            if now - last_report >= 1.0:
                print(f"OK={ok_count} pkt/s, checksum NG={ng_count}")
                ok_count = 0
                ng_count = 0
                last_report = now
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()

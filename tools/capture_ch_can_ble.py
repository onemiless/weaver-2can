#!/usr/bin/env python3
import argparse
import asyncio
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import time

try:
    from bleak import BleakClient, BleakScanner
except ImportError as error:
    raise SystemExit("缺少 bleak：请先运行 python3 -m pip install bleak") from error

SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e54dccaec"
NOTIFY_UUID = "6e400003-b5a3-f393-e0a9-e50e54dccaec"
RECORD_NAMES = ("RX", "TX", "BOOT", "BUS_OFF")


def decode_packet(data):
    if len(data) not in (16, 20):
        raise ValueError(f"未知记录长度: {len(data)}")
    diagnostic = len(data) == 20
    record_type = data[14] if diagnostic else 0
    dlc = data[4]
    if dlc > 8 or record_type >= len(RECORD_NAMES):
        raise ValueError(f"无效 DLC 或记录类型: dlc={dlc} type={record_type}")
    can_id = int.from_bytes(data[0:4], "little")
    payload = bytes(data[6:6 + dlc])
    decoded = {
        "id": can_id,
        "idHex": f"0x{can_id:03X}",
        "dlc": dlc,
        "canFlags": data[5],
        "dataHex": payload.hex(" ").upper(),
        "recordType": record_type,
        "record": RECORD_NAMES[record_type],
        "status": data[15] if diagnostic else 0,
        "deviceMs": int.from_bytes(data[16:20], "little") if diagnostic else None,
        "rawHex": bytes(data).hex(),
    }
    if record_type == 2 and dlc >= 6:
        decoded["resetReason"] = payload[1]
        decoded["bootCount"] = int.from_bytes(payload[2:6], "little")
    elif record_type == 3 and dlc == 8:
        decoded["twaiState"] = payload[1]
        decoded["txErrorCounter"] = int.from_bytes(payload[2:4], "little")
        decoded["rxErrorCounter"] = int.from_bytes(payload[4:6], "little")
        decoded["busOffOrdinal"] = int.from_bytes(payload[6:8], "little")
    return decoded


def utc_now():
    return datetime.now(timezone.utc).isoformat()


async def capture(device_name, output_path, address=None):
    started = time.monotonic()
    counts = Counter()
    device = address
    output_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"OUTPUT {output_path}", flush=True)
    with output_path.open("x", encoding="utf-8") as output:
        def save(record):
            output.write(json.dumps(record, ensure_ascii=False) + "\n")
            output.flush()

        def on_notify(_, data):
            try:
                decoded = decode_packet(data)
                record = {
                    "hostTime": utc_now(),
                    "hostMonotonicMs": (time.monotonic() - started) * 1000,
                    **decoded,
                }
                counts[decoded["record"]] += 1
                total = sum(counts.values())
                if decoded["record"] != "RX" or total <= 5 or total % 100 == 0:
                    print(
                        decoded["record"], decoded["idHex"], f"ms={decoded['deviceMs']}",
                        f"status={decoded['status']}", decoded["dataHex"], flush=True,
                    )
            except Exception as error:
                counts["ERROR"] += 1
                record = {"hostTime": utc_now(), "record": "ERROR", "error": str(error),
                          "rawHex": bytes(data).hex()}
                print("DECODE_ERROR", error, flush=True)
            save(record)

        while True:
            try:
                if device is None:
                    print(f"SCANNING {device_name}", flush=True)
                    device = await BleakScanner.find_device_by_filter(
                        lambda d, adv: (d.name or adv.local_name or "") == device_name,
                        timeout=15,
                    )
                    if device is None:
                        print("DEVICE_NOT_FOUND retrying", flush=True)
                        await asyncio.sleep(1)
                        continue
                device_address = getattr(device, "address", device)
                print("DEVICE", device_address, flush=True)

                disconnected = asyncio.Event()
                client = BleakClient(device, disconnected_callback=lambda _: disconnected.set())
                async with client:
                    await client.start_notify(NOTIFY_UUID, on_notify)
                    save({"hostTime": utc_now(), "record": "CONNECTED", "address": device_address})
                    print("CONNECTED", device_address, flush=True)
                    while client.is_connected and not disconnected.is_set():
                        await asyncio.sleep(0.5)
                save({"hostTime": utc_now(), "record": "DISCONNECTED"})
                print("DISCONNECTED reconnecting", flush=True)
            except asyncio.CancelledError:
                raise
            except Exception as error:
                counts["CONNECTION_ERROR"] += 1
                save({"hostTime": utc_now(), "record": "CONNECTION_ERROR",
                      "error": f"{type(error).__name__}: {error}"})
                print("CONNECTION_ERROR", type(error).__name__, error, flush=True)
                if address is None:
                    device = None
                await asyncio.sleep(1)
        save({"hostTime": utc_now(), "record": "SUMMARY", **counts})


def main():
    parser = argparse.ArgumentParser(description="持续采集 T2CAN BLE CAN 诊断记录")
    parser.add_argument("--device", default="T2CAN-CH", help="BLE 设备名，默认 T2CAN-CH")
    parser.add_argument("--address", help="已知 BLE 地址；指定后跳过扫描直接连接")
    parser.add_argument("--output", type=Path, help="JSONL 输出路径，默认在 artifacts 下新建目录")
    args = parser.parse_args()
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    output = args.output or Path(__file__).resolve().parents[1] / "artifacts" / f"ch-can-ble-{stamp}" / "capture.jsonl"
    try:
        asyncio.run(capture(args.device, output, args.address))
    except KeyboardInterrupt:
        print("STOPPED", output, flush=True)


if __name__ == "__main__":
    main()

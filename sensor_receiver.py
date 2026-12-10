import asyncio, struct, csv, time
from bleak import BleakScanner, BleakClient

DEVICE_NAME = "MySensor"
DATA_UUID = "19b10001-e8f2-537e-4f6c-d104768a1214"
FALL_UUID = "19b10002-e8f2-537e-4f6c-d104768a1214"

f = open("sensor_data.csv", "w", newline="")
writer = csv.writer(f)
writer.writerow(["pc_time", "arduino_ms", "ax", "ay", "az"])

def on_data(_, data: bytearray):
    if len(data) != 16:
        print("Unexpected length", len(data)); return
    t, ax, ay, az = struct.unpack("<Ifff", data)
    writer.writerow([time.time(), t, ax, ay, az])
    print(f"{t} ms  ax={ax:.2f} ay={ay:.2f} az={az:.2f}")

def on_fall(_, data: bytearray):
    print("!!! FALL FLAG =", data[0])

async def main():
    print(f"Scanning for {DEVICE_NAME}...")
    device = await BleakScanner.find_device_by_name(DEVICE_NAME, timeout=30.0)
    if device is None:
        print("Not found."); return
    async with BleakClient(device) as client:
        await client.start_notify(DATA_UUID, on_data)
        await client.start_notify(FALL_UUID, on_fall)
        print("Streaming. Ctrl+C to stop.")
        await asyncio.Event().wait()

try:
    asyncio.run(main())
except KeyboardInterrupt:
    pass
finally:
    f.close()


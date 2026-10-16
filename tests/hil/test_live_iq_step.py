import asyncio
import websockets
import json
import urllib.request
import time

async def main():
    uri = "ws://127.0.0.1:1111/ws/telemetry"
    print("Connecting to websocket...")
    async with websockets.connect(uri) as ws:
        # Read 3 baseline frames
        for i in range(3):
            msg = await ws.recv()
            data = json.loads(msg)
            print(f"Baseline {i}: v_bus={data['v_bus']:.2f}V, state={data['motor_state']}, Iq={data['i_q']:.3f}A, Id={data['i_d']:.3f}A, Vd={data['vd']:.2f}V, Vq={data['vq']:.2f}V")

        # Send IQ 0.2A via /api/command
        print("\nSending command: IQ 0.2")
        req = urllib.request.Request(
            "http://127.0.0.1:1111/api/command",
            data=json.dumps({"command": "IQ 0.2"}).encode("utf-8"),
            headers={"Content-Type": "application/json"}
        )
        with urllib.request.urlopen(req) as resp:
            print("API response:", resp.read().decode())

        # Collect 20 frames (~200ms)
        frames = []
        for i in range(20):
            msg = await ws.recv()
            data = json.loads(msg)
            frames.append(data)
            print(f"[{i:02d}] t={data['timestamp_ms']}ms state={data['motor_state']} mode={data['control_mode']} spd={data['speed_rpm']:.1f} Iq={data['i_q']:.3f} Id={data['i_d']:.3f} Vd={data['vd']:.2f} Vq={data['vq']:.2f} Vbus={data['v_bus']:.2f}V fault={data['fault_code']}")

        # Send STOP
        print("\nSending STOP...")
        req = urllib.request.Request(
            "http://127.0.0.1:1111/api/command",
            data=json.dumps({"command": "STOP"}).encode("utf-8"),
            headers={"Content-Type": "application/json"}
        )
        with urllib.request.urlopen(req) as resp:
            print("API response:", resp.read().decode())

        for i in range(5):
            msg = await ws.recv()
            data = json.loads(msg)
            print(f"[STOP {i}] state={data['motor_state']} Iq={data['i_q']:.3f} Id={data['i_d']:.3f} Vbus={data['v_bus']:.2f}V fault={data['fault_code']}")

if __name__ == "__main__":
    asyncio.run(main())

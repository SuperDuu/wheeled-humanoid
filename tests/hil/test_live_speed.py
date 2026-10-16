import requests
import time
import json
import websockets
import asyncio

async def test(target_rpm=20):
    print(f"=== Testing SPEED {target_rpm} ===")
    r = requests.post("http://localhost:1111/api/command", json={"command": f"SPEED {target_rpm}"})
    print("Command response:", r.json())
    await asyncio.sleep(0.1)
    
    async with websockets.connect("ws://localhost:1111/ws/telemetry") as ws:
        for i in range(25):
            msg = await ws.recv()
            d = json.loads(msg)
            t = i * 0.1
            st = d.get("motor_state", 0)
            spd = d.get("speed_rpm", 0.0)
            iq = d.get("i_q", 0.0)
            vd = d.get("vd", 0.0)
            vq = d.get("vq", 0.0)
            flt = d.get("fault_code", 0)
            print(f"[{t:4.1f}s] State={st} Spd={spd:6.1f}RPM Iq={iq:6.3f}A Vd={vd:5.2f}V Vq={vq:5.2f}V Fault=0x{flt:02X}")
            await asyncio.sleep(0.1)
            
    print("Stopping motor...")
    requests.post("http://localhost:1111/api/command", json={"command": "STOP"})
    await asyncio.sleep(0.5)

if __name__ == "__main__":
    asyncio.run(test(20))

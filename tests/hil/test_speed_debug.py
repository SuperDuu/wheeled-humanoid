import asyncio
import websockets
import json
import requests
import time

async def test_speed():
    uri = "ws://localhost:1111/ws/telemetry"
    api_cmd = "http://localhost:1111/api/command"
    
    print("=================================================================")
    print("🔬 SPEED 50 DETAILED TRACKING INSPECTION")
    print("=================================================================")
    
    async with websockets.connect(uri) as ws:
        # Flush initial frames
        for _ in range(5):
            await ws.recv()
            
        init = json.loads(await ws.recv())
        print(f"INITIAL: VBUS={init.get('v_bus'):.2f}V, Dir={init.get('encoder_dir')}, ZeroAngle={init.get('zero_elec_angle'):.4f}")
        
        print("\n>>> Commanding SPEED 50 ...")
        res = requests.post(api_cmd, json={"command": "SPEED 50"})
        print(f"Response: {res.json()}")
        
        t0 = time.time()
        samples = []
        while time.time() - t0 < 3.0:
            msg = await ws.recv()
            d = json.loads(msg)
            samples.append(d)
            await asyncio.sleep(0.05)
            
        print(">>> Stopping motor ...")
        requests.post(api_cmd, json={"command": "STOP"})
        await asyncio.sleep(0.5)
        
        print("\nTime(s) | Tgt_RPM | Act_RPM | Iq_Tgt(A) | Iq_Act(A) |   Vd(V) |   Vq(V)")
        print("-" * 70)
        for i, s in enumerate(samples[::2]):
            t = i * 0.1
            tgt = s.get("speed_target_rpm", 0)
            act = s.get("speed_rpm", 0)
            iq_tgt = s.get("i_q_target", 0)
            iq_act = s.get("i_q", 0)
            vd = s.get("vd", 0)
            vq = s.get("vq", 0)
            print(f"{t:6.2f}  | {tgt:7.1f} | {act:7.1f} | {iq_tgt:9.3f} | {iq_act:9.3f} | {vd:7.2f} | {vq:7.2f}")

if __name__ == "__main__":
    asyncio.run(test_speed())

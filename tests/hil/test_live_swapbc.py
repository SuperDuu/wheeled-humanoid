import requests
import json
import time
import websockets
import asyncio

async def test_swap():
    api = "http://localhost:1111/api/command"
    uri = "ws://localhost:1111/ws/telemetry"
    
    # 1. Enable SWAPBC 1
    requests.post(api, json={"command": "SWAPBC 1"})
    print("Enabled SWAPBC 1")
    await asyncio.sleep(0.1)
    
    # 2. Run ALIGN
    print("Running ALIGN with SWAPBC 1...")
    requests.post(api, json={"command": "ALIGN"})
    await asyncio.sleep(13.5) # wait for alignment sweep
    
    # 3. Check alignment result
    async with websockets.connect(uri) as ws:
        d = json.loads(await ws.recv())
        st = d.get("motor_state")
        zero = d.get("zero_elec_angle")
        edir = d.get("encoder_dir")
        print("Post-Align: State=%d Zero=%.4f Dir=%d" % (st, zero, edir))
        
    # 4. Test SPEED 50
    print("Testing SPEED 50...")
    requests.post(api, json={"command": "SPEED 50"})
    await asyncio.sleep(0.1)
    async with websockets.connect(uri) as ws:
        for i in range(25):
            d = json.loads(await ws.recv())
            st = d.get("motor_state")
            tgt = d.get("speed_target_rpm")
            act = d.get("speed_rpm")
            iq = d.get("i_q")
            vq = d.get("vq")
            print("St=%d Tgt=%.1f Act=%.1f Iq=%.3f Vq=%.2f" % (st, tgt, act, iq, vq))
            await asyncio.sleep(0.1)
            
    requests.post(api, json={"command": "STOP"})
    print("Stopped safely.")

if __name__ == "__main__":
    asyncio.run(test_swap())

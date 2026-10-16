import asyncio
import websockets
import json
import requests
import time

async def verify_sign():
    uri = "ws://localhost:1111/ws/telemetry"
    api_cmd = "http://localhost:1111/api/command"
    
    print("=================================================================")
    print("🔍 SIGN CONVENTION VERIFICATION TEST (IQ = +0.15 A)")
    print("=================================================================")
    
    async with websockets.connect(uri) as ws:
        # Flush initial frames
        for _ in range(5):
            await ws.recv()
            
        init = json.loads(await ws.recv())
        print(f"INITIAL: VBUS={init.get('v_bus'):.2f}V, Angle={init.get('mech_angle'):.4f} rad, Dir={init.get('encoder_dir')}")
        
        # Apply +0.15A current
        print("\n>>> Applying IQ = +0.15 A for 1.2 seconds ...")
        requests.post(api_cmd, json={"command": "IQ 0.15"})
        
        t0 = time.time()
        samples = []
        while time.time() - t0 < 1.2:
            msg = await ws.recv()
            d = json.loads(msg)
            samples.append(d)
            await asyncio.sleep(0.02)
            
        print(">>> Stopping motor ...")
        requests.post(api_cmd, json={"command": "STOP"})
        await asyncio.sleep(0.5)
        
        print("\n=== SAMPLES DURING IQ = +0.15 A ===")
        for s in samples[::5]: # every 5th sample
            ang = s.get("mech_angle", 0)
            spd = s.get("speed_rpm", 0)
            iq = s.get("i_q", 0)
            vq = s.get("vq", 0)
            vd = s.get("vd", 0)
            fc = s.get("fault_code", 0)
            print(f"Angle={ang:.4f} rad | Spd={spd:6.1f} RPM | Iq={iq:.3f} A | Vq={vq:5.2f} V | Fault=0x{fc:02X}")
            
        # Analysis
        start_ang = samples[0].get("mech_angle", 0)
        end_ang = samples[-1].get("mech_angle", 0)
        mean_spd = sum(s.get("speed_rpm", 0) for s in samples[len(samples)//2:]) / (len(samples)//2)
        print(f"\nDelta Angle: {end_ang - start_ang:+.4f} rad")
        print(f"Mean Speed:  {mean_spd:+.2f} RPM")
        
        if mean_spd > 5.0:
            print("👉 VERDICT: IQ > 0 produces POSITIVE speed (+). Sign is ALIGNED.")
        elif mean_spd < -5.0:
            print("❌ VERDICT: IQ > 0 produces NEGATIVE speed (-). Sign is INVERTED!")
        else:
            print("⚠️ VERDICT: Motor did not move significantly.")

if __name__ == "__main__":
    asyncio.run(verify_sign())

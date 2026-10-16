import asyncio
import websockets
import json
import requests
import time

async def test_openloop(target_rpm=10.0, voltage=7.0, duration=1.5):
    uri = "ws://localhost:1111/ws/telemetry"
    api_cmd = "http://localhost:1111/api/command"
    
    print("=================================================================")
    print(f"🔬 OPEN-LOOP GEARBOX VERIFICATION: {target_rpm} RPM @ {voltage}V")
    print("=================================================================")
    
    async with websockets.connect(uri) as ws:
        # Flush
        for _ in range(5):
            await ws.recv()
            
        init = json.loads(await ws.recv())
        print(f"INITIAL: VBUS={init.get('v_bus'):.2f}V, MechAngle={init.get('mech_angle'):.4f} rad, Dir={init.get('encoder_dir')}, Zero={init.get('zero_elec_angle'):.4f}")
        
        # Send OPENLOOP command
        cmd = f"OPENLOOP {target_rpm} {voltage}"
        print(f"\n>>> Commanding: {cmd} ...")
        res = requests.post(api_cmd, json={"command": cmd})
        print(f"Response: {res.json()}")
        
        t0 = time.time()
        samples = []
        while time.time() - t0 < duration:
            msg = await ws.recv()
            d = json.loads(msg)
            samples.append(d)
            await asyncio.sleep(0.04)
            
        print(">>> STOPPING MOTOR ...")
        requests.post(api_cmd, json={"command": "STOP"})
        await asyncio.sleep(0.3)
        
        print("\nTime(s) | MechAngle(rad) | PhaseElec(rad) | Speed(RPM) | Ia(A)   | Ib(A)   | Ic(A)   | Fault")
        print("-" * 88)
        for i, s in enumerate(samples[::2]):
            t = i * 0.08
            ang = s.get("mech_angle", 0)
            ph = s.get("phase_elec", 0)
            spd = s.get("speed_rpm", 0)
            ia = s.get("i_a", 0)
            ib = s.get("i_b", 0)
            ic = s.get("i_c", 0)
            flt = s.get("fault_code", 0)
            print(f"{t:6.2f}  | {ang:14.4f} | {ph:14.4f} | {spd:10.1f} | {ia:7.2f} | {ib:7.2f} | {ic:7.2f} | 0x{flt:02X}")
            
        if samples:
            ang_start = samples[0].get("mech_angle", 0)
            ang_end = samples[-1].get("mech_angle", 0)
            delta_ang = ang_end - ang_start
            print(f"\nTotal Angle Traveled: {delta_ang:+.4f} rad ({delta_ang * 180 / 3.14159:+.2f} deg)")
            if abs(delta_ang) < 0.02:
                print("⚠️ Motor DID NOT ROTATE! (Possible mechanical jamming or voltage too low for cycloid friction)")
            elif delta_ang > 0:
                print("👉 Motor rotated FORWARD (+). AS5048A angle increases with forward stator field.")
            else:
                print("👉 Motor rotated BACKWARD (-). AS5048A angle decreases with forward stator field -> Physical Dir is -1!")

if __name__ == "__main__":
    asyncio.run(test_openloop(10.0, 7.0, 1.5))

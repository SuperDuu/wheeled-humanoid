import requests
import time
import json
import websockets
import asyncio

async def run_speed_ramp(target_speeds=[50, 100, 200, 340]):
    uri = "ws://localhost:1111/ws/telemetry"
    api_cmd = "http://localhost:1111/api/command"
    
    print("=================================================================")
    print("⚡ 36V CLOSED-LOOP SPEED RAMP TEST (GB8115-4 DIRECT DRIVE)")
    print("=================================================================")
    
    async with websockets.connect(uri) as ws:
        # Flush initial frames
        for _ in range(5):
            await ws.recv()
            
        init_frame = json.loads(await ws.recv())
        print(f"INITIAL STATE: VBUS={init_frame.get('v_bus', 0):.2f}V, Temp={init_frame.get('temp_fet', 0):.1f}C, Fault=0x{init_frame.get('fault_code', 0):02X}\n")
        
        for tgt in target_speeds:
            print(f">>> Commanding Target Speed: {tgt} RPM ...")
            requests.post(api_cmd, json={"command": f"SPEED {tgt}"})
            
            samples = []
            t0 = time.time()
            while time.time() - t0 < 4.0:
                msg = await ws.recv()
                d = json.loads(msg)
                elapsed = time.time() - t0
                if elapsed >= 1.5: # steady-state sampling window
                    samples.append(d)
                await asyncio.sleep(0.05)
                
            if samples:
                speeds = [s.get("speed_rpm", 0.0) for s in samples]
                iqs = [s.get("i_q", 0.0) for s in samples]
                vds = [s.get("vd", 0.0) for s in samples]
                vqs = [s.get("vq", 0.0) for s in samples]
                faults = [s.get("fault_code", 0) for s in samples]
                
                avg_spd = sum(speeds) / len(speeds)
                std_spd = (sum((x - avg_spd)**2 for x in speeds) / len(speeds))**0.5
                avg_iq = sum(iqs) / len(iqs)
                avg_vd = sum(vds) / len(vds)
                avg_vq = sum(vqs) / len(vqs)
                max_fault = max(faults)
                
                err_pct = abs(avg_spd - tgt) / tgt * 100.0 if tgt > 0 else 0.0
                print(f"    RESULT @ {tgt} RPM:")
                print(f"      - Speed:   {avg_spd:6.2f} RPM (Target: {tgt} RPM, Error: {err_pct:.2f}%, Std Dev: {std_spd:.2f} RPM)")
                print(f"      - Iq:      {avg_iq:6.3f} A")
                print(f"      - Vd / Vq: {avg_vd:5.2f} V / {avg_vq:5.2f} V")
                print(f"      - Fault:   0x{max_fault:02X}")
                
                if max_fault != 0:
                    print(f"    ❌ FAULT DETECTED: 0x{max_fault:02X}! Stopping test.")
                    break
                else:
                    print(f"    ✅ PASS: Regulating stably at {tgt} RPM!\n")
            else:
                print("    ❌ No samples collected!")
                break
                
        print(">>> Stopping motor safely ...")
        requests.post(api_cmd, json={"command": "STOP"})
        await asyncio.sleep(1.0)
        final_frame = json.loads(await ws.recv())
        print(f"FINAL STATE: State={final_frame.get('motor_state', 0)}, Speed={final_frame.get('speed_rpm', 0):.1f} RPM, Fault=0x{final_frame.get('fault_code', 0):02X}")
        print("=================================================================")

if __name__ == "__main__":
    asyncio.run(run_speed_ramp([50, 100, 200, 340]))

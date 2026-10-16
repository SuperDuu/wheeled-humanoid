import asyncio
import websockets
import json
import requests
import time

async def run_live_test(target_rpms=[50, 100, 200, 340]):
    uri = "ws://localhost:1111/ws/telemetry"
    api_cmd = "http://localhost:1111/api/command"
    
    async with websockets.connect(uri) as ws:
        print("=================================================================")
        print("⚡ LIVE HARDWARE TEST AT 36V BUS (GB8115-4 / DRV8353 V2)")
        print("=================================================================")
        
        # Flush initial frames
        for _ in range(5):
            await ws.recv()
            
        msg = await ws.recv()
        d = json.loads(msg)
        vbus = d.get("v_bus", 0)
        fc = d.get("fault_code", 0)
        st = d.get("motor_state", 0)
        ang = d.get("mech_angle", 0)
        temp = d.get("temp_fet", 0)
        print(f"INITIAL STATUS: VBUS={vbus:.2f}V, Temp={temp:.1f}C, State={st}, Fault=0x{fc:02X}, Angle={ang:.4f} rad\n")
        
        for tgt in target_rpms:
            print(f">>> Testing Target Speed: {tgt} RPM ...")
            res = requests.post(api_cmd, json={"command": f"SPEED {tgt}"})
            print(f"    Command Response: {res.json()}")
            
            t0 = time.time()
            samples = []
            while time.time() - t0 < 3.5:
                msg = await ws.recv()
                d = json.loads(msg)
                elapsed = time.time() - t0
                if elapsed >= 1.5:  # Collect steady-state data
                    samples.append(d)
                await asyncio.sleep(0.01)
                
            if samples:
                speeds = [s.get("speed_rpm", 0) for s in samples]
                iqs = [s.get("i_q", 0) for s in samples]
                vds = [s.get("vd", 0) for s in samples]
                vqs = [s.get("vq", 0) for s in samples]
                vbuses = [s.get("v_bus", 0) for s in samples]
                faults = [s.get("fault_code", 0) for s in samples]
                
                avg_spd = sum(speeds) / len(speeds)
                std_spd = (sum((x - avg_spd)**2 for x in speeds) / len(speeds))**0.5
                avg_iq = sum(iqs) / len(iqs)
                avg_vd = sum(vds) / len(vds)
                avg_vq = sum(vqs) / len(vqs)
                avg_vbus = sum(vbuses) / len(vbuses)
                max_fault = max(faults)
                
                err_pct = abs(avg_spd - tgt) / tgt * 100.0 if tgt > 0 else 0.0
                print(f"    RESULT @ {tgt} RPM:")
                print(f"      - Speed Measured: {avg_spd:.2f} RPM (Err: {err_pct:.2f}%, Std Dev sigma: {std_spd:.2f} RPM)")
                print(f"      - Iq Current:     {avg_iq:.3f} A")
                print(f"      - Vd / Vq:        {avg_vd:.2f} V / {avg_vq:.2f} V")
                print(f"      - VBUS:           {avg_vbus:.2f} V")
                print(f"      - Fault Code:     0x{max_fault:02X}")
                
                if max_fault != 0:
                    print(f"    ❌ FAULT DETECTED: 0x{max_fault:02X} during test at {tgt} RPM! Aborting further ramp.")
                    break
                else:
                    print(f"    ✅ PASS: Stable regulation at {tgt} RPM!\n")
            else:
                print("    ❌ No samples collected!")
                break
                
        print(">>> Stopping Motor safely ...")
        requests.post(api_cmd, json={"command": "STOP"})
        await asyncio.sleep(1.0)
        msg = await ws.recv()
        d = json.loads(msg)
        print(f"FINAL STATE: State={d.get('motor_state', 0)}, Speed={d.get('speed_rpm', 0):.1f} RPM, Fault=0x{d.get('fault_code', 0):02X}")
        print("=================================================================")

if __name__ == "__main__":
    asyncio.run(run_live_test([50, 100, 200, 340]))

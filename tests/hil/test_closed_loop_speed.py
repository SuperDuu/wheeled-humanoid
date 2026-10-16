import asyncio
import websockets
import json
import requests
import time

async def run_guarded_speed_test(target_rpm=20.0, max_duration=2.5):
    uri = "ws://localhost:1111/ws/telemetry"
    api_cmd = "http://localhost:1111/api/command"
    
    print("=================================================================")
    print(f"🔬 GUARDED CLOSED-LOOP SPEED TEST: {target_rpm} RPM (Gearbox 1:17)")
    print("=================================================================")
    
    # 1. Ensure GEAR 17.0
    requests.post(api_cmd, json={"command": "GEAR 17.0"})
    time.sleep(0.1)
    
    async with websockets.connect(uri) as ws:
        # Flush initial frames
        for _ in range(5):
            await ws.recv()
            
        init = json.loads(await ws.recv())
        vbus = init.get("v_bus", 0)
        edir = init.get("encoder_dir", 0)
        zero = init.get("zero_elec_angle", 0)
        print(f"PRE-TEST: VBUS={vbus:.2f}V, Dir={edir}, ZeroAngle={zero:.4f} rad, MechAngle={init.get('mech_angle'):.4f} rad")
        
        # Command SPEED
        print(f"\n>>> Commanding: SPEED {target_rpm} ...")
        res = requests.post(api_cmd, json={"command": f"SPEED {target_rpm}"})
        print(f"Response: {res.json()}")
        
        t0 = time.time()
        samples = []
        aborted = False
        stall_count = 0
        
        while time.time() - t0 < max_duration:
            msg = await ws.recv()
            d = json.loads(msg)
            samples.append(d)
            
            # Real-time safety guard: abort if locked with high current
            iq = d.get("i_q", 0.0)
            spd = d.get("speed_rpm", 0.0)
            elapsed = time.time() - t0
            
            if elapsed > 0.5:
                if abs(iq) > 3.0 and abs(spd) < 2.0:
                    stall_count += 1
                    if stall_count > 5:
                        print("\n🚨 SAFETY INTERVENTION: Motor stalled with high current! Aborting immediately!")
                        requests.post(api_cmd, json={"command": "STOP"})
                        aborted = True
                        break
                else:
                    stall_count = max(0, stall_count - 1)
                    
            await asyncio.sleep(0.04)
            
        # Always STOP
        print(">>> STOPPING MOTOR ...")
        requests.post(api_cmd, json={"command": "STOP"})
        await asyncio.sleep(0.3)
        
        # Print table
        print("\nTime(s) | SpdTgt(RPM) | SpdAct(RPM) | IqTgt(A) | IqAct(A) |   Vd(V) |   Vq(V) | Fault")
        print("-" * 80)
        for i, s in enumerate(samples[::2]):
            t = i * 0.08
            tgt = s.get("speed_target_rpm", 0.0)
            act = s.get("speed_rpm", 0.0)
            iq_tgt = s.get("i_q_target", 0.0)
            iq_act = s.get("i_q", 0.0)
            vd = s.get("vd", 0.0)
            vq = s.get("vq", 0.0)
            flt = s.get("fault_code", 0)
            print(f"{t:6.2f}  | {tgt:11.1f} | {act:11.1f} | {iq_tgt:8.3f} | {iq_act:8.3f} | {vd:7.2f} | {vq:7.2f} | 0x{flt:02X}")
            
        if samples and not aborted:
            final_spd = sum(s.get("speed_rpm", 0.0) for s in samples[-10:]) / 10.0
            final_iq = sum(s.get("i_q", 0.0) for s in samples[-10:]) / 10.0
            print(f"\nMean Speed (last 10 samples): {final_spd:.1f} RPM (Target: {target_rpm} RPM)")
            print(f"Mean Iq (last 10 samples):    {final_iq:.3f} A")
            if abs(final_spd - target_rpm) < 5.0:
                print("✅ RESULT: Smooth closed-loop speed tracking ACHIEVED!")
            else:
                print("⚠️ RESULT: Closed-loop active, but speed error remains.")

if __name__ == "__main__":
    asyncio.run(run_guarded_speed_test(20.0, 2.5))

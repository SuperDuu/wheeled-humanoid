import asyncio
import websockets
import json
import requests
import time
import math

API_CMD = "http://localhost:1111/api/command"
WS_URI = "ws://localhost:1111/ws/telemetry"

async def test_position_move(target_deg=30.0, duration=3.5):
    target_rad = target_deg * math.pi / 180.0
    print(f"\n=======================================================")
    print(f"🎯 CLOSED-LOOP POSITION TEST: Target = {target_deg:+.1f}° ({target_rad:+.4f} rad)")
    print(f"=======================================================")

    # Ensure clean stop
    requests.post(API_CMD, json={"command": "STOP"})
    await asyncio.sleep(0.3)

    async with websockets.connect(WS_URI) as ws:
        for _ in range(5): await ws.recv()
        init = json.loads(await ws.recv())
        start_joint = init.get("joint_angle", 0.0)
        start_mech = init.get("mech_angle", 0.0)
        vbus = init.get("v_bus", 0.0)
        print(f"Initial: VBUS={vbus:.2f}V, Start Joint={start_joint:.4f} rad ({start_joint*180/math.pi:.2f}°), Start Mech={start_mech:.4f} rad")

        # Command POS
        print(f">>> Commanding: POS {target_deg} ...")
        res = requests.post(API_CMD, json={"command": f"POS {target_deg}"})
        print(f"Response: {res.json()}")

        t0 = time.time()
        samples = []
        while time.time() - t0 < duration:
            msg = await ws.recv()
            d = json.loads(msg)
            samples.append(d)
            await asyncio.sleep(0.04)

        # Stop
        requests.post(API_CMD, json={"command": "STOP"})
        await asyncio.sleep(0.2)

        print("\nTime(s) | JointAngle(deg) | JointErr(deg) | MechAngle(rad) | IqAct(A) | Vd(V) | Vq(V) | Fault")
        print("-" * 88)
        for i, s in enumerate(samples[::2]):
            t = i * 0.08
            j_rad = s.get("joint_angle", 0.0)
            j_deg = j_rad * 180.0 / math.pi
            err_deg = (target_rad - j_rad) * 180.0 / math.pi
            m_rad = s.get("mech_angle", 0.0)
            iq = s.get("i_q", 0.0)
            vd = s.get("vd", 0.0)
            vq = s.get("vq", 0.0)
            flt = s.get("fault_code", 0)
            print(f"{t:6.2f}  | {j_deg:15.2f} | {err_deg:13.2f} | {m_rad:14.4f} | {iq:8.3f} | {vd:5.2f} | {vq:5.2f} | 0x{flt:02X}")

        if samples:
            final_j = sum(s.get("joint_angle", 0.0) for s in samples[-10:]) / 10.0
            final_j_deg = final_j * 180.0 / math.pi
            final_err_deg = abs(target_deg - final_j_deg)
            final_iq = sum(s.get("i_q", 0.0) for s in samples[-10:]) / 10.0
            print(f"\nFinal Joint Angle: {final_j_deg:.2f}° (Target: {target_deg:.2f}°, Error: {final_err_deg:.2f}°)")
            print(f"Final Holding Iq:  {final_iq:.3f} A")
            if final_err_deg < 2.0:
                print("✅ RESULT: Position tracking SUCCESS within tolerance!")
            else:
                print("⚠️ RESULT: Position error remains above tolerance.")

if __name__ == "__main__":
    asyncio.run(test_position_move(30.0, 3.5))

import asyncio
import websockets
import json
import requests
import time

API_CMD = "http://localhost:1111/api/command"
WS_URI = "ws://localhost:1111/ws/telemetry"

async def measure_breakaway(direction=1):
    sign_str = "+" if direction > 0 else "-"
    print(f"\n=======================================================")
    print(f"🔬 BREAKAWAY CURRENT TEST: Direction {sign_str}1")
    print(f"=======================================================")

    # Always ensure stopped first
    requests.post(API_CMD, json={"command": "STOP"})
    await asyncio.sleep(0.3)

    async with websockets.connect(WS_URI) as ws:
        # Flush initial frames
        for _ in range(5):
            await ws.recv()

        init = json.loads(await ws.recv())
        start_angle = init.get("mech_angle", 0.0)
        vbus = init.get("v_bus", 0.0)
        print(f"Baseline: VBUS={vbus:.2f}V, Start Mech Angle={start_angle:.4f} rad")

        breakaway_current = None
        moving = False
        step_iq = 0.10 * direction
        max_iq = 1.20 * direction

        print("Ramping Iq: Target(A) | Iq_act(A) | Speed(RPM) | DeltaAngle(rad) | Vd(V) | Vq(V)")
        print("-" * 70)

        # Ramp loop
        while abs(step_iq) <= abs(max_iq):
            cmd_str = f"IQ {step_iq:.2f}"
            requests.post(API_CMD, json={"command": cmd_str})

            # Sample for 120ms at this step
            t_step_end = time.time() + 0.12
            while time.time() < t_step_end:
                msg = await ws.recv()
                d = json.loads(msg)
                act_iq = d.get("i_q", 0.0)
                spd = d.get("speed_rpm", 0.0)
                ang = d.get("mech_angle", 0.0)
                vd = d.get("vd", 0.0)
                vq = d.get("vq", 0.0)

                # Unwrapped delta
                d_ang = ang - start_angle
                if d_ang > 3.14159: d_ang -= 6.28318
                elif d_ang < -3.14159: d_ang += 6.28318

                if not moving and (abs(d_ang) > 0.04 or abs(spd) > 3.0):
                    breakaway_current = step_iq
                    moving = True
                    print(f"  >>> BREAKAWAY DETECTED at commanded Iq = {breakaway_current:+.2f}A! (actual={act_iq:+.2f}A, dAng={d_ang:+.3f} rad, spd={spd:+.1f} RPM)")
                    break
                await asyncio.sleep(0.02)

            print(f"  {step_iq:+6.2f} A    | {act_iq:+7.2f} A | {spd:+8.1f}   | {d_ang:+14.3f}   | {vd:+5.2f} | {vq:+5.2f}")

            if moving:
                # Hold for 400ms to observe rotation
                print("  Holding current for 400ms to measure rotation...")
                t_hold_end = time.time() + 0.40
                while time.time() < t_hold_end:
                    msg = await ws.recv()
                    d = json.loads(msg)
                    spd = d.get("speed_rpm", 0.0)
                    act_iq = d.get("i_q", 0.0)
                    await asyncio.sleep(0.02)
                print(f"  Steady motion observed: spd = {spd:+.1f} RPM at Iq = {act_iq:+.2f}A")
                break

            step_iq += 0.05 * direction

        # Stop
        requests.post(API_CMD, json={"command": "STOP"})
        await asyncio.sleep(0.3)
        return breakaway_current

async def main():
    pos_breakaway = await measure_breakaway(+1)
    await asyncio.sleep(0.5)
    neg_breakaway = await measure_breakaway(-1)

    print("\n=======================================================")
    print("📊 EMPIRICAL BREAKAWAY MEASUREMENT SUMMARY")
    print("=======================================================")
    print(f"Positive Breakaway Current (+): {pos_breakaway if pos_breakaway is not None else '> 1.20A (STALLED)'}")
    print(f"Negative Breakaway Current (-): {neg_breakaway if neg_breakaway is not None else '< -1.20A (STALLED)'}")

if __name__ == "__main__":
    asyncio.run(main())

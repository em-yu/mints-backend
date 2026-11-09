import random
import os
import time
import json
import argparse
import asyncio
from websockets.asyncio.server import serve, broadcast
from websockets.exceptions import ConnectionClosedOK
import websockets
import serial_asyncio
import numpy as np
import traceback


from machine import CoreXYandZ, XYZE
# from controller import SteeringController, QueuedTargetsController
from controllers import Jog, GoToTarget, GoToTargetVelocityExtrude, encode_for_serial

LOOP_PERIOD_S = 0.001
# LOOP_PERIOD_S = 0.0009
# This number is determined by the frame rate in Stepdance. We may want to lower it in order to gain better resolution at low velocities?
MAX_STEPS_PER_PERIOD = 25 # max of 25k steps / seconds => max of 25 steps per ms (loop period)
# MAX_STEPS_PER_PERIOD = 25000 # max of 25k steps / seconds => max of 25 steps per ms (loop period)

KINEMATICS = {cls.__name__: cls for cls in (XYZE, CoreXYandZ)}

def load_machine(filename):
    with open(os.path.join("configs", filename + ".json"), encoding="utf-8") as f:
        data = json.load(f)
    ratios = [num / den for num, den in (a["ratio"] for a in data["axes"])]
    kind = data["kinematics"]
    velocity = data["targetVelocity"] * LOOP_PERIOD_S
    per_axes_vel_limit = np.array([ax["velocityMax"] for ax in data["axes"]]) * LOOP_PERIOD_S
    try:
        cls = KINEMATICS[kind]
    except KeyError:
        raise ValueError(
            f"unknown kinematics {kind!r}; known: {', '.join(KINEMATICS)}"
        ) from None
    machine = cls(*ratios, per_axes_vel_limit)
    # axes = machine.axes_index
    programs = {
        "Jog":   Jog(machine, velocity * 0.5), # allow to jog with more precision
        # "GO_TO": GoToTarget(machine, velocity),
        "GO_TO": GoToTargetVelocityExtrude(machine, velocity),
    }

    return machine, programs

# ---- CLI ----
parser = argparse.ArgumentParser()
parser.add_argument(
    "--no-machine", default=True,
    help="Run without the machine connected (useful for development without machine access)",
    action="store_false", dest="run_machine",
)
parser.add_argument(
    "--arduino-port", default="/dev/cu.usbmodem161560201", help="Arduino port"
)
parser.add_argument(
    "--config", default="potterbot", help="Machine config file"
)
args = parser.parse_args()

# ---- build machine from config
try:
    machine, programs = load_machine(args.config)
except FileNotFoundError:
    parser.error(f"config file not found: {args.config}")
except json.JSONDecodeError as e:
    parser.error(f"{args.config} is not valid JSON: {e}")
except (KeyError, ValueError) as e:
    parser.error(f"{args.config}: {e}")
except TypeError as e:
    parser.error(f"{args.config}: wrong axis count for this kinematics — {e}")

# ---- programs ----
# velocity_mm_per_s_xyz = 0.02
# velocity_xyz = velocity_mm_per_s_xyz * LOOP_PERIOD_S  # mm / loop period (1ms)

# axes = list(range(len(ratios)))
# programs = {
#     "Jog":   Jog(machine, velocity_xyz, axes=axes),
#     "GO_TO": GoToTarget(machine, velocity_xyz, axes=axes),
# }

active_program = None
active_program_ID = None

# parser = argparse.ArgumentParser()
# parser.add_argument(
#      "--no-machine", default=True, help="Run without the machine connected (useful for development without machine access)", action="store_false", dest="run_machine"
# )
# parser.add_argument(
#     "--arduino-port", default="/dev/cu.usbmodem161560201", help="Arduino port"
# )
# parser.add_argument(
#     "--config", default="potterbot.json", help="Machine config file"
# )

# args = parser.parse_args()

start_time = time.time()

websocket_connections = set()


async def stepdance_listener(r : asyncio.StreamReader):
    while True and r is not None:
        # print("stepdance loop")
        next_line = await r.readuntil(b'\n')
        # do something with that input?
        # print(f'{time.time() - start_time}s received: {next_line}')
        # ws_send(next_line)

async def stepdance_send(w : asyncio.StreamWriter, msg : bytes):
    w.write(msg)
    # await w.drain()
    # print(f"{time.time() - start_time} sent {msg}")

def ws_send(msg):
    broadcast(websocket_connections, msg)
    
def ws_update_program_state():
    program_state = {}
    program_state["machine"] = machine.get_position()
    if active_program is not None:
        program_state["program"] = {
            "status": active_program.status.name,
            "action_ID": active_program_ID
        }
    ws_send(json.dumps(
            {
                "type": "UPDATE_MACHINE_STATE",
                "data": program_state
            }
            
        ))

async def ws_handler(websocket):
    global active_program
    global active_program_ID

    print("init websocket connection")
    websocket_connections.add(websocket)
    ws_update_program_state()

    time_send = time.time()
    # ws_send(json.dumps({
    #             "type": "TEST_START",
    #         }))

    while True:
        # print("ws loop")
        try:
            message = await websocket.recv()
        except ConnectionClosedOK:
            print("Connection with UI closed.")
            if active_program is not None:
                active_program.pause()
                active_program = None
            # TODO: maybe put in more "reset" logic, like pretend the machine got homed
            break

        # print("ws rcv:", message)

        m_data = json.loads(message)
        # Commented out debug log for perf
        # print("received:")
        # print(m_data)

        # if m_data["event"] == "START_PROGRAM":
        #     if active_program is not None:
        #         print(f"Starting program {active_program.name}")
        #         active_program.start()

        if m_data["event"] == "TEST_START":
            time_send = time.time()
            ws_send(json.dumps({
                "type": "TEST_START",
            }))
            continue

        if m_data["event"] == "TEST_STOP":
            time_rcv_back = time.time()
            print(f"round trip time = {time_rcv_back - time_send}")
            continue

        if m_data["event"] == "SAVE_APP_DATA":
            app_data = m_data["data"]
            file_name = m_data["fileName"]
            with open(os.path.join("application_data", file_name + ".json"), 'w') as f:
                json.dump(app_data, f)

        if m_data["event"] == "GET_APP_DATA":
            file_name = m_data["fileName"]
            with open(os.path.join("application_data", file_name + ".json"), 'r') as f:
                app_data = json.load(f)
            # send it to the UI
            ws_send(json.dumps({
                "type": "INIT_APP_DATA",
                "data": app_data
            }))


        if m_data["event"] == "PAUSE_PROGRAM":
            if active_program is not None:
                print(f"Pausing program {active_program.name}")
                active_program.pause()


        if m_data["event"] == "SET" and "input_data" in m_data:
            if active_program is not None:
                active_program.receive_input(m_data["input_data"])


        if m_data["event"] == "EXECUTE_PROGRAM":
            if m_data["program_key"] in programs:
                active_program = programs[m_data["program_key"]]

                # print("execute:")
                # print(m_data)

                # set other programs to inactive
                for program_id, program in programs.items():
                    program.deactivate()
                # print(f"Active program: {active_program.name}")
                active_program.start()
                if "init_data" in m_data:
                    active_program.receive_input(m_data["init_data"])
                active_program_ID = m_data["action_ID"]

        # except Exception as e:
        #     print(f"Unexpected message format: {e}")
        #     continue
        

async def wait_fixed_time(prev_exec_time, wait_time):
    while time.perf_counter() < prev_exec_time + wait_time:
        pass

async def main_loop_fixed_time(stepdance_writer, period_s):
    prev_exec_time = time.perf_counter()
    while True:
        await asyncio.create_task(wait_fixed_time(prev_exec_time, period_s))

        # Execute below code every time period_s has elapsed
        # print("running fixed time loop, delta t:", time.perf_counter() - prev_exec_time)
        prev_exec_time = time.perf_counter()

        # Do nothing if no program is selected
        if active_program is None:
            continue

        bytes_delta = active_program.run()
        # Inv kinematics => per stepper motion
        # next_channels_delta_in_period = plotter.inv(dp[0], dp[1], dp[2]) # in steps/loop
        # Encode values as [-128, 127] integers
        # int_delta = np.clip(np.round(128 * next_channels_delta_in_period / MAX_STEPS_PER_PERIOD), -128, 127).astype(int)

        # Send to stepdance through serial
        # only if we are connected to the machine
        if stepdance_writer is not None:
            # bytes_delta = int(int_delta[0]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[1]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[2]).to_bytes(1, byteorder='big', signed=True)
            await stepdance_send(stepdance_writer, bytes_delta)

        # Apply to virtual machine and update UI
        # rounded_delta = int_delta / 128 * MAX_STEPS_PER_PERIOD
        # plotter.move(rounded_delta)
        ws_update_program_state()
        # ws_send(json.dumps(
        #     {
        #         "type": "UPDATE_MACHINE_STATE",
        #         "data":
        #         {
        #             "machine": machine.get_position(),
        #             "program":
        #             {
        #                 "status": active_program.status.name,
        #                 "action_ID": active_program_ID
        #             }
        #         }
        #     }
            
        # ))





async def main():
    if args.run_machine:
        reader, writer = await serial_asyncio.open_serial_connection(url=args.arduino_port, baudrate=115200)

        print(f"Attempted serial connection on port {args.arduino_port}")
        print("Sending handshake ping...")
        print("If this hangs, we are NOT talking to the machine!")
        await stepdance_send(writer, encode_for_serial([0, 0, 0, 0], flag = 0))
        try:
            # Sets a strict 2-second time limit for the block
            next_line = await asyncio.wait_for(reader.readuntil(b'\n'), timeout=5.0)
            if next_line.decode("utf-8").strip() == "HELLO":
                print("Received handshake back from Stepdance!")
            else:
                print("Received wrong response: " + next_line.decode("utf-8"))
                print("Will not be talking to machine!!!")
                reader = None
                writer = None
        except TimeoutError:
            print("The operation timed out and was cancelled!")

    else:
        reader = None
        writer = None

    ws_server = await serve(ws_handler, "localhost", 8001)
    print(ws_server)

    # await ws_server.serve_forever()

    await asyncio.gather(
        asyncio.create_task(ws_server.serve_forever()),
        asyncio.create_task(stepdance_listener(reader)),
        asyncio.create_task(main_loop_fixed_time(writer, LOOP_PERIOD_S))
    )
   

loop = asyncio.get_event_loop()
loop.run_until_complete(main())
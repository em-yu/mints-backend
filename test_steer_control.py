import random
import time
import json
import argparse
import asyncio
from websockets.asyncio.server import serve, broadcast
import websockets
import serial_asyncio
import numpy as np
import traceback


from machine import CoreXYMachine
from controller import SteeringController, QueuedTargetsController

LOOP_PERIOD_S = 0.001
# This number is determined by the frame rate in Stepdance. We may want to lower it in order to gain better resolution at low velocities?
MAX_STEPS_PER_PERIOD = 25 # max of 25k steps / seconds => max of 25 steps per ms (loop period)
# MAX_STEPS_PER_PERIOD = 25000 # max of 25k steps / seconds => max of 25 steps per ms (loop period)

# pocket plotter: 40mm = 3200 steps (1/16 microstepping)

# machine_error = 40/3200 # = 0.0125mm

plotter = CoreXYMachine(
    40/3200,
    40/3200,
    1/50,
    0, 
    0, 
    0, 
    100, 
    60, 
    10)

velocity_mm_per_s = 20
transition_time_s = 0.1
nb_transition_frames = int(transition_time_s / LOOP_PERIOD_S)
velocity = velocity_mm_per_s * LOOP_PERIOD_S # mm / loop period (1ms)
velocity_z = 10 * LOOP_PERIOD_S
# velocity = velocity_mm_per_s
controllers = {}
controllers["steering"] = SteeringController(plotter, velocity, nb_transition_frames=nb_transition_frames, axes=[0, 1])
controllers["queued_targets"] = QueuedTargetsController(plotter, velocity, axes=[0, 1])
controllers["z"] = QueuedTargetsController(plotter, velocity_z, axes=[2])
controller = controllers["queued_targets"] # default controller
# MAX_PER_FRAME_DELTA = 10


parser = argparse.ArgumentParser()
parser.add_argument(
    "--arduino-port", default="COM4", help="Arduino port"
)

args = parser.parse_args()

start_time = time.time()

websocket_connections = set()


async def stepdance_receive_next_line(r : asyncio.StreamReader):
    # while True:
        # by = await r.read(1)
        # print(by)
    # first_byte = await r.read(1)
    # print("first byte", first_byte)
    msg = await r.readuntil(b'\n')
    # print(f"received: {msg}")

    return msg

async def stepdance_listener(r : asyncio.StreamReader):
    while True:
        # print("stepdance loop")
        next_line = await stepdance_receive_next_line(r)
        # do something with that input?
        # print(f'{time.time() - start_time}s received: {next_line}')
        # ws_send(next_line)

async def stepdance_send(w : asyncio.StreamWriter, msg : bytes):
    w.write(msg)
    # await w.drain()
    # print(f"{time.time() - start_time} sent {msg}")

def ws_send(msg):
    broadcast(websocket_connections, msg)
    

async def ws_handler(websocket):
    print("run ws_handler")
    websocket_connections.add(websocket)
    while True:
        # print("ws loop")
        message = await websocket.recv()
        # print("ws rcv:", message)

        m_data = json.loads(message)

        if "controller_id" in m_data and m_data["controller_id"] in controllers:
            print(f"set controller: {m_data['controller_id']}")
            controller = controllers[m_data["controller_id"]]

        if "target" in m_data:
            steer_target = np.array(m_data["target"])
            controller.input(steer_target)
            # print(steer_target)

        if "target_Z" in m_data:
            controllers["z"].input(np.array([m_data["target_Z"]]))
            # print(f"set Z = {m_data['target_Z']}")
        
        if "velocity" in m_data:
            controller.set_velocity(m_data["velocity"] * LOOP_PERIOD_S) # velocity comes in as mm/s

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
        prev_exec_time = time.perf_counter()

        # Execute below code every time period_s has elapsed
        # print("running fixed time loop, time:", time.perf_counter())


        next_displacement_XY = controller.run() # in mm/loop
        next_displacement_Z = controllers["z"].run().item()
        next_channels_delta_in_period = plotter.inv(next_displacement_XY[0], next_displacement_XY[1], next_displacement_Z) # in steps/loop
        # next_channels_delta_in_period = next_channels_delta * LOOP_PERIOD_S # in steps/loop


        # Apply to physical machine
        # - Transform values to [-128, 127] integers
        int_delta = np.clip(np.round(128 * next_channels_delta_in_period / MAX_STEPS_PER_PERIOD), -128, 127).astype(int)
        # int_delta = np.round(np.clip(next_channels_delta, -128, 127)).astype(int)
        # print(f"raw delta: {next_channels_delta_in_period}, int delta: {int_delta}")

        # - Send to stepdance through serial
        bytes_delta = int(int_delta[0]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[1]).to_bytes(1, byteorder='big', signed=True) + int(int_delta[2]).to_bytes(1, byteorder='big', signed=True)
        await stepdance_send(stepdance_writer, bytes_delta)

        # Apply to virtual machine and update UI
        rounded_delta = int_delta / 128 * MAX_STEPS_PER_PERIOD
        plotter.move(rounded_delta)
        # plotter.move(next_channels_delta)
        ws_send(json.dumps({"X": plotter.end_effector_pos[0], "Y": plotter.end_effector_pos[1], "Z": plotter.end_effector_pos[2]}))





async def main():
    reader, writer = await serial_asyncio.open_serial_connection(url=args.arduino_port, baudrate=115200)

    ws_server = await serve(ws_handler, "localhost", 8001)
    # print(ws_server)

    # await ws_server.serve_forever()

    await asyncio.gather(
        asyncio.create_task(ws_server.serve_forever()),
        asyncio.create_task(stepdance_listener(reader)),
        asyncio.create_task(main_loop_fixed_time(writer, LOOP_PERIOD_S))
        # asyncio.create_task(main_loop_fixed_time(writer, 0.1))
    )


async def open_connection(port):
    reader, writer = await serial_asyncio.open_serial_connection(url=port, baudrate=115200)
    return reader, writer
   

async def monitor_serial(reader : asyncio.StreamReader):
    # Read input data from stepdance
    receive_coroutine = stepdance_receive_next_line(reader)
    rcv_task = asyncio.create_task(receive_coroutine)

    await rcv_task

loop = asyncio.get_event_loop()
loop.run_until_complete(main())

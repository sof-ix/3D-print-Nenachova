
# Welding Control system
#
# Copyright (C) 2024  Jaburov Matvej && Nenachova Sofya

import logging
import threading
import os
import serial.tools.list_ports
import serial
import time
import json
import struct

coord_cfg = struct.pack("<fIf", 0.5, 0, 0.7)
speed_cfg = struct.pack("<fIf", -0.1, 200, 0.6)
flow_cfg = struct.pack("<fIf", 1, 200, 0.7)

class Connection(object):
    AvaliablePorts = []
    Baudrate = 115200
    Device = serial.Serial()
    def Avaliable(self):
        try:
            return self.Device.in_waiting
        except Exception as e:
            return 0
    def CheckOut(self):
        self.AvaliablePorts.clear()
        for port in serial.tools.list_ports.comports():
                if port.pid != None:
                    self.AvaliablePorts.append((port.name, port.description))
    def ConnectTo(self, Port:str):
        if(len(self.AvaliablePorts) == 0):
            return 0
        try:
            if(self.Device.is_open):
                self.Device.close()
            self.Device.baudrate = self.Baudrate
            self.Device.port = Port
            self.Device.open()
        except Exception as e:
            return 0
        return 1
    def Disconnect(self):
        try:
            self.Device.close()
        except Exception as e:
            return 0
        return 1

REPORT_TIME = 1.0


class KnobSlave:
    def __init__(self, config):
        self.Serial = Connection()
        self.Serial.Baudrate = 115200
        self.Config = {}
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode_move = self.printer.lookup_object("gcode_move")
        self.gcode = self.printer.lookup_object("gcode")
        self.server = self.printer.lookup_object("webhooks")
        self.sample_timer = self.reactor.register_timer(self.poll_serial)
        self.printer.register_event_handler('klippy:connect', self.handle_connect)
        self.not_working = True

        self.coords = {"x": 0, "y": 0, "z": 0}
        self.curr_param_coords = "x"
        self.params = {"s": 100, "f":100}
        self.curr_param = "s"
        self.curr = "x"


    def set_coord_cfg(self):
        self.Serial.Device.write(struct.pack("<B", 11))
        self.Serial.Device.read(1)
        self.Serial.Device.write(struct.pack("<B", 6))
        self.Serial.Device.write(coord_cfg)
        self.Serial.Device.read(1)
        self.set_auto_pos(self.coords[self.curr_param_coords])
    def set_speed_cfg(self):
        self.Serial.Device.write(struct.pack("<B", 10))
        self.Serial.Device.read(1)
        self.Serial.Device.write(struct.pack("<B", 6))
        self.Serial.Device.write(speed_cfg)
        self.Serial.Device.read(1)
        self.set_auto_pos(self.params[self.curr_param] - 1)
    def set_flow_cfg(self):
        self.Serial.Device.write(struct.pack("<B", 10))
        self.Serial.Device.read(1)
        self.Serial.Device.write(struct.pack("<B", 6))
        self.Serial.Device.write(flow_cfg)
        self.Serial.Device.read(1)
        self.set_auto_pos(self.params[self.curr_param] - 1)

    def set_manual_pos(self, pos:int):
        self.Serial.Device.write(struct.pack("<B", 8))
        self.Serial.Device.read(1)
        self.Serial.Device.write(struct.pack("<B", 12))
        self.Serial.Device.write(struct.pack("<i", pos))
        self.Serial.Device.read(1)

    def set_auto_pos(self, pos:int):
        self.Serial.Device.write(struct.pack("<B", 9))
        self.Serial.Device.read(1)
        self.Serial.Device.write(struct.pack("<B", 12))
        self.Serial.Device.write(struct.pack("<i", pos))
        self.Serial.Device.read(1)

    def handle_connect(self):
        self.reactor.update_timer(self.sample_timer, self.reactor.NOW)        
        
    def update(self):
        self.not_working = False
        self.work()
        self.not_working = True
    
    def poll_serial(self, eventtime):
        if self.not_working:
            thread = threading.Thread(target=self.update)
            thread.start()
        measured_time = self.reactor.monotonic()
        return measured_time + REPORT_TIME


    def work(self):
        try:
            self.t = time.time()
            self.Serial.CheckOut()
            if not self.Serial.AvaliablePorts:
                return
            self.gcode.respond_info(f'Avaliable ports: {self.Serial.AvaliablePorts}')

            if self.Serial.AvaliablePorts:
                self.gcode.respond_info(f"Connection: {self.Serial.ConnectTo(f'/dev/{self.Serial.AvaliablePorts[0][0]}')}")
                self.Serial.Device.write(struct.pack("<B", 4))
                self.Serial.Device.read(1)
                self.Serial.Device.write(struct.pack("<B", 1))
                self.Serial.Device.read(1)
                self.curr = self.curr_param_coords
                self.set_coord_cfg()
                while(1):
                    self.Serial.Device.write(struct.pack("<B", 200))
                    rez = struct.unpack("<iBBB", self.Serial.Device.read(7))
                    if(rez[1] == 1):
                        if (self.curr in self.coords.keys()):
                            if self.curr_param_coords == "x":
                                self.curr_param_coords = "y"
                            elif self.curr_param_coords == "y":
                                self.curr_param_coords = "z"
                            elif self.curr_param_coords == "z":
                                self.curr_param_coords = "x"
                        self.curr = self.curr_param_coords
                        if self.curr == "x":
                            self.coords[self.curr] = int(self.printer.lookup_object('toolhead').get_position()[0])
                        if self.curr == "y":
                            self.coords[self.curr] = int(self.printer.lookup_object('toolhead').get_position()[1])
                        if self.curr == "z":
                            self.coords[self.curr] = int(self.printer.lookup_object('toolhead').get_position()[2])
                        self.set_coord_cfg()
                        continue
                    elif(rez[2] == 1):
                        if self.curr in self.params.keys():
                            if self.curr_param == "s":
                                self.curr_param = "f"
                            elif self.curr_param == "f":
                                self.curr_param = "s"
                        self.curr = self.curr_param
                        if self.curr_param == "s":
                            self.params["s"] = int(self.gcode_move.speed_factor * 6000)
                            self.set_speed_cfg()
                        if self.curr_param == "f":
                            self.params["f"] = int(self.gcode_move.extrude_factor * 100)
                            self.set_flow_cfg()
                        continue

                    
                    pos = self.printer.lookup_object('toolhead').get_position()
                    flow = int(self.gcode_move.extrude_factor * 100)
                    speed = int(self.gcode_move.speed_factor * 6000)
                    
                    if self.curr == "x":
                       if self.coords["x"] != int(pos[0]):
                            self.set_manual_pos(int(pos[0]))
                            self.coords["x"] = int(pos[0])
                            continue
                    if self.curr == "y":
                        if self.coords["y"] != int(pos[1]):
                            self.set_manual_pos(int(pos[1]))
                            self.coords["y"] = int(pos[1])
                            continue
                    if self.curr == "z":
                        if self.coords["z"] != int(pos[2]):
                            self.set_manual_pos(int(pos[2]))
                            self.coords["z"] = int(pos[2])
                            continue
                    if time.time() - self.t > 1:
                        self.t = time.time()
                        if self.curr == "s":
                            if self.params["s"] != speed:
                                self.set_manual_pos(speed - 1)
                                self.params["s"] = speed
                                continue
                        if self.curr == "f":
                            if self.params["f"] != flow:
                                self.set_manual_pos(flow - 1)
                                self.params["f"] = flow
                                continue

                    if rez[3] == 1:
                        self.Serial.Device.write(struct.pack("<B", 9))
                        self.Serial.Device.read(1)
                        if self.curr == "x" and self.coords["x"] != rez[0]:
                            self.coords["x"] = rez[0]
                            self.gcode.run_script_from_command(f'SET_KINEMATIC_POSITION X={rez[0]}')
                        if self.curr == "y" and self.coords["y"] != rez[0]:
                            self.coords["y"] = rez[0]
                            self.gcode.run_script_from_command(f'SET_KINEMATIC_POSITION Y={rez[0]}')
                        if self.curr == "z" and self.coords["z"] != rez[0]:
                            self.coords["z"] = rez[0]
                            self.gcode.run_script_from_command(f'SET_KINEMATIC_POSITION Z={rez[0]}')
                        if self.curr == "s" and self.params["s"] != rez[0] + 1:
                            self.params["s"] = rez[0] + 1
                            self.gcode.run_script_from_command(f'M220 S{rez[0] + 1}')
                        if self.curr == "f" and self.params["f"] != rez[0] + 1:
                            self.params["f"] = rez[0] + 1
                            self.gcode.run_script_from_command(f'M221 S{rez[0] + 1}')
                    
                        
        except Exception as e:
            self.gcode.respond_info(f'In work: {e}')



def load_config(config):
    return KnobSlave(config)
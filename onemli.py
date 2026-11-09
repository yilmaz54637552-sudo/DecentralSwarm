import sys 
import time 
import json 
import threading 
import math 
import zmq 
import numpy 
from scipy.optimize import linear_sum_assigment
from dronekit import connect , VehicleMode , LocationGlobalRelative 
from pymavlink import mavutil 

NODES = {
         "1":{"sitl":"tcp:127.0.0.1:8100","pub": 5555, "subs":[5556,5557,5558]},
         "2":{"sitl":"tcp:127.0.0.1:8200","pub": 5556, "subs":[5555,5557,5558]},
         "3":{"sitl":"tcp:127.0.0.1:8300","pub": 5557, "subs":[5555,5556,5558]},
         "4":{"sitl":"tcp:127.0.0.1:8400","pub": 5558, "subs":[5555,5556,5557]}
        }

EXPECTED_SWARM_SIZE = 4 #kalkis icin beklenen iha sayısı 
TARGET_ALTITUDE = 15 #droneların kalkacagi yukseklik 

STATE_LEVELS = {
            "INIT": 0,
            "WATING_SWARM" : 1,
            "ARMED": 2,
            "TAKEOFF":3,
            "AIRBORNE":4,
            "MISSION":5,
            "RTL":6
                }

class Drone:
    def __init__(self,drone_id):
        
        self.drone_id = str(drone_id)

        if self.drone_id not in NODES:
            raise ValueError(f"NODES icinde '{self.drone_id}' id'li tanim yok")

        self.config = NODES[self.drone_id]
        self.connection_string = self.config["sitl"]
        self.pub_port = self.config["pub"]
        self.sub_ports = self.config["subs"]
        self.vehicle = None
        self.state = "INIT" 

        # formasyon cesitleri 
        self.squareFormation = False 
        self.diamondFormation = False 
        self.LineFormation = False 
        self.vFormation = False 

        self.formation_type = "auto" # auto , square , triangle , line , v 
        self.formation_spacing = 5.0 # ihalar arasi mesafe 
        self.formation_heading = 0.0 # formasyon acisi (0°: Kare, 45°: Baklava) mesela 
        self.active_formation_name = "KARE" #aktif formasyon türü 

        #hedef hızımız 
        self.target_speed_mps = 2.0 

        #consensus kazanci 
        self.consensus_gain = 0.05 #komsuluk uzlasim katsayisi (kc)
        self.consensus_max_corr = 0.4 # maksimum izin verilen consensus sapması (metre)
        
        # Kendi dronumuzu da activeDrones icine ekliyoruz 

        self.activeDrones = {
            self.drone_id:{
                "lat":0.0,
                "lon":0.0,
                "alt":0.0,
                "state":self.state,
                "state_level":STATE_LEVELS[self.state],
                "last_seen":time.time,
                }
            }
        self.lock = threading.Lock()
        self.hearbeat_timeout = 3.0

        #zeromq kurulumu 
        self.context = zmq.Context()
        self.pub_socket = self.context.socket(zmq.PUB)
        self.pub_socket.bind(f"tcp://127.0.0.1:{self.pub_port}")

        self.sub_socket = self.context.socket(zmq.PUB)

        for sub_port in self.sub_ports:
            self.sub_socket.connect(f"tcp:127.0.0.1.{self.sub_ports}")

        self.sub_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        



        
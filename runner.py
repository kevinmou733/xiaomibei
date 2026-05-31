#!/usr/bin/env python3
import lcm
import time
from threading import Thread, Lock
from lcmt.robot_control_cmd_lcmt import robot_control_cmd_lcmt

class Cyberdog_Runner:
    def __init__(self):
        # 建立LCM通讯
        self.lc_s = lcm.LCM("udpm://239.255.76.67:7671?ttl=255")
        self.cmd_msg = robot_control_cmd_lcmt()
        self.runing = True
        self.send_lock = Lock()
        self.delay_cnt = 0
        self.send_thread = Thread(target=self.send_publish)
        self.send_thread.start()

    def send_publish(self):
        # 持续高频发送指令
        while self.runing:
            self.send_lock.acquire()
            if self.delay_cnt > 20: 
                self.lc_s.publish("robot_control_cmd", self.cmd_msg.encode())
                self.delay_cnt = 0
            self.delay_cnt += 1
            self.send_lock.release()
            time.sleep(0.005) # 5ms循环

    def send_cmd(self, msg):
        self.send_lock.acquire()
        self.delay_cnt = 50
        self.cmd_msg = msg
        self.send_lock.release()

    def stop(self):
        self.runing = False
        self.send_thread.join()
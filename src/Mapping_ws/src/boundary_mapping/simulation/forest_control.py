#!/usr/bin/env python3
"""仅向森林仿真器发送机体系速度，松键或窗口失焦时停止。"""
import math
import time
import tkinter as tk

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Panel:
    def __init__(self, root):
        self.root = root
        self.held = set()
        self.releases = {}
        self.latest = None
        self.pub = rospy.Publisher('/forest_sim/cmd_vel', Twist, queue_size=1)
        self.sub = rospy.Subscriber('/forest_sim/odom', Odometry, self.observe, queue_size=1)
        root.title("MARSIM  |  Forest control")
        root.configure(bg='#142334', padx=14, pady=12)
        root.attributes('-topmost', True)
        root.resizable(False, False)
        root.geometry('+25+65')
        self.status = tk.Label(root, text='Waiting for MARSIM', width=34, anchor='w',
                               font=('DejaVu Sans Mono', 11), fg='#80dfce', bg='#142334')
        self.status.grid(row=0, column=0, columnspan=3, pady=(0, 10))
        self.buttons = {}
        for i, (key, label) in enumerate([('q', 'Yaw left'), ('w', 'Forward'), ('e', 'Yaw right'),
                                           ('a', 'Left'), ('s', 'Back'), ('d', 'Right'),
                                           ('r', 'Up'), ('space', 'Stop'), ('f', 'Down')]):
            b = tk.Label(root, text=('SPACE' if key == 'space' else key.upper())+'\n'+label,
                         width=11, height=3, bg='#30465e', fg='white', font=('DejaVu Sans', 10))
            b.grid(row=i//3+1, column=i%3, padx=2, pady=2)
            b.bind('<ButtonPress-1>', lambda _, k=key: self.mouse(k))
            b.bind('<ButtonRelease-1>', lambda _: self.stop())
            self.buttons[key] = b
        self.speed = tk.Scale(root, from_=0.5, to=4, resolution=0.5, orient=tk.HORIZONTAL,
                              label='Speed (m/s)', bg='#142334', fg='white', highlightthickness=0,
                              troughcolor='#30465e', activebackground='#80dfce')
        self.speed.set(2)
        self.speed.grid(row=4, column=0, columnspan=3, sticky='ew', pady=6)
        tk.Label(root, text='Hold a key or button to move', fg='#d4e5f0', bg='#142334').grid(
            row=5, column=0, columnspan=3)
        root.bind('<KeyPress>', lambda event: self.press(event.keysym.lower()))
        root.bind('<KeyRelease>', lambda event: self.release(event.keysym.lower()))
        root.bind('<FocusOut>', lambda _: self.stop())
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.tick)

    def observe(self, odom):
        p = odom.pose.pose.position
        self.latest = time.monotonic(), f'X {p.x:6.2f}  Y {p.y:6.2f}  Z {p.z:5.2f}'

    def mouse(self, key):
        self.root.focus_set()
        self.press(key)

    def press(self, key):
        if key not in self.buttons:
            return
        if key in self.releases:
            self.root.after_cancel(self.releases.pop(key))
        self.held.add(key)
        self.buttons[key].configure(bg='#167969' if key != 'space' else '#b45135')
        if key == 'space':
            self.pub.publish(Twist())

    def release(self, key):
        # X11 长按时会交替发送释放和按下。等当前事件队列处理完再确认释放。
        if key in self.held and key not in self.releases:
            self.releases[key] = self.root.after_idle(self.discard, key)

    def discard(self, key):
        self.releases.pop(key, None)
        self.held.discard(key)
        self.buttons[key].configure(bg='#30465e')
        if not self.held and not rospy.is_shutdown():
            self.pub.publish(Twist())

    def stop(self):
        for timer in self.releases.values():
            self.root.after_cancel(timer)
        self.releases.clear()
        for key in list(self.held):
            self.discard(key)
        if not rospy.is_shutdown():
            self.pub.publish(Twist())

    def close(self):
        self.stop()
        self.root.destroy()

    def tick(self):
        if rospy.is_shutdown():
            self.root.destroy()
            return
        if self.latest:
            stamp, position = self.latest
            self.status.configure(text=position if time.monotonic()-stamp < 1 else 'No odometry')
        if self.held:
            msg = Twist()
            if 'space' not in self.held:
                def axis(pos, neg):
                    return (pos in self.held) - (neg in self.held)
                x, y = axis('w', 's'), axis('a', 'd')
                speed = self.speed.get()/max(1, math.hypot(x, y))
                msg.linear.x, msg.linear.y = speed*x, speed*y
                msg.linear.z = min(1.0, self.speed.get())*axis('r', 'f')
                msg.angular.z = math.radians(60)*axis('q', 'e')
            self.pub.publish(msg)
        self.root.after(50, self.tick)


if __name__ == '__main__':
    rospy.init_node('forest_control')
    window = tk.Tk()
    Panel(window)
    window.mainloop()

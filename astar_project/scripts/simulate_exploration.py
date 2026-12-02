#!/usr/bin/env python3
"""Offline partial-observation exploration simulator; no hardware/network access."""
import argparse
import base64
import json
import math
from mbot_explore import Snapshot, select, ray_cells

MAZES = {
    'branches': [
        '#####################',
        '#...................#',
        '#...................#',
        '#....#####..........#',
        '#....#####..........#',
        '#...................#',
        '#............###....#',
        '#............###....#',
        '#...................#',
        '#...................#',
        '#####################'],
    'loop': [
        '#####################',
        '#...................#',
        '#...................#',
        '#...................#',
        '#...................#',
        '#....###########....#',
        '#....###########....#',
        '#....###########....#',
        '#...................#',
        '#...................#',
        '#...................#',
        '#...................#',
        '#####################']}


class Simulator:
    def __init__(self, name='branches', sensor_range=0.8, radius=0.04):
        maze = MAZES[name]
        self.width, self.height = len(maze[0]), len(maze)
        self.truth = bytes(127 if c == '#' else 255 for row in maze for c in row)
        self.observed = bytearray(len(self.truth))
        self.position = 2*self.width+2
        self.resolution, self.range, self.radius = 0.1, sensor_range, radius
        self.tick, self.distance = 0, 0

    def scan(self):
        for n in range(720):
            for i in ray_cells(self.position % self.width, self.position // self.width,
                               n*2*math.pi/720, self.range/self.resolution,
                               self.width, self.height):
                self.observed[i] = self.truth[i]
                if self.truth[i] == 127: break
        self.tick += 1

    def snapshot(self):
        return Snapshot({'width':self.width,'height':self.height,'num_cells':len(self.truth),
                         'meters_per_cell':self.resolution,'origin_x':0,'origin_y':0,
                         'cells':base64.b64encode(self.observed).decode(),'utime':self.tick},
                        {'x':(self.position % self.width+0.5)*self.resolution,
                         'y':(self.position // self.width+0.5)*self.resolution,
                         'theta':0,'utime':self.tick}, self.radius)

    def run(self, strategy='gain', max_steps=1000):
        self.scan()
        for step in range(max_steps):
            snapshot = self.snapshot()
            decision = select(snapshot, self.range, strategy)
            if decision['status'] != 'target':
                total = sum(v == 255 for v in self.truth)
                known = sum(v == 255 for v in self.observed)
                return {'maze_free_coverage':known/total, 'distance_m':self.distance,
                        'steps':step,'status':decision['status'], 'strategy':strategy}
            for i in decision['route'][1:3]:
                if self.truth[i] != 255 or not snapshot.grid.free[i]:
                    raise AssertionError('collision or unknown motion')
                self.position = i
                self.distance += self.resolution
                self.scan()
        return {'status':'timeout','strategy':strategy}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--maze', choices=MAZES, default='branches')
    p.add_argument('--strategy', choices=('gain','nearest','both'), default='both')
    args = p.parse_args()
    for strategy in ('gain','nearest') if args.strategy == 'both' else (args.strategy,):
        print(json.dumps({'maze':args.maze, **Simulator(args.maze).run(strategy)}))


if __name__ == '__main__': main()

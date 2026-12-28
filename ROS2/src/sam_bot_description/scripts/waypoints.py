import math
import yaml


class Waypoints:
    def __init__(self, path):
        with open(path) as f:
            d = yaml.safe_load(f) or {}
        self.floors = {int(k): v for k, v in d.get('floors', {}).items()}
        # elevators: {name: {floor_int: {'arrive': {...}}}}
        self.elevators = {
            e: {int(fl): v for fl, v in floors.items()}
            for e, floors in d.get('elevators', {}).items()
        }
        self.wp = d.get('waypoints', {})

    def floor_of(self, name):
        return int(self.wp[name]['floor'])

    def map_of(self, floor):
        return self.floors[floor]['map']

    def _elevator(self, f_from, f_to, xy):
        ok = [e for e, v in self.elevators.items() if f_from in v and f_to in v]
        if not ok:
            raise ValueError(f'no elevator serves floors {f_from} and {f_to}')
        if xy is None:
            return ok[0]

        def dist(e):
            a = self.elevators[e][f_from]['arrive']
            return math.hypot(a['x'] - xy[0], a['y'] - xy[1])
        return min(ok, key=dist)

    def plan(self, cur_floor, cur_xy, dest):
        """Returns a list of legs: {'type': 'nav'|'switch', ...}.
        cur_xy is the robot's (x, y) in the current floor's map, or None."""
        if dest not in self.wp:
            raise KeyError(f'unknown waypoint "{dest}"')
        w = self.wp[dest]
        legs = []
        if int(w['floor']) != cur_floor:
            e = self._elevator(cur_floor, int(w['floor']), cur_xy)
            ap = self.elevators[e][cur_floor]['arrive']
            ar = self.elevators[e][int(w['floor'])]['arrive']
            legs.append({'type': 'nav', 'floor': cur_floor,
                         'label': f'elevator {e}', **ap})
            legs.append({'type': 'switch', 'elevator': e, 'from': cur_floor,
                         'to': int(w['floor']),
                         'map': self.floors.get(int(w['floor']), {}).get('map'), **ar})
        legs.append({'type': 'nav', 'floor': int(w['floor']), 'label': dest,
                     'x': w['x'], 'y': w['y'], 'yaw': w.get('yaw', 0.0)})
        return legs

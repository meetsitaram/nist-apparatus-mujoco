"""Task state of the NIST apparatus scene (nist_apparatus.xml), stepped next to the physics.

    m = mujoco.MjModel.from_xml_path('nist_apparatus.xml'); d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)            # 'start': socket bulbs loose
    tasks = Tasks(m)
    while ...:
        mujoco.mj_step(m, d)
        state = tasks.update(d)                     # latch, button lights, task flags

Rules (Humanoid-Conference-Competition-Rules.pdf): keypad buttons light when pressed sufficiently (here each
press toggles a button green / off, user 2026-12-18); the door handle must
be turned before the door opens, and it closes on its springs; bulbs are tightened; the can is crushed by pulling the
lever down.
"""
from __future__ import annotations

import math

import mujoco
import numpy as np

KEY_PRESS, THREAD, CRUSH_RANGE, BULB_TURNS = 0.003, 0.0025, 1.6, 2.0   # m, m per turn, rad, turns
LOOSE_BITS = (16, 1 | 2 | 4 | 8 | 16)   # contype / conaffinity bits of a loose bulb
STATIC = (4, 1 | 2)                     # contype / conaffinity of the static apparatus

LATCH = 0.5                 # rad: the lever turned this far frees the door
CLOSED = math.radians(2)    # rad: the door this close to the frame (with the lever up) latches again
TIGHT = 0.1                 # turns from fully in: a bulb this close counts as tightened
CRUSHED = 0.9               # fraction of the lever travel that crushes the can
ENGAGE_DIST = 0.008        # m: a free bulb's base this close to an empty holder's mouth ...
ENGAGE_ANGLE = math.radians(20)   # ... and its axis this close to the holder's: the thread catches
GUIDE = 0.04               # m: within this of an empty holder's mouth a free bulb passes the socket (guided in)
REARM = 0.02               # m: a bulb just twisted out must leave the mouth this far before it can catch again
ON = np.array([0.15, 0.9, 0.25, 1.0])     # a task button toggled on (user, 2026-12-18: press once -> green, again -> off)
UNLIT_STICKER = np.array([0.86, 0.86, 0.85, 1.0])   # the key's sticker when off: a shade below the lit glow
WHITE = np.array([1.0, 1.0, 1.0, 1.0])    # a keypad key toggled on: it glows white like the real ones (user, 2026-12-19)
LIT, DARK = np.array([1.0, 0.75, 0.1, 1.0]), np.array([1.0, 1.0, 1.0, 1.0])   # digit tile tint: lit / unlit


class Tasks:
    def __init__(self, m: mujoco.MjModel):
        self.m = m
        j = lambda n: m.jnt_qposadr[m.joint(n).id]
        self.keys = [(m.joint(i).name, m.jnt_qposadr[i], m.geom(m.joint(i).name + '_light').id)
                     for i in range(m.njnt) if m.joint(i).name.startswith(('key_', 'btn_'))]
        # threaded holders and their loose twins (built by scene_nist.py)
        self.static_bit = STATIC[0]
        geoms = lambda b: [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
        self.holders = []
        for i in range(m.njnt):
            n = m.joint(i).name
            if n.endswith('_out') and n.startswith(('bulbw_', 'bulbf_', 'bulbt_')):
                h = n[:-4]
                b = m.body(h).id
                self.holders.append(dict(name=h, body=b, out=j(h + '_out'), turn=j(h + '_turn'),
                                         dof=(m.jnt_dofadr[m.joint(h + '_out').id], m.jnt_dofadr[m.joint(h + '_turn').id]),
                                         axis=np.array(m.numeric(h + '_axis').data), full=True, armed=True,
                                         geoms=[(g, m.geom_rgba[g, 3], m.geom_contype[g], m.geom_conaffinity[g])
                                                for g in geoms(b)]))
        self.twins = {}             # loose twin body id -> dict(name, free qpos adr, geoms, parked)
        for h in self.holders:
            t = m.body(h['name'] + '_loose').id
            jl = m.joint(h['name'] + '_loose')
            self.twins[t] = dict(holder=h['name'], adr=m.jnt_qposadr[jl.id], dof=m.jnt_dofadr[jl.id], parked=True,
                                 park=None, axis=h['axis'], geoms=[g for g in geoms(t) if m.geom_group[g] == 3])
        self.cooldown = {}          # twin id -> holder mouth it just left (no re-catch until REARM away)
        self.out_max = THREAD * BULB_TURNS
        self.events = []            # ('out', holder, twin) / ('in', holder, twin), for scripts that hold a bulb
        self.door, self.handle, self.lever = j('door'), j('door_handle'), j('crusher_lever')
        # tote task: slide the tote past the tape and back (the whole tote past the line counts)
        self.tote = m.body('tote').id
        self.tape_x = float(m.numeric('tote_tape_x').data[0])
        self.tote_half = float(m.numeric('tote_half_x').data[0])
        self.tote_side, self.tote_crossings = None, 0
        # keys and buttons: their white caps turn green with the light tile
        self.caps = {k: [(g, m.geom_rgba[g].copy()) for g in range(m.ngeom)
                         if m.geom_bodyid[g] == m.joint(k).bodyid and m.geom_group[g] == 2 and m.geom_rgba[g][:3].mean() > 0.8
                         and not m.geom(g).name.endswith('_light')] for k, _, _ in self.keys}
        self.halo = {k: m.geom(k + '_glow').id for k, _, _ in self.keys if k.startswith('key_')}
        self.glow = m.material('key_glow').id
        self.mat0 = {g: int(m.geom_matid[g]) for k, _, g in self.keys}
        self.mat0.update({cg: int(m.geom_matid[cg]) for v in self.caps.values() for cg, _ in v})
        self.digit_mat = {k: int(m.geom_matid[g]) for k, _, g in self.keys if k.startswith('key_')}
        self.digit_glow = {k: m.material(m.material(self.digit_mat[k]).name + '_glow').id for k in self.digit_mat}
        self.latch = m.equality('door_latch').id
        self.pressed = []           # keypad button presses in order (a press = crossing KEY_PRESS)
        self.buttons = []           # button-task presses in order (wall and floor boards)
        self._down = {k: False for k, _, _ in self.keys}
        self.on = {k: False for k, _, _ in self.keys}
        self.door_opened = self.door_closed_after = self.crushed = False

    def update(self, d: mujoco.MjData) -> dict:
        m = self.m
        for name, a, g in self.keys:
            down = d.qpos[a] > KEY_PRESS
            if down and not self._down[name]:
                (self.pressed if name.startswith('key_') else self.buttons).append(name)
                self.on[name] = not self.on[name]                       # toggle on each press
            self._down[name] = down
            if name.startswith('key_'):                                 # keypad: the key lights up white (emissive)
                lit = self.on[name]
                m.geom_matid[g] = self.digit_glow[name] if lit else self.digit_mat[name]
                m.geom_rgba[g] = WHITE if lit else UNLIT_STICKER
                m.geom_rgba[self.halo[name], 3] = 1.0 if lit else 0.0
                continue
            lit = self.on[name]                                         # task buttons: light up white like the keypad
            m.geom_matid[g] = self.glow if lit else self.mat0[g]        # (user, 2026-12-19: no green lights)
            m.geom_rgba[g] = WHITE if lit else UNLIT_STICKER
            for cg, rgba in self.caps[name]:
                m.geom_matid[cg] = self.glow if lit else self.mat0[cg]
                m.geom_rgba[cg] = WHITE if lit else rgba * np.array([0.9, 0.9, 0.9, 1.0])
        lever_down = d.qpos[self.handle] > LATCH
        if d.eq_active[self.latch] and lever_down:
            d.eq_active[self.latch] = 0
        elif not d.eq_active[self.latch] and not lever_down and abs(d.qpos[self.door]) < CLOSED:
            d.eq_active[self.latch] = 1
            if self.door_opened:
                self.door_closed_after = True
        if abs(d.qpos[self.door]) > math.radians(60):
            self.door_opened = True
        if d.qpos[self.lever] > CRUSHED * CRUSH_RANGE and not self.crushed:
            self.crushed = True
            self._squash(d)
        self._threads(d)
        tx = d.xpos[self.tote][0] - self.tape_x
        side = 'left' if tx > self.tote_half else 'right' if tx < -self.tote_half else None   # robot's left = +x
        if side and side != self.tote_side:
            if self.tote_side is not None:
                self.tote_crossings += 1
            self.tote_side = side
        code = ''.join('%d' % v for v in m.numeric('keypad_code').data)
        entered = ''.join('%d' % m.numeric(k + '_digit').data[0] for k in self.pressed)
        tight = {h['name']: h['full'] and d.qpos[h['turn']] > -2 * math.pi * TIGHT
                 for h in self.holders if not h['name'].startswith('bulbt_')}
        return dict(tote_side=self.tote_side, tote_crossings=self.tote_crossings, code=code,
                    code_ok=entered.endswith(code), buttons_on=sum(v for k, v in self.on.items() if k.startswith('btn_')),
                    keys_on=[k for k, v in self.on.items() if v and k.startswith('key_')],
                    bulbs_seated=sum(h['full'] for h in self.holders), holders=len(self.holders),
                    keypad=list(self.pressed), buttons=list(self.buttons), door_opened=self.door_opened, door_closed=self.door_closed_after,
                    latched=bool(d.eq_active[self.latch]), bulbs_tight=sum(tight.values()), bulbs=len(tight),
                    can_crushed=self.crushed)

    # --- bulbs and their threaded holders -----------------------------------------------------------------------
    def _threads(self, d):
        m = self.m
        for h in self.holders:
            if not h['full']:                                           # empty: the hidden bulb waits at the mouth
                d.qpos[h['out']], d.qpos[h['turn']] = self.out_max, -2 * math.pi * BULB_TURNS
                d.qvel[h['dof'][0]] = d.qvel[h['dof'][1]] = 0.0
                continue
            # the thread, enforced exactly: turn between seated (0) and BULB_TURNS out, out = -THREAD / 2 pi * turn
            # (the soft joint limits and joint equality let a light, fast-spun bulb run past its stops)
            tu, (do, dt) = d.qpos[h['turn']], h['dof']
            lo_t = -2 * math.pi * BULB_TURNS
            if tu > 0 or tu < lo_t:
                d.qpos[h['turn']] = min(max(tu, lo_t), 0.0)
                d.qvel[dt] = 0.0
            d.qpos[h['out']] = -THREAD / (2 * math.pi) * d.qpos[h['turn']]
            d.qvel[do] = -THREAD / (2 * math.pi) * d.qvel[dt]
            if d.qpos[h['turn']] > -2 * math.pi * (BULB_TURNS - 0.5):     # at least half a turn in
                h['armed'] = True
            if h['armed'] and d.qpos[h['turn']] <= -2 * math.pi * BULB_TURNS + 0.05:   # end of the thread: free
                t = next((t for t, v in self.twins.items() if v['parked'] and v['holder'] == h['name']), None) or \
                    next(t for t, v in self.twins.items() if v['parked'])
                tw = self.twins[t]
                a = tw['adr']
                if tw['park'] is None:
                    tw['park'] = d.qpos[a:a + 7].copy()
                d.qpos[a:a + 3], d.qpos[a + 3:a + 7] = d.xpos[h['body']], d.xquat[h['body']]
                d.qvel[tw['dof']:tw['dof'] + 6] = 0.0
                m.body_gravcomp[t] = 0.0
                for g in tw['geoms']:
                    m.geom_contype[g], m.geom_conaffinity[g] = LOOSE_BITS[0], LOOSE_BITS[1] & ~self.static_bit
                if hasattr(m, 'body_contype'):   # MuJoCo filters body pairs by these first (set from the geoms at
                    m.body_contype[t], m.body_conaffinity[t] = LOOSE_BITS      # compile time: 0 for a parked twin)
                tw['parked'] = False
                self._show(h, False)
                self.cooldown[t] = d.xpos[h['body']].copy()
                self.events.append(('out', h['name'], t, round(d.time, 3)))
        pos = lambda t: d.qpos[self.twins[t]['adr']:self.twins[t]['adr'] + 3]   # (xpos lags a swap by a step)
        for t, mouth in list(self.cooldown.items()):
            if np.linalg.norm(pos(t) - mouth) > REARM:
                del self.cooldown[t]
        empty = [h for h in self.holders if not h['full']]
        for t, tw in self.twins.items():
            if tw['parked']:
                continue
            near = t in self.cooldown or any(np.linalg.norm(pos(t) - d.xpos[h['body']]) < GUIDE for h in empty)
            for g in tw['geoms']:                # a loose bulb meets boards and floors, except at a holder's mouth
                if near:
                    m.geom_conaffinity[g] &= ~self.static_bit
                else:
                    m.geom_conaffinity[g] |= self.static_bit
            if t in self.cooldown:
                continue
            a_w = d.xmat[t].reshape(3, 3) @ tw['axis']
            for h in empty:
                if np.linalg.norm(pos(t) - d.xpos[h['body']]) < ENGAGE_DIST and a_w @ h['axis'] > math.cos(ENGAGE_ANGLE):
                    a = tw['adr']                                       # the thread catches: park the loose bulb,
                    d.qpos[a:a + 7] = tw['park'] if tw['park'] is not None else d.qpos[a:a + 7]
                    d.qvel[tw['dof']:tw['dof'] + 6] = 0.0
                    m.body_gravcomp[t] = 1.0
                    for g in tw['geoms']:
                        m.geom_contype[g] = m.geom_conaffinity[g] = 0
                    tw['parked'] = True
                    self._show(h, True)                                 # and the holder's bulb sits at its mouth
                    h['armed'] = False
                    empty.remove(h)
                    self.events.append(('in', h['name'], t, round(d.time, 3)))
                    break

    def _show(self, h, on):
        for g, alpha, ct, ca in h['geoms']:
            self.m.geom_rgba[g, 3] = alpha if on else 0.0
            self.m.geom_contype[g], self.m.geom_conaffinity[g] = (ct, ca) if on else (0, 0)
        h['full'] = on

    # --- can crushing --------------------------------------------------------------------------------------------
    def _squash(self, d, height=0.025):
        """The can in the crusher is crushed: its body becomes a flat can `height` m tall, sitting on the crusher seat
        (MuJoCo has no deforming bodies: the can's mesh is hidden and its contact cylinder shortened and shown)."""
        m = self.m
        seat = m.geom('crusher_seat').id
        sx, sy = d.geom_xpos[seat][:2]
        for b in range(m.nbody):
            if not m.body(b).name.startswith('can_'):
                continue
            if np.hypot(d.xpos[b][0] - sx, d.xpos[b][1] - sy) > 0.05:
                continue                                                # not the can in the crusher
            for g in range(m.ngeom):
                if m.geom_bodyid[g] != b:
                    continue
                if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    m.geom_rgba[g, 3] = 0.0
                elif m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CYLINDER:
                    hz = m.geom_size[g, 1]
                    m.geom_size[g, 1] = height / 2
                    m.geom_pos[g, 2] -= hz - height / 2
                    m.geom_rgba[g] = [0.75, 0.08, 0.08, 1.0]
                    m.geom_group[g] = 2
                    m.geom_rbound[g] = math.hypot(m.geom_size[g, 0], height / 2)

"""Timestamped joint motion. Station host rules and vendor simulation gains are separate."""
from collections import Counter
from dexstation.contracts.backend import ControlTickError
from dexstation.contracts.versions import MOTION_PROFILE_VERSION, MOTION_SNAPSHOT_VERSION
import copy
import heapq
import json
import math
from dataclasses import asdict, replace
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.control.commands import ArmCommand, HandCommand, command_from_event, command_part
from dexstation.model.constants import LOW_DEG, HIGH_DEG
from dexstation.inputs.registry import source_names, get_source
from dexstation.backends.registry import backend_names, get_backend
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, apply_mimic_joint_positions, mimic_joints, motor_positions_to_joint_positions
from dexstation.model.station_math import ASSETS, StationMath


def vector(value, count, name):
    result = np.broadcast_to(np.asarray(value, float), (count,)).copy()
    if not np.isfinite(result).all():
        raise ValueError(name+' must be finite')
    return result


def load_profile(value):
    if value is None or value == 'legacy':
        return None
    profile = copy.deepcopy(value) if isinstance(value, dict) else json.loads(
        (ASSETS/'station.json' if value == 'station' else Path(value).expanduser()).read_text())
    if profile['control_dt_s'] != .001:
        raise ValueError('station host math uses a 1 ms control period')
    if profile.get('version') != MOTION_PROFILE_VERSION:
        raise ValueError('Profile v1 is unverified; use legacy target replay or the corrected station profile')
    arm, hand = profile['arm'], profile['hand']
    if any(k in arm for k in ('stiffness_nm_rad','damping_nm_s_rad')):
        raise ValueError('arm stiffness and damping moved to workbench mechanics; remove motion overrides')
    for key in ('max_speed_deg_s', 'ramp_update_s'):
        if not math.isfinite(arm[key]) or arm[key] <= 0:
            raise ValueError(key+' must be positive')
    for key in ('speed_ramp_s', 'deadband_deg'):
        if not math.isfinite(arm[key]) or arm[key] < 0:
            raise ValueError(key+' must be nonnegative')
    if 'joint_limit_margin_deg' in arm:
        raise ValueError('joint_limit_margin_deg moved to workbench mechanics; remove the motion override')
    for section, count in ((arm,7),(hand,21)):
        keys = ('armature_kg_m2',) if section is arm else ('stiffness_nm_rad','damping_nm_s_rad','armature_kg_m2')
        for key in keys:
            if section.get(key) is None or np.any(vector(section[key],count,key)<0):
                raise ValueError(key+' requires explicit nonnegative values with a recorded source')
        cap=section.get('effort_limit_nm')
        if cap is not None and np.any(vector(cap,count,'effort')<=0):
            raise ValueError('effort limit must be positive, or null for an unmodeled cap')
        cutoff=section.get('filter_hz')
        if cutoff is not None and (not math.isfinite(cutoff) or not 0<cutoff<=1000):
            raise ValueError('SDK client cutoff must be positive and at most 1000; null/1000 bypasses')
        if section.get('filter_model')!='rokae-sdk-rc':
            raise ValueError('expected the verified SDK RC filter')
    speed=hand.get('max_speed_rad_s')
    if speed is not None and np.any(vector(speed,21,'hand speed')<=0):
        raise ValueError('hand speed must be positive or null when not identified')
    floor=profile.get('numerical_adapters',{}).get('sapien',{}).get('hand_armature_floor_kg_m2',0.)
    if not math.isfinite(floor) or floor<0:
        raise ValueError('SAPIEN hand armature floor must be finite and nonnegative')
    return profile


def resolve_profile(value, source, replay=None):
    if value == 'auto':
        value=get_source(source).capabilities.motion_profile if source in source_names() else 'legacy'
        if source in source_names() and get_source(source).capabilities.replay and replay is not None and Path(replay).is_dir():
            meta=json.loads((Path(replay)/'meta.json').read_text())
            if meta.get('motion_initial_state'):
                value=meta['motion_model']['profile']
    return load_profile(value)


def limits_from_spec(spec):
    result={}
    for side in ('left','right'):
        for kind,names in (('arm',getattr(spec,side+'_arm').joint_names),('hand',G20_JOINT_NAMES)):
            root=ET.parse(getattr(spec,side+'_'+kind).urdf).getroot()
            joints={j.get('name'):j for j in root.findall('joint')}
            result[side+'_'+kind]=[[float(joints[n].find('limit').get(k)) for n in names] for k in ('lower','upper')]
    return result


class JointMotion:
    """Control updates occur at t=0,1ms,... before the physical step starting at t."""
    def __init__(self,spec,profile='station',*,cache=None,limits=None):
        self.profile=load_profile(profile)
        self.math=StationMath(cache)
        self.spec=spec
        self.hand_model = getattr(spec, "hand_model", None)
        self.limits=copy.deepcopy(limits) if limits is not None else None
        self._arm_drives={}
        from dexstation.model.mechanics import command_limits
        self.command_limits={s:command_limits(spec,s) for s in ('left','right')}
        self._hand_step = {}
        speed = self.profile['hand'].get('max_speed_rad_s')
        if speed is not None:
            for side in ('left','right'):
                coupled = vector(speed, 21, 'hand speed')
                for child, (parent, ratio) in mimic_joints(side, self.hand_model).items():
                    i, j = G20_JOINT_NAMES.index(parent), G20_JOINT_NAMES.index(child)
                    coupled[i] = min(coupled[i], coupled[j]/abs(ratio))
                step = coupled*.001
                self._hand_step[side+'_hand'] = (-step, step)
        self._filter_weights = {}
        for kind in ('arm', 'hand'):
            cutoff = self.profile[kind].get('filter_hz')
            if cutoff is not None and cutoff < 1000:
                with np.errstate(divide='ignore', invalid='ignore', over='ignore'):
                    period = np.float64(.001)
                    weight = period / (period + 1. / (2. * math.pi * np.float64(cutoff)))
                self._filter_weights[kind] = weight, 1. - weight
        self.admission=None
        self.admission_transition=None
        self.transition_admission=None
        self.synchronized_arm_duration_ms = None
        self.reset()

    def reset(self, positions=None):
        self.ticks=0  # index of NEXT control update
        self.ramp_start=None
        self.synchronized_arm_starts = {}
        self.active=set()
        self.initializing = set()
        self.requested,self.accepted_goal,self.reference,self.filtered,self.velocity={},{},{},{},{}
        self.pending=[];self._serial=0;self._last_advance=-1.
        self.input_commands={};self.input_sequences={}
        self._issued_goals = False
        self._initial_admission = True
        self._held = set()
        self.admission_events = Counter()
        for side in ('left','right'):
            for kind,count in (('arm',7),('hand',21)):
                key=side+'_'+kind
                initial = vector(getattr(self.spec, key).home_q if positions is None else positions[key], count, key)
                self.requested[key]=initial.copy();self.accepted_goal[key]=initial.copy();self.reference[key]=initial.copy();self.filtered[key]=initial.copy();self.velocity[key]=np.zeros(count)

    def bounds(self,key):
        low, high = self._bounds_for(key)
        return low.copy(), high.copy()

    @property
    def limits(self):
        return self._limits

    @limits.setter
    def limits(self, value):
        self._limits = value
        self._bounds = {}

    def _bounds_for(self, key):
        bounds = self._bounds.get(key)
        if bounds is None:
            bounds = self._bounds[key] = self._compute_bounds(key)
        return bounds

    def _compute_bounds(self,key):
        if key.endswith('_arm'):
            bounds = self.command_limits[key.split('_')[0]]
            low, high = np.asarray(bounds['lower_rad']), np.asarray(bounds['upper_rad'])
            if self.limits is not None:
                low=np.maximum(low,self.limits[key][0]);high=np.minimum(high,self.limits[key][1])
            if np.any(low > high):
                raise ValueError('articulation and mechanics command limits do not intersect')
            return low,high
        if self.limits is not None:return np.asarray(self.limits[key][0]),np.asarray(self.limits[key][1])
        from dexstation.examples.ar5_g20.mapping import G20_JOINT_LIMITS
        side=key.split('_')[0]
        return tuple(np.array([G20_JOINT_LIMITS[side][n][i] for n in G20_JOINT_NAMES]) for i in (0,1))

    def schedule(self,command,time_s,sequence=None):
        if not math.isfinite(time_s):raise ValueError('input time must be finite')
        heapq.heappush(self.pending,(float(time_s),self._serial,command,sequence));self._serial+=1

    def schedule_events(self,events,origin_ns):
        for event in events:
            if event.get('realtime_discarded'):continue
            command=command_from_event(event)
            if command is None:continue
            when=event.get('scheduled_sim_time_s')
            if when is None:when=(event['received_monotonic_ns']-origin_ns)/1e9
            self.schedule(command,max(0.,when),event.get('sequence'))

    def accept(self,commands):
        now=self.ticks*.001
        for command in commands:
            if self.initializing and command_part(command) in self.initializing:
                continue
            if command.side not in ('left','right'):raise ValueError('unknown side')
            if isinstance(command,ArmCommand):
                key=command.side+'_arm';target=np.clip(vector(command.positions,7,key),*self._bounds_for(key))
                self.input_commands[key]=command
                self._issued_goals = True
                if self.math.difference(np.rad2deg(target),np.rad2deg(self.requested[key]))<self.profile['arm']['deadband_deg']:continue
                if self.ramp_start is None:self.ramp_start=now
                if self.synchronized_arm_duration_ms is not None:
                    self.synchronized_arm_starts[key] = self.reference[key].copy()
            elif isinstance(command,HandCommand):
                key=command.side+'_hand';target=vector([command.joint_positions[n] for n in G20_JOINT_NAMES],21,key)
                if self.profile['hand']['motor_quantization'] and command.motor_positions is not None:
                    motors=vector(command.motor_positions,20,'hand motors')
                    if np.any((motors<0)|(motors>255)):raise ControlTickError('hand motors outside 0..255')
                    target=np.asarray(motor_positions_to_joint_positions(command.side, np.trunc(motors), hand_model=self.hand_model))
                target=np.clip(apply_mimic_joint_positions(command.side, target, hand_model=self.hand_model),*self._bounds_for(key))
                self.input_commands[key]=command
            else:raise TypeError('expected arm or hand command')
            self.requested[key]=target;self.active.add(key)
            self._issued_goals = True

    def _admit_goals(self, event):
        admit = self.admission
        if event not in ('command', 'initial') and self.transition_admission is not None:
            admit = self.transition_admission
        commands = self.commands(values=self.requested)
        if self.initializing:
            commands = [c for c in commands if command_part(c) not in self.initializing]
        goals, self._held = admit(commands)
        self.admission_events[event] += 1
        for command in goals:
            arm = isinstance(command, ArmCommand)
            key = command.side+('_arm' if arm else '_hand')
            if key not in self._held:
                values = command.positions if arm else [command.joint_positions[n] for n in G20_JOINT_NAMES]
                self.accepted_goal[key] = vector(values, 7 if arm else 21, key)

    def begin_init(self, part):
        self.initializing.add(part)
        self.pending = [entry for entry in self.pending if command_part(entry[2]) != part]
        heapq.heapify(self.pending)
        self.input_sequences.pop(part, None)

    def set_init_reference(self, command):
        part = command_part(command)
        values = command.positions if isinstance(command, ArmCommand) else [command.joint_positions[name] for name in G20_JOINT_NAMES]
        value = np.asarray(values)
        for name in ('requested', 'accepted_goal', 'reference', 'filtered'):
            getattr(self, name)[part] = value.copy()
        self.velocity[part] = np.zeros_like(value)
        self.input_commands[part] = command

    def hold(self, channel, positions):
        """Set an explicit held reference for an active channel.

        Gate holds use advance_to's held-channel path instead: they retain the
        accepted goal and freeze the existing command and filter independently.
        This explicit state reset leaves other channels and the ramp clock alone.
        """
        if channel not in self.active:
            return
        arm = channel.endswith('_arm')
        value = vector(positions, 7 if arm else 21, channel)
        for name in ('requested', 'accepted_goal', 'reference', 'filtered'):
            getattr(self, name)[channel] = value.copy()
        self.velocity[channel] = np.zeros_like(value)
        command = self.input_commands[channel]
        self.input_commands[channel] = (replace(command, positions=tuple(value)) if arm else
            replace(command, joint_positions=dict(zip(G20_JOINT_NAMES, value)), motor_positions=None))

    def advance_to(self,time_s,*,return_commands=True):
        if not math.isfinite(time_s) or time_s<self._last_advance-1e-10:raise ControlTickError('invalid or backwards motion clock')
        self._last_advance=float(time_s)
        arm = self.profile['arm']
        while self.ticks*.001<=time_s+1e-10:
            now=self.ticks*.001
            while self.pending and self.pending[0][0]<=now+1e-10:
                _,_,command,sequence=heapq.heappop(self.pending)
                if self.initializing and command_part(command) in self.initializing:
                    continue
                self.accept([command])
                if sequence is not None:self.input_sequences[command.side+('_arm' if isinstance(command,ArmCommand) else '_hand')]=sequence
            if self.admission is None:
                if self._issued_goals or self._initial_admission:
                    for key in self.active:
                        self.accepted_goal[key] = self.requested[key].copy()
            else:
                transition = self.admission_transition() if self.admission_transition is not None else None
                event = 'command' if self._issued_goals else 'initial' if self._initial_admission else transition
                if event:
                    self._admit_goals(event)
            self._issued_goals = self._initial_admission = False
            for key in sorted(self.active):
                if key in self._held or key in self.initializing:
                    self.velocity[key]=np.zeros_like(self.reference[key])
                    continue
                target,old=self.accepted_goal[key],self.reference[key]
                side, kind = key.split('_')
                if kind == 'arm' and self.synchronized_arm_duration_ms is not None:
                    fraction = (self.ticks + 1 - round(self.ramp_start * 1000)) / self.synchronized_arm_duration_ms
                    initial = self.synchronized_arm_starts[key]
                    value = target if fraction >= 1 else initial + fraction * (target - initial)
                elif kind == 'arm':
                    elapsed=max(0.,now-self.ramp_start)
                    elapsed=math.floor(elapsed/arm['ramp_update_s']+1e-8)*arm['ramp_update_s']
                    step=math.radians(self.math.ramp_step_deg(arm['max_speed_deg_s'],arm['speed_ramp_s'],elapsed))
                    value=self.math.step(old,target,step)
                else:
                    step = self._hand_step.get(key)
                    value = target if step is None else old + np.clip(target-old, *step)
                    value=np.asarray(apply_mimic_joint_positions(side, value, hand_model=self.hand_model))
                bounds = self._bounds_for(key)
                value=np.clip(value,*bounds);self.velocity[key]=(value-old)/.001;self.reference[key]=value
                weights = self._filter_weights.get(kind)
                if weights is not None:
                    # Separate ufuncs preserve the scalar multiply, multiply, add order.
                    with np.errstate(invalid='ignore', over='ignore'):
                        value = weights[0]*value + weights[1]*self.filtered[key]
                self.filtered[key]=np.clip(value,*bounds)
            self.ticks+=1
        if return_commands:
            return self.commands()

    def drive_references(self):
        """Yield active filtered arrays in the command ordering."""
        for key in sorted(self.active):
            yield key, self.filtered[key]

    def commands(self, *, values=None):
        result=[]
        for key in sorted(self.active):
            side,kind=key.split('_');value=(self.filtered if values is None else values)[key]
            result.append(ArmCommand(side,tuple(value),self.control_time) if kind=='arm' else HandCommand(side,dict(zip(G20_JOINT_NAMES,value)),self.control_time))
        return result

    @property
    def control_time(self):return max(0,self.ticks-1)*.001

    def drive_parameters(self,side,*,backend=None):
        result={}
        for kind,count in (('arm',7),('hand',21)):
            p=self.profile[kind];cap=p.get('effort_limit_nm')
            if kind == 'arm':
                from dexstation.model.mechanics import arm_drive
                if side not in self._arm_drives:
                    self._arm_drives[side] = arm_drive(self.spec,side,armature=p['armature_kg_m2'])
                drive = self._arm_drives[side]
                stiffness, damping = drive['stiffness']['values'], drive['damping']['values']
            else:
                stiffness, damping = p['stiffness_nm_rad'], p['damping_nm_s_rad']
            result[kind]=dict(stiffness=vector(stiffness,count,'stiffness'),damping=vector(damping,count,'damping'),force_limit=None if cap is None else vector(cap,count,'effort'),armature=vector(p['armature_kg_m2'],count,'armature'))
        adapter=get_backend(backend).motion_adapter if backend in backend_names() else None
        if adapter:
            floor=self.profile.get('numerical_adapters',{}).get(adapter,{}).get('hand_armature_floor_kg_m2',0.)
            result['hand']['armature']=np.maximum(result['hand']['armature'],floor)
        return result

    def snapshot(self):
        return dict(version=MOTION_SNAPSHOT_VERSION,ticks=self.ticks,ramp_start=self.ramp_start,active=sorted(self.active),last_advance=self._last_advance,serial=self._serial,
                    **{name:{k:v.tolist() for k,v in getattr(self,name).items()} for name in ('requested','accepted_goal','reference','filtered','velocity')},
                    input_sequences=dict(self.input_sequences),
                    input_commands={k:asdict(c) for k,c in self.input_commands.items()},
                    pending=[dict(time=t,serial=s,sequence=seq,channel=c.side+('_arm' if isinstance(c,ArmCommand) else '_hand'),converted_command=asdict(c)) for t,s,c,seq in sorted(self.pending)])

    def restore(self,state):
        if state['version']!=MOTION_SNAPSHOT_VERSION:raise ValueError('unsupported motion snapshot')
        self.ticks=state['ticks'];self.ramp_start=state['ramp_start'];self.active=set(state['active']);self._last_advance=state['last_advance'];self._serial=state['serial']
        for name in ('requested','reference','filtered','velocity'):setattr(self,name,{k:np.array(v,float) for k,v in state[name].items()})
        self.accepted_goal={k:np.array(v,float) for k,v in state.get('accepted_goal',state['requested']).items()}
        self.input_sequences=dict(state['input_sequences'])
        self.input_commands={k:command_from_event(dict(channel=k,converted_command=c)) for k,c in state['input_commands'].items()}
        self.pending=[(p['time'],p['serial'],command_from_event(p),p['sequence']) for p in state['pending']];heapq.heapify(self.pending)
        self._issued_goals = False
        self._initial_admission = True
        self._held = set()

    def metadata(self):
        return dict(version=MOTION_PROFILE_VERSION,profile=copy.deepcopy(self.profile),provenance=self.math.provenance(),limits=self.limits,calibration='Vendor simulation baseline; not verified hardware equivalence')

    def status(self):
        values=lambda state:{k:state[k].tolist() for k in sorted(self.active)}
        return dict(name=self.profile['name'],control_time_s=self.control_time,requested=values(self.requested),
                    accepted_goal=values(self.accepted_goal),submitted_command=values(self.reference),
                    filtered_drive_reference=values(self.filtered),reference=values(self.filtered))

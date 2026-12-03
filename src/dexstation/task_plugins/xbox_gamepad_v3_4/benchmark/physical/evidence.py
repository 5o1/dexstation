"""Physics-step array writer and saved-evidence scorer bridge."""
import json
from pathlib import Path

import numpy as np
from dexstation.contracts.versions import BENCHMARK_PHYSICAL_FORMAT

from ..signals import game_stream
from ..profiles import load_profile


class PhysicalEvidence:
    def __init__(self, backend, output, *, qte=False, disabled=()):
        self.disabled = frozenset(disabled)
        if self.disabled and not qte:
            raise ValueError("disabled diagnostics require qte=True")
        self.backend, self.output = backend, Path(output)
        self.output.mkdir(parents=True, exist_ok=True)
        self.count = 0
        self.arrays = {}
        self.qte = qte
        self.diagnostics_coverage = {"missing": {}}
        if qte:
            self.diagnostics_coverage["disabled"] = sorted(self.disabled)
        state = backend.gamepad.gamepad_state()
        self.available = np.asarray(state.available_mask, bool)
        # The physical transport has no evaluator task suppression.
        self.task_mask = self.available.copy()
        self.contacts = []
        self.pairs = {}
        self.joint_names, self.body_names, self.bodies, self.shape_ledger = [], [], [], []
        self.diagnostic(("joint_state",), "setup", self._init_joints,
                        required_by=("numerical", "physical_layout"))
        self.diagnostic(("body_pose", "contacts", "force", "contact_min_separation"),
                        "setup", self._init_bodies, required_by=("numerical", "physical_layout"))
        self.diagnostic(("contacts", "force", "contact_min_separation"),
                        "setup", self._init_contacts, required_by=("numerical", "physical_layout"))

    def diagnostic(self, items, phase, operation, *args, required_by=()):
        """Run enabled diagnostics and reads still needed by their consumers."""
        missing = self.diagnostics_coverage["missing"]
        items = tuple(item for item in items if item not in self.disabled)
        if not items:
            items = tuple(item for item in required_by if item not in self.disabled and item not in missing)
        if not items:
            return
        if any(item in missing for item in items):
            return
        try:
            return operation(*args)
        except Exception as error:
            if not self.qte:
                raise
            detail = {"phase": phase, "type": type(error).__name__, "message": str(error)}
            missing.update(dict.fromkeys(items, detail))

    def _init_joints(self):
        backend = self.backend
        self.articulations = dict(backend.robots, gamepad=backend.gamepad.articulation)
        self.joint_names = [side+':'+j.name for side, art in self.articulations.items()
                            for j in art.get_active_joints()]
        self.engine_caps = np.array([j.get_max_velocity() for art in self.articulations.values()
                                     for j in art.get_active_joints()], float)

    def _init_bodies(self):
        backend = self.backend
        articulations = dict(backend.robots, gamepad=backend.gamepad.articulation)
        for side, art in articulations.items():
            for link in art.get_links():
                self.body_names.append(side+':'+link.name)
                self.bodies.append(link)
        for actor in backend._fixed_actors:
            self.body_names.append('environment:'+actor.name)
            self.bodies.append(actor)
        known = {getattr(body,'entity',body) for body in self.bodies}
        for name,obj in backend.objects.items():
            for body in obj.links():
                entity = getattr(body,'entity',body)
                if entity not in known:
                    self.body_names.append(name+':'+body.name)
                    self.bodies.append(body)
                    known.add(entity)

    def _init_contacts(self):
        self.entities = {getattr(body, 'entity', body): i for i, body in enumerate(self.bodies)}
        self.shapes = {}
        from dexstation.model.fixture_collision import sapien_shapes
        for i, body in enumerate(self.bodies):
            for j, shape in enumerate(sapien_shapes(body)):
                sid = self.body_names[i]+':shape'+str(j)
                self.shapes[shape] = sid
                self.shape_ledger.append(dict(id=sid, body=self.body_names[i],
                    groups=list(shape.get_collision_groups())))

    def _allocate(self, **shapes):
        for key, shape in shapes.items():
            self.arrays[key] = np.lib.format.open_memmap(self.output/(key+'.npy'),
                mode='w+', dtype='float64', shape=shape)

    def _begin_joints(self, samples):
        shape = (samples, len(self.joint_names))
        self._allocate(qpos=shape, qvel=shape, reference=shape)
        np.save(self.output/'engine_caps.npy', self.engine_caps)

    def _begin_layout(self):
        (self.output/'physical-layout.json').write_text(json.dumps(dict(format=BENCHMARK_PHYSICAL_FORMAT,joints=self.joint_names,
            bodies=self.body_names, shapes=self.shape_ledger, physics_dt=self.schedule.physics_dt,
            physics_clock_columns=['runner_tick','backend_tick','backend_requested_time_s'],
            cap_source='PhysxArticulationJoint.get_max_velocity; proximity fallback',
            pair_scope='Ruling 1: generated enabled-contact manifolds only; filtered self pairs offline diagnostics'),indent=2)+'\n')

    def begin(self, schedule, samples):
        self.schedule = schedule
        self._allocate(signals=(samples, 33), physics_clock=(samples, 3))
        (self.output/'adapter.json').write_text(json.dumps(dict(available=self.available.tolist(),
            task_mask=self.task_mask.tolist(), y_sign='down'))+'\n')
        self.diagnostic(("joint_state",), "setup", self._begin_joints, samples)
        self.diagnostic(("body_pose",), "setup",
                        lambda: self._allocate(body_pose=(samples, len(self.bodies), 7)))
        self.diagnostic(("force", "contact_min_separation"), "setup",
                        lambda: self._allocate(**{key: shape for key, shape in
                                                 (("force", (samples, 5)), ("contact_min_separation", (samples,)))
                                                 if key not in self.disabled}))
        self.diagnostic(("numerical",), "setup", lambda: self._allocate(numerical=(samples, 3)))
        self.diagnostic(("physical_layout",), "setup", self._begin_layout)

    def _capture_joints(self, i):
        b = self.backend
        q = np.concatenate([a.get_qpos() for a in self.articulations.values()])
        v = np.concatenate([a.get_qvel() for a in self.articulations.values()])
        if "joint_state" in self.disabled:
            return q, v
        ref = []
        for side, art in self.articulations.items():
            if side == 'gamepad':
                ref.extend(float(np.asarray(j.get_drive_target()).ravel()[0]) for j in art.get_active_joints())
            elif b.motion is not None:
                targets = dict(zip(getattr(b.spec, side+'_arm').joint_names, b.motion.reference[side+'_arm']))
                from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
                targets.update(zip([('right_' if side=='right' else '')+n for n in G20_JOINT_NAMES], b.motion.reference[side+'_hand']))
                ref.extend(targets[j.name] for j in art.get_active_joints())
            else:
                ref.extend(float(np.asarray(j.get_drive_target()).ravel()[0]) for j in art.get_active_joints())
        self.arrays['qpos'][i] = q
        self.arrays['qvel'][i] = v
        self.arrays['reference'][i] = ref
        return q, v

    def _capture_bodies(self, i):
        pose = []
        for body in self.bodies:
            p = body.get_entity_pose() if hasattr(body, 'get_entity_pose') else body.get_pose()
            pose.append([*p.p, *p.q])
        if "body_pose" not in self.disabled:
            self.arrays['body_pose'][i] = pose
        return pose

    def _capture_contacts(self, tick):
        force, summed, peak, minsep = np.zeros(3), 0., 0., np.nan
        contacts_finite = True
        record = "contacts" not in self.disabled
        for c in self.backend.scene.get_contacts():
            shape_ids = [self.shapes[shape] for shape in c.shapes]
            key = tuple(sorted(shape_ids))
            pair = self.pairs.setdefault(key, len(self.pairs)) if record else 0
            body_ids = [self.entities[body.entity] for body in c.bodies]
            names = [self.body_names[n] for n in body_ids]
            pad = next((j for j,n in enumerate(names) if n.startswith('gamepad:')), None)
            robot_pad = pad is not None and any(n.startswith(('left:', 'right:')) for n in names)
            for p in c.points:
                sep = float(p.separation)
                impulse = np.asarray(p.impulse, float)
                row = [tick, pair, sep, *impulse, *p.position, *p.normal]
                if record:
                    self.contacts.append(row)
                contacts_finite &= bool(np.isfinite(row).all())
                minsep = min(minsep, sep) if np.isfinite(minsep) and np.isfinite(sep) else sep
                if robot_pad:
                    # PhysX impulse is on body zero; report force ON gamepad.
                    f = impulse / self.schedule.physics_dt * (1 if pad == 0 else -1)
                    force += f
                    summed += float(np.linalg.norm(f))
                    peak = max(peak, float(np.linalg.norm(f)))
        return [*force, summed, peak], minsep, contacts_finite

    def _capture_numerical(self, tick, i, joints, pose, contacts, values):
        for item in ("joint_state", "body_pose", "contacts"):
            if item in self.diagnostics_coverage["missing"]:
                raise ValueError(f"{item} evidence is unavailable")
        q, v = joints
        o3 = load_profile()['O3']['value'] if not hasattr(self,'_o3') else self._o3
        self._o3 = o3
        near = np.abs(v) >= self.engine_caps-np.maximum(o3['velocity_epsilon_absolute'],
                                                       o3['velocity_epsilon_relative']*self.engine_caps)
        finite = (np.isfinite(q).all() and np.isfinite(v).all() and np.isfinite(pose).all()
                  and np.isfinite(values[self.available]).all() and contacts[2])
        self.arrays['numerical'][i] = [tick, not finite, near.any()]

    def _capture_force(self, i, contacts):
        force, minsep, _ = contacts
        if "force" not in self.disabled:
            self.arrays['force'][i] = force
        if "contact_min_separation" not in self.disabled:
            self.arrays['contact_min_separation'][i] = minsep

    def capture(self, tick, relative_time):
        b, i = self.backend, self.count
        state = b.gamepad.gamepad_state()
        values = np.asarray(state.values, float)
        if not np.array_equal(state.available_mask, self.available):
            raise ValueError('physical signal availability changed')
        self.arrays['signals'][i] = [relative_time, *values]
        self.arrays['physics_clock'][i] = [tick, b._ticks, b._requested_time]
        if self.qte:
            self.count += 1
        joints = self.diagnostic(("joint_state",), "capture", self._capture_joints, i,
                                 required_by=("numerical",))
        pose = self.diagnostic(("body_pose",), "capture", self._capture_bodies, i,
                               required_by=("numerical",))
        contacts = self.diagnostic(("contacts",), "capture", self._capture_contacts, tick,
                                   required_by=("force", "contact_min_separation", "numerical"))
        if contacts is None:
            missing = self.diagnostics_coverage["missing"]
            for item in ("force", "contact_min_separation"):
                if item not in self.disabled and "contacts" in missing:
                    missing.setdefault(item, missing["contacts"])
        else:
            self.diagnostic(("force", "contact_min_separation"), "capture",
                            self._capture_force, i, contacts)
        self.diagnostic(("numerical",), "capture",
                        self._capture_numerical, tick, i, joints, pose, contacts, values)
        if not self.qte:
            self.count += 1

    def _flush(self, *keys):
        for key in keys:
            self.arrays[key].flush()

    def _save_contacts(self):
        contacts = np.asarray(self.contacts,float).reshape(-1,12)
        np.save(self.output/'contacts.npy', contacts)
        (self.output/'contact-pairs.json').write_text(json.dumps([
            dict(id=v, shapes=list(k), exempt=False) for k,v in self.pairs.items()],indent=2)+'\n')

    def _save_game_stream(self):
        raw = self.arrays['signals'][:self.count]
        keep = raw[:,0] >= 0
        if keep.any():
            t, values, source_t = game_stream(raw[keep,0],raw[keep,1:],self.schedule.end_s,load_profile())
            np.savez(self.output/'game-stream.npz', times=t, values=values, source_times=source_t)

    def finish(self, result):
        self._flush('signals', 'physics_clock')
        result['captured_samples'] = self.count
        clock=self.arrays['physics_clock'][:self.count]
        result['physics_clock_complete'] = bool(np.array_equal(clock[:,0],clock[:,1]) and
            np.all(np.diff(clock[:,1])==1))
        result['recorded_grid_complete'] = self.count == result['planned_samples'] and not result['aborted']
        result['evidence_complete'] = result['recorded_grid_complete'] and result['physics_clock_complete']
        execution = self.output/'execution.json'
        if self.qte:
            # Save the essential evidence before attempting any diagnostic writes.
            execution.write_text(json.dumps(result,indent=2)+'\n')
        self.diagnostic(("joint_state",), "write", self._flush, 'qpos', 'qvel', 'reference')
        self.diagnostic(("body_pose",), "write", self._flush, 'body_pose')
        self.diagnostic(("force", "contact_min_separation"), "write",
                        self._flush, *(key for key in ('force', 'contact_min_separation') if key not in self.disabled))
        self.diagnostic(("numerical",), "write", self._flush, 'numerical')
        self.diagnostic(("contacts",), "write", self._save_contacts)
        if not self.qte:
            execution.write_text(json.dumps(result,indent=2)+'\n')
        self.diagnostic(("game_stream",), "write", self._save_game_stream)
        if self.qte:
            result['diagnostics_coverage'] = self.diagnostics_coverage


def load_evidence(output):
    """Only populated rows are evidence; preallocated abort tails stay absent."""
    output = Path(output)
    run = json.loads((output/'execution.json').read_text())
    layout = json.loads((output/'physical-layout.json').read_text())
    n = run['captured_samples']
    run.setdefault('recorded_grid_complete',run['evidence_complete'])
    arrays = {key: np.load(output/(key+'.npy'),mmap_mode='r')[:n] for key in
              ('signals','qpos','qvel','reference','body_pose','force','numerical','contact_min_separation')}
    clock_reasons=[]
    if run.get('physics_clock_complete') is False:
        clock_reasons.append('native_clock_declared_incomplete')
    if (output/'physics_clock.npy').exists():
        clock=np.load(output/'physics_clock.npy',mmap_mode='r')[:n]
        if len(clock)!=n: clock_reasons.append('native_clock_samples_missing')
        if not np.array_equal(clock[:,0],clock[:,1]): clock_reasons.append('native_clock_tick_mismatch')
        if not np.all(np.diff(clock[:,1])==1): clock_reasons.append('native_clock_nonunit_step')
    else:
        clock_reasons.append('native_clock_unavailable')
    audit=run.get('clock_integrity')
    audit_path=output/'clock-audit.json'
    if audit_path.exists(): audit=json.loads(audit_path.read_text())
    if audit is not None and audit.get('complete') is False: clock_reasons.append('native_clock_audit_incomplete')
    if audit is not None and audit.get('anomalies'): clock_reasons.append('native_clock_anomaly')
    run['physics_clock_complete']=not clock_reasons
    run['evidence_complete']=bool(run['recorded_grid_complete'] and not run['aborted'] and not clock_reasons)
    # Scoring starts at the runner origin. Pre-roll remains archived raw evidence.
    keep = arrays['signals'][:,0] >= 0
    times = arrays['signals'][keep,0]
    manifold_available=(output/'contacts.npy').exists() and (output/'contact-pairs.json').exists()
    if not manifold_available and not run['aborted']:
        raise ValueError('completed run is missing its contact manifold artifacts')
    contacts = np.load(output/'contacts.npy', mmap_mode='r') if manifold_available else np.empty((0,12))
    pens = []
    for pair in json.loads((output/'contact-pairs.json').read_text()) if manifold_available else []:
        rows = contacts[contacts[:,1] == pair['id']]
        depths = np.full(n,np.nan)
        observed=np.zeros(n,bool)
        ticks=rows[:,0].astype(int)
        observed[ticks]=True
        depths[observed]=0.
        np.maximum.at(depths,ticks,np.maximum(0,-rows[:,2]))
        # Absent samples remain masked, including ticks after a manifold.
        ids=np.unique(np.r_[0,ticks,np.maximum(ticks-1,0),np.minimum(ticks+1,n-1),n-1])
        pens.append(dict(pair=' | '.join(pair['shapes']),times=arrays['signals'][ids,0],
                         depth_m=depths[ids],observed=observed[ids],exempt=False))
    telemetry = dict(coverage=['engine_clamp','non_finite'],
        native_clock_complete=not clock_reasons,evidence_reasons=clock_reasons,
        recorded_grid_complete=run['recorded_grid_complete'],
        penetration_coverage='unknown',
        times=arrays['signals'][:,0],qdot=arrays['qvel'],
        engine_caps=np.load(output/'engine_caps.npy'), penetrations=pens,
        fields={k:arrays[k] for k in ('qpos','body_pose','force')},
        diagnostics={'filtered_self_pair_scope':dict(value=None,unit='m',source='Ruling 1',
            unavailable_reason='separate offline physical-plausibility diagnostic; never numerical invalidity')})
    # The raw contact rows retain the offending values. A per-step witness
    # passes their already-recorded finite check through the scorer's numeric
    # field interface, including non-finite normals/positions on non-pad pairs.
    telemetry['fields']['nonfinite_physical_state_witness'] = np.where(
        arrays['numerical'][:,1].astype(bool),np.nan,0.)
    # Ruling 2: clock integrity has its own flag and does not manufacture a
    # numerical failure or erase diagnostics measured in available samples.
    if not run['recorded_grid_complete'] or not manifold_available:
        telemetry['coverage'] = []
    if not manifold_available:
        telemetry['diagnostics']['contact_manifold_log']=dict(value=None,unit='artifact',
            source='aborted run',unavailable_reason='contact rows were not finalized; absent is not zero contact')
    return run, layout, arrays, times, arrays['signals'][keep,1:], telemetry

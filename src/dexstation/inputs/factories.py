"""Lazy built-in source adapters; construction is authorized by the controller."""
from dexstation.inputs.replay import CollectionReplay, CollectionUdpSource, Ros2Source
from dexstation.config.site import site_value


def ros2(context):
    a = context.options
    return Ros2Source(context.mapper, topic_prefix=a.ros_topic_prefix, retarget=a.retarget,
        geometry_provider=getattr(context, 'geometry_provider', None))


def udp(context):
    a = context.options
    return CollectionUdpSource(a.udp_host, a.udp_port, stale_after_s=.25,
        allow_source=site_value('udp.allow_sources', []) or None, arm_mapper=context.mapper, continuous=True)


def replay(context):
    a = context.options
    rollout = getattr(a, 'rollout', None)
    if getattr(a, 'hand_init', ()):
        return CollectionReplay(None, idle=True)
    if rollout is not None:
        return CollectionReplay(None, rollout=rollout)
    source = CollectionReplay(a.replay, loop=a.loop_replay,
        stateful=False if context.replay_episode is not None else bool(context.profile), episode=context.replay_episode)
    pose_recording = bool((context.replay_meta.get('arm_mapping') or {}).get('pose_mapping'))
    if context.replay_episode is not None and context.initial and not pose_recording:
        if a.loop_replay:
            raise ValueError('Stateful replay cannot loop')
        source.enable_motion_journal(context.replay_episode, context.replay_meta, context.initial)
        source.emit_all = True
    if pose_recording:
        # New live input journals contain pose intents. Replay the existing
        # accepted-slave-target row path, never treat those intents as targets.
        source.emit_all = True
        source.start = 0.
        source.pose_target_replay = True
    return source

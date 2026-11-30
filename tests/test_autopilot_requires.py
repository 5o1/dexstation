"""The IK autopilot declares the station workbench its solved assets need."""
from dexstation.task_plugins import builtin_tasks


def test_ik_autopilot_requires_the_station_workbench():
    # play_poses.json and g20_finger_pads.json are solved for this workbench's
    # arms and hands; the vendor ancestor alone must not satisfy it.
    plugin, = builtin_tasks()
    entry, = [source for source in plugin.sources if source.name == 'ik_autopilot']
    assert entry.requires == {'workbench': ['ar5_08_g20_bench_bimanual']}

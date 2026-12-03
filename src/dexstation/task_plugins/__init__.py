"""Built-in task manifests; implementations stay unloaded until selected."""
from pathlib import Path


def builtin_tasks():
    from dexstation.runtime.plugins import TaskPlugin, lazy_factory
    from dexstation.inputs.registry import SourceCapabilities, SourceEntry
    package = __name__ + '.xbox_gamepad_v3_4'
    return (TaskPlugin('xbox_gamepad_v3_4', package,
        Path(__file__).parent / 'xbox_gamepad_v3_4/data',
        Path(__file__).parent / 'xbox_gamepad_v3_4/web',
        sources=(SourceEntry('ik_autopilot', lazy_factory(package + '.autopilot', 'make_source'),
            SourceCapabilities(clock='simulation', default_clock='lockstep', motion_profile='station', async_realtime=True, task_declared=True,
                flattened_observation=True, task_set_option='autopilot_tasks'),
            validate=lazy_factory(package + '.autopilot', 'validate_options'), api_order=3, modes=('simulation',),
            # The play poses and pads are solved for this station workbench.
            requires={'workbench': ['ar5_08_g20_bench_bimanual']}),
            SourceEntry('qte', lazy_factory(package + '.qte_source', 'make_source'),
                SourceCapabilities(clock='simulation', default_clock='lockstep', motion_profile='station',
                    task_declared=True, task_set_option='autopilot_tasks', flattened_observation=True),
                validate=lazy_factory(package + '.qte_source', 'validate_options'), api_order=4, modes=('simulation', 'real_robot'),
                requires={'workbench': ['ar5_08_g20_bench_bimanual']})),
        activate=lazy_factory(package + '.gamepad_types', 'register_types')),
        TaskPlugin('tabletop_cube_grasp', __name__ + '.tabletop_cube_grasp',
                   Path(__file__).parent / 'tabletop_cube_grasp/data',
                   Path(__file__).parent / 'tabletop_cube_grasp/web'))

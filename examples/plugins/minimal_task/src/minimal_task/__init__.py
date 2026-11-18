"""A task package whose import only constructs plugin metadata."""
from pathlib import Path

from dexstation.api import TaskPlugin

API_VERSION = 1


def cell_state(task_status):
    """Return JSON values keyed by the web cell ID."""
    return {'hello': {'message': 'Hello from a task plugin!'}}


_root = Path(__file__).parent
entry = TaskPlugin('minimal_task', __name__, _root, _root / 'web')

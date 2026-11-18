import copy
import json
from pathlib import Path
import queue
import xml.etree.ElementTree as ET

from dexstation.server.input_journal import InputStateJournal
from dexstation.server.app import SessionManager


def sample():
    return dict(session_state='running', source='ros2', signal_source='teleop',
        input_chain=dict(state='ready', components={name: dict(state='ready') for name in ('manus', 'retarget', 'linkerta')}),
        glove_health={side: dict(state='ready', age_s=.01) for side in ('left', 'right')},
        input_health={side+'_'+kind: dict(age_s=.01, warning=False, hz=100., count=1, decode_errors=0)
                      for side in ('left', 'right') for kind in ('arm', 'hand')},
        takeover={side: dict(state='following', reason=None, master_input=dict(available=True, age_s=.01),
                  measured_gaps_m=dict(elbow=.001, wrist=.002, palm=.003)) for side in ('left', 'right')})


def rows(directory):
    return [json.loads(row) for row in (directory/'input_states.jsonl').read_text().splitlines()]


def test_changes_preserve_errors_freshness_takeover_details_and_both_clocks(tmp_path):
    journal = InputStateJournal(tmp_path)
    status = sample()
    journal.observe(status)
    journal.observe(status)
    # Normal arrival/age/rate churn is not a state change.
    status['input_health']['left_hand'].update(age_s=.02, hz=95., count=2)
    status['glove_health']['right']['age_s'] = .02
    status['takeover']['left']['master_input']['age_s'] = .02
    journal.observe(status)
    assert len(rows(tmp_path)) == 1
    status['input_chain']['components']['retarget'].update(state='failed', error='retarget exited (2)')
    journal.observe(status)
    status['glove_health']['left'].update(state='starting', age_s=.3)
    journal.observe(status)
    status['input_health']['right_hand'].update(age_s=.3, warning=True)
    journal.observe(status)
    decision = status['takeover']['right']
    decision.update(state='hold', reason='workspace_limit', hand_release=False, hand_reasons=['hand_model_limit'],
                    limit_details=dict(workspace=dict(spatial=[dict(link='palm', obstacle='table', distance_m=-.001)])))
    journal.observe(status)
    status['input_health']['left_arm'].update(input_available=False, input_reason='no CAN data', linkerta={'interface': {'name': 'testcan'}})
    journal.observe(status)
    data = rows(tmp_path)
    assert len(data) == 6
    assert all(row['event'] == 'change' for row in data)
    assert all(row['wall_time_ns'] > 0 and row['monotonic_ns'] > 0 for row in data)
    assert data[1]['states']['input_chain']['components']['retarget']['error'] == 'retarget exited (2)'
    assert data[2]['states']['raw_gloves']['left']['freshness'] == 'stale'
    assert data[2]['states']['raw_gloves']['right']['freshness'] == 'fresh'
    assert data[3]['states']['channels']['right_hand']['freshness'] == 'stale'
    assert data[-1]['states']['takeover']['right'] == decision
    assert data[-1]['states']['arm_input']['left']['reason'] == 'no CAN data'
    # A detail-only change must not be lost just because state/reason match.
    decision['limit_details']['workspace']['spatial'][0]['distance_m'] = -.002
    journal.observe(status)
    assert len(rows(tmp_path)) == 7


def test_bounded_pending_history_does_not_create_session_directory(tmp_path):
    directory = tmp_path/'session'
    journal = InputStateJournal(directory, max_bytes=4096)
    status = sample()
    journal.observe(status)
    assert not directory.exists()
    for i in range(100):
        status['takeover']['left']['reason'] = str(i)
        journal.observe(status)
    assert journal.stopped and journal.size <= 4096
    directory.mkdir()
    journal.observe(status)
    data = rows(directory)
    assert data[0]['event'] == 'change'
    assert data[-1]['event'] == 'stopped' and data[-1]['reason'] == 'size_limit'
    assert data[-1]['max_bytes'] == 4096
    size = journal.path.stat().st_size
    journal.observe(status)
    assert journal.path.stat().st_size == size <= 4096


def test_manager_journals_each_queued_status_without_browser_and_input_shutdown(tmp_path):
    manager = SessionManager(tmp_path)
    manager.output = tmp_path
    manager.input_journal = InputStateJournal(tmp_path)
    manager.statuses = queue.Queue()
    first = sample()
    manager.input_state = first['input_chain']
    manager.statuses.put(copy.deepcopy(first))
    first['takeover']['left'].update(state='hold', reason='arm_model_limit', limit_details={'model': [{'joint': 'J2'}]})
    manager.statuses.put(copy.deepcopy(first))
    manager.refresh()
    assert [row['states']['takeover']['left']['state'] for row in rows(tmp_path)] == ['following', 'hold']
    manager.input_state = dict(state='failed', error='manus exited', components=dict(manus=dict(state='failed', error='exit 3')))
    manager.refresh()
    assert rows(tmp_path)[-1]['states']['input_chain']['error'] == 'manus exited'


def test_concept_asset_has_four_unlabeled_parts_and_private_injection_markers_survive():
    root = Path(__file__).resolve().parents[1]
    web = root/'src/dexstation/server/web'
    svg = ET.parse(web/'concept/bench.svg').getroot()
    groups = {node.get('id') for node in svg.findall('{http://www.w3.org/2000/svg}g')}
    assert {'left_arm', 'right_arm', 'left_hand', 'right_hand'} <= groups
    assert not any(node.tag.rsplit('}', 1)[-1] in ('text', 'title', 'desc') for node in svg.iter())
    html = (web/'index.html').read_text()
    for marker in ('<!-- service-presentation -->', '<!-- service-modes -->', '<!-- service-dialogs -->',
                   '/* service-controls */\nfunction offerCan(error){throw error;}'):
        assert marker in html

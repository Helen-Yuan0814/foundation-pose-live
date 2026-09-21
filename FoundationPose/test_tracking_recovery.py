import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from tracking_recovery import LossPromptState, RecoverySignals


class RecoveryPolicyTest(unittest.TestCase):
    def test_timeout_needs_repeated_failed_frames(self):
        state = LossPromptState()
        state.observe('TRACKING',0)
        state.observe('LOST',1)
        self.assertFalse(state.due(10))
        for t in (10,10.1,10.2,10.3): state.observe('LOST',t)
        self.assertTrue(state.due(10.3))

    def test_recovery_and_cooldown_both_required_after_prompt(self):
        state = LossPromptState()
        state.prompted(0)
        for t in range(6): state.observe('TRACKING',t)
        self.assertTrue(state.armed)
        for t in range(6,12): state.observe('LOST',t)
        self.assertFalse(state.due(12))
        self.assertTrue(state.due(31))

    def test_peer_state_is_fresh_object_specific_and_invalidated(self):
        with TemporaryDirectory() as directory:
            now = [100.]
            state = Path(directory)/'primary.json'
            writer = RecoverySignals(state_file=state,clock=lambda: now[0])
            reader = RecoverySignals(peer_file=state,clock=lambda: now[0])
            tracker = dict(spec=SimpleNamespace(object_id='pen'),status='TRACKING')
            self.assertFalse(reader.peer_tracking('pen'))
            writer.publish([dict(trackers=[tracker])])
            self.assertTrue(reader.peer_tracking('pen'))
            self.assertFalse(reader.peer_tracking('different_object'))
            now[0] += 1
            self.assertFalse(reader.peer_tracking('pen'))
            tracker['status']='LOST'; writer.publish([dict(trackers=[tracker])])
            self.assertFalse(reader.peer_tracking('pen'))
            for text in ('{partial', '[]', json.dumps(dict(timestamp=101,objects=None))):
                state.write_text(text)
                self.assertFalse(reader.peer_tracking('pen'))

    def test_workers_share_one_dialog_and_cooldown_after_it_closes(self):
        with TemporaryDirectory() as directory:
            now = [100.]
            lock = Path(directory)/'prompt.lock'
            a,b = [RecoverySignals(lock_file=lock,clock=lambda: now[0]) for _ in range(2)]
            with a.prompt_slot(30) as first:
                self.assertTrue(first)
                now[0] += 60  # A long dialog must continue excluding the other worker.
                with b.prompt_slot(30) as second: self.assertFalse(second)
            with b.prompt_slot(30) as second: self.assertFalse(second)
            now[0] += 31
            with b.prompt_slot(30) as second: self.assertTrue(second)


if __name__ == '__main__': unittest.main()

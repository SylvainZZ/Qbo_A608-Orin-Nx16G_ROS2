"""Interface takeover against exact SBE topology, no ROS or web writes."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_interface.sbe_interlock import CORE, EXECUTOR, MANAGE, sbe_interlock


class InterlockTest(unittest.TestCase):
    def setup_graph(self, boot=False):
        self.graph = {name: (set(pubs), set(subs), set()) for name, (pubs, subs) in CORE.items()}
        if boot:
            self.graph["qbo_social_behavior_engine"][0].add("/qbo_social/bootstrap_intent")
            self.graph[EXECUTOR] = ({"/qbo_social/bootstrap_result"}, {"/qbo_social/bootstrap_intent"}, {MANAGE})
        self.nodes = [(n, "/") for n in self.graph]
        self.foreign = {}

    def check(self):
        def eps(topic):
            return [SimpleNamespace(node_name=n, node_namespace="/") for n, (pubs, _, _) in self.graph.items()
                    if topic in pubs] + self.foreign.get(topic, [])
        def names(i):
            return lambda node, ns: [(topic, []) for topic in self.graph[node][i]]
        return sbe_interlock(self.nodes, eps, names(0), names(1), names(2))

    def test_no_sbe(self):
        self.setup_graph()
        self.graph, self.nodes = {}, []
        self.assertIsNone(self.check())

    def test_exact_four_passive(self):
        self.setup_graph()
        self.assertIsNone(self.check())

    def test_exact_five_bootstrap(self):
        self.setup_graph(True)
        self.assertIsNone(self.check())

    def test_exact_energy_speech_graph_and_missing_client(self):
        self.setup_graph(True)
        self.graph["qbo_social_behavior_engine"][0].add("/qbo_social/energy_announcement_intent")
        self.graph[EXECUTOR][0].add("/qbo_social/energy_announcement_result")
        self.graph[EXECUTOR][1].update({"/qbo_social/energy_decision", "/qbo_social/energy_announcement_intent"})
        self.graph[EXECUTOR][2].add("/qbo_driver/say_to_TTS")
        self.assertIsNone(self.check())
        self.graph[EXECUTOR][2].remove("/qbo_driver/say_to_TTS")
        self.assertIsNotNone(self.check())

    def test_generic_intent_forbidden(self):
        self.setup_graph(True)
        self.graph[EXECUTOR][1].add("/qbo_social/intent")
        self.assertIsNotNone(self.check())

    def test_other_client_forbidden(self):
        self.setup_graph(True)
        self.graph[EXECUTOR][2].add("/motor")
        self.assertIsNotNone(self.check())

    def test_legacy_or_partial_or_duplicate_forbidden(self):
        for change in ("missing", "extra", "duplicate", "namespace"):
            self.setup_graph(True)
            if change == "missing":
                self.nodes.pop()
            elif change == "extra":
                self.nodes.append(("qbo_social_legacy", "/"))
            elif change == "duplicate":
                self.nodes.append(self.nodes[0])
            else:
                self.nodes[0] = (self.nodes[0][0], "/foreign")
            self.assertIsNotNone(self.check(), change)

    def test_foreign_publisher_forbidden(self):
        self.setup_graph(True)
        self.foreign["/qbo_social/intent_raw"] = [SimpleNamespace(node_name="other", node_namespace="/")]
        self.assertIsNotNone(self.check())

    def test_foreign_bootstrap_or_duplicate_publisher_forbidden(self):
        self.setup_graph(True)
        self.foreign["/qbo_social/bootstrap_intent"] = [SimpleNamespace(node_name="other", node_namespace="/")]
        self.assertIsNotNone(self.check())

    def test_no_sbe_but_publisher_forbidden(self):
        self.setup_graph()
        self.graph, self.nodes = {}, []
        self.foreign["/qbo_social/events"] = [SimpleNamespace(node_name="other", node_namespace="/")]
        self.assertIsNotNone(self.check())

    def test_unexpected_direct_topic_forbidden(self):
        self.setup_graph(True)
        self.graph[EXECUTOR][0].add("/cmd_vel")
        self.assertIsNotNone(self.check())


if __name__ == "__main__":
    unittest.main()

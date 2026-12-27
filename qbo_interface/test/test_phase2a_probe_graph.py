"""Offline regression tests for the synthetic probe's DDS discovery guard."""

from copy import deepcopy
import importlib.util
from pathlib import Path
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


# Only the probe's graph policy is tested; no real ROS runtime or publisher.
def load_probe():
    modules = {}
    for name in ('diagnostic_msgs', 'diagnostic_msgs.msg', 'rclpy', 'rclpy.node'):
        modules[name] = ModuleType(name)
    for name in ('DiagnosticArray', 'DiagnosticStatus', 'KeyValue'):
        setattr(modules['diagnostic_msgs.msg'], name, object)
    modules['rclpy.node'].Node = object
    path = Path(__file__).resolve().parents[1] / 'scripts/probe_phase2a.py'
    spec = importlib.util.spec_from_file_location('probe_phase2a_guard_test', path)
    probe = importlib.util.module_from_spec(spec)
    with patch.dict('sys.modules', modules):
        spec.loader.exec_module(probe)
    return probe


PROBE = load_probe()


class Graph:
    """One graph observation per call to get_node_names_and_namespaces."""

    def __init__(self, frames):
        self.frames = frames
        self.index = -1
        self.current = frames[0]

    def get_node_names_and_namespaces(self):
        self.index += 1
        self.current = self.frames[min(self.index, len(self.frames) - 1)]
        return self.current['nodes']

    def get_subscriptions_info_by_topic(self, topic):
        return [SimpleNamespace(node_name=n, node_namespace=ns)
                for n, ns in self.current['subscribers']]

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(node_name=n, node_namespace=ns)
                for n, ns in self.current['publishers']]

    def get_subscription_count(self):
        return self.current['matched']


def frame(**changes):
    return {**deepcopy(PROBE.EXPECTED_GRAPH), **changes}


class GraphGuardTests(unittest.IsolatedAsyncioTestCase):
    async def test_transient_discovery_mismatch_then_stable(self):
        graph = Graph([
            frame(publishers=[('unresolved_endpoint', '/')]),
            frame(matched=0),
            frame(),
        ])
        await PROBE.wait_for_graph(graph, graph, timeout=1, settle_s=.03, poll_s=.01)
        self.assertGreaterEqual(graph.index, 3)

    async def test_persistent_foreign_endpoint_refused_with_identity(self):
        graph = Graph([frame(subscribers=[PROBE.INTERFACE, ('foreign', '/')])])
        with self.assertRaisesRegex(RuntimeError, 'foreign'):
            await PROBE.wait_for_graph(graph, graph, timeout=.06, settle_s=.02, poll_s=.01)

    async def test_non_continuous_discovery_requires_new_stable_window(self):
        graph = Graph([frame(), frame(matched=0), frame(), frame(matched=0), frame()])
        await PROBE.wait_for_graph(graph, graph, timeout=1, settle_s=.03, poll_s=.01)
        self.assertGreaterEqual(graph.index, 5)

    async def test_duplicate_endpoints_and_nodes_refused(self):
        for changed in (
            frame(nodes=[PROBE.INTERFACE, PROBE.PROBE, PROBE.PROBE]),
            frame(subscribers=[PROBE.INTERFACE, PROBE.INTERFACE]),
            frame(publishers=[PROBE.PROBE, PROBE.PROBE]),
            frame(matched=2),
        ):
            with self.subTest(changed=changed):
                graph = Graph([changed])
                with self.assertRaisesRegex(RuntimeError, 'Observed:'):
                    PROBE.require_graph(graph, graph)

    async def test_graph_change_after_stabilization_refused_immediately(self):
        graph = Graph([frame(), frame(subscribers=[PROBE.INTERFACE, ('foreign', '/')])])
        PROBE.require_graph(graph, graph)
        with self.assertRaisesRegex(RuntimeError, 'foreign'):
            PROBE.require_graph(graph, graph)

    async def test_missing_expected_node_times_out(self):
        graph = Graph([frame(nodes=[PROBE.PROBE], subscribers=[], matched=0)])
        with self.assertRaisesRegex(RuntimeError, 'did not stabilize'):
            await PROBE.wait_for_graph(graph, graph, timeout=.06, settle_s=.02, poll_s=.01)


if __name__ == '__main__':
    unittest.main()

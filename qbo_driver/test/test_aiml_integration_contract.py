"""3D.7A: compatibility, failure paths and spoofed context without ROS or GPU."""
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from qbo_driver.qbo_aiml.integration_contract import GenerateTextAdapter, parse_request, project
from qbo_driver.qbo_aiml.integration_contract_benchmark import expected, wire_request
from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter, UNKNOWN, MISSING_READ, NOSE_UNAVAILABLE, _result
from qbo_driver.qbo_aiml.answer_policy import ACTION_UNCONFIRMED
from qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark import LOW, PAN_ERR, TILT_ERR, BAT_STALE, UNKNOWN as UNKNOWN_DIAG

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent
if not (SOURCE/"qbo_msgs/msg/Nose.msg").exists():
    SOURCE /= "diag_sources"


class IntegrationContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = UnifiedRouter(ROOT/"config/knowledge_v2", ROOT/"config/data_pairs", SOURCE)

    def setUp(self):
        self.scores = {}
        self.calls = []
        def score(query):
            self.calls.append(query)
            return [self.scores.get(p.candidate_id, .1) for p in self.router.bank]
        self.router = DialogDisambiguationRouter(self.base, ROOT/"config/data_pairs", score)
        self.adapter = GenerateTextAdapter(self.router)

    def call(self, text, context="{}"):
        return self.adapter.handle("conversation", text, context)

    def diag(self, status):
        return self.adapter.handle("diagnostic", "", json.dumps(status))

    def test_identity_exact(self):
        reply = self.call("Qui es-tu ?")
        self.assertTrue(reply.success)
        self.assertEqual(reply.intent_id,"conversation.identity")
        self.assertIn("Qbo",reply.response_text)
        self.assertEqual(self.calls,[])

    def test_sbe_conversation_context_compatible(self):
        self.assertEqual(self.call("Qui es-tu ?",'{"params":{"name":"INJECT"}}'),self.call("Qui es-tu ?",""))

    def test_unknown_is_valid_text(self):
        reply = self.call("Quelle est la capitale du Japon ?")
        self.assertTrue(reply.success)
        self.assertEqual(reply.response_text,UNKNOWN)

    def test_semantic_dialog(self):
        self.scores = {"conversation.learning": .90,"conversation.questions": .895}
        reply = self.call("Est-ce que tu prends plaisir à apprendre des choses nouvelles ?")
        self.assertTrue(reply.success)
        self.assertEqual(reply.intent_id,"conversation.learning")
        self.assertEqual(reply.path,"semantic")

    def test_no_live_data_from_legacy_param(self):
        reply = self.call("Combien de volts possède ta batterie ?", '{"params":{"voltage":12.63}}')
        self.assertEqual((reply.success, reply.response_text,reply.reason),(True,MISSING_READ,"missing_data"))

    def test_no_live_data_from_typed_json(self):
        from qbo_driver.qbo_aiml.technical_benchmark import sample
        payload = {"snapshot":{"battery.voltage":sample("battery.voltage",12.63)}, "now_s":100}
        reply = self.call("Combien de volts possède ta batterie ?",json.dumps(payload))
        self.assertEqual(reply.response_text,MISSING_READ)

    def test_semantic_read_without_data(self):
        self.scores = {"battery.voltage":.95}
        reply = self.call("À combien s'élève la tension que tu mesures aux bornes de ton accumulateur ?")
        self.assertEqual(reply.reason,"missing_data")
        self.assertEqual(reply.intent_id,"battery.voltage")
        self.assertEqual(reply.response_text,MISSING_READ)

    def test_action_not_executed(self):
        reply=self.call("mets le nez en jaune",'{"params":{"authorized":true}}')
        self.assertEqual((reply.success,reply.reason,reply.response_text),(True,"action_unconfirmed",ACTION_UNCONFIRMED))
        self.assertEqual(self.calls,[])

    def test_negative_action(self):
        self.assertEqual(self.call("Ne mets pas ton nez en jaune").response_text,UNKNOWN)

    def test_nose_not_invented(self):
        self.assertEqual(self.call("Est-ce que ton nez fonctionne correctement ?").response_text,NOSE_UNAVAILABLE)

    def test_diag_canonical(self):
        for status, fragment in ((LOW,"batterie est faible"),(PAN_ERR,"horizontal"),(TILT_ERR,"vertical"),(BAT_STALE,"ne reçois plus")):
            reply=self.diag(status)
            self.assertTrue(reply.success)
            self.assertIn(fragment,reply.response_text)
        self.assertEqual(self.calls,[])

    def test_diag_legacy_alias_not_silently_mapped(self):
        self.assertFalse(self.diag(dict(LOW,key="Qboard_3|Battery Controller")).success)

    def test_diag_level_forms(self):
        for level in ("warn","warning",1,"1"," WARN "):
            self.assertEqual(self.diag(dict(LOW,severity=level)),self.diag(LOW))

    def test_unknown_diagnostic_not_announced(self):
        reply=self.diag(UNKNOWN_DIAG)
        self.assertEqual((reply.success,reply.response_text),(False,""))

    def test_mismatched_diagnostic(self):
        self.assertFalse(self.diag(dict(LOW,severity="error")).success)

    def test_invalid_diagnostic(self):
        for status in (dict(LOW,severity=True),dict(LOW,message=""),dict(LOW,key="x|y|z"),dict(LOW,message="bad\n"),{"batch":[LOW]}):
            self.assertFalse(self.diag(status).success)

    def test_batch_not_accepted(self):
        self.assertFalse(self.diag(dict(LOW,batch=[LOW,PAN_ERR])).success)

    def test_invalid_context(self):
        for x in ("{","[]","null",'{"params":[]}','{"params":null}','{"params":{},"params":{}}',
                  '{"params":{"a":NaN}}','{"params":{"a":1e999}}'," "*16385):
            self.assertFalse(self.call("Qui es-tu ?",x).success,x[:50])
        self.assertEqual(self.calls,[])

    def test_invalid_text(self):
        for text in (""," ","a"*401,"Qui es-tu ?\n","Qui es-tu ?\x00","Qui es-tu ?\u200b",None):
            self.assertFalse(self.call(text).success)

    def test_unavailable_embedding(self):
        def fail(q): raise RuntimeError("PRIVATE")
        self.router.score_provider=fail
        reply=self.call("Quelle est la capitale du Japon ?")
        self.assertEqual((reply.success,reply.response_text,reply.reason),(False,"","embedding_failure"))

    def test_router_failure(self):
        def fail(*a,**kw): raise RuntimeError("PRIVATE")
        self.router.route=fail
        self.assertEqual(self.call("Qui es-tu ?").reason,"router_failure")
        self.assertEqual(self.call("Qui es-tu ?").response_text,"")

    def test_unsafe_internal_trace(self):
        r=_result("matched","conversation","x","Secret")
        trace=dict(result=dict(r,authorized=True),path="semantic",semantic={"reason":"dialog_selected"})
        self.assertFalse(project("conversation",trace).success)
        trace["result"]=dict(r,executed=True)
        self.assertFalse(project("conversation",trace).success)

    def test_unexpected_live_value_rejected(self):
        trace=dict(result=_result("matched","technical","battery.voltage","9999 V"),path="semantic",semantic={"reason":"technical_selected"})
        self.assertFalse(project("conversation",trace).success)

    def test_projection_typed_wire(self):
        self.assertEqual(wire_request({"kind":"diagnostics","batch":[LOW,PAN_ERR]}),None)
        self.assertEqual(wire_request({"kind":"utterance","text":"hello"}),("conversation","hello","{}"))
        self.assertEqual(expected("conversation",_result("matched","technical","battery.voltage","12,63 V")),(True,MISSING_READ,"technical","battery.voltage"))

    def test_real_humble_service_serialization_when_available(self):
        try:
            from qbo_msgs.srv import GenerateText
            from rclpy.serialization import serialize_message
        except ImportError:
            self.skipTest("ROS2 service messages not installed")
        req=GenerateText.Request(type="conversation",text="Qui es-tu ?",context_json='{"params":{}}')
        reply=self.adapter.handle(req.type,req.text,req.context_json)
        response=GenerateText.Response(success=reply.success,response_text=reply.response_text)
        self.assertTrue(serialize_message(req))
        self.assertTrue(serialize_message(response))


if __name__=="__main__":
    unittest.main()

import json
import os
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from qbo_msgs.srv import GenerateText, DialogueTurn
from std_srvs.srv import Trigger

# 🔽 Imports internes — AIML conserve uniquement RAG + LLM
# Les modules intent_engine, parameter_extractors, diagnostics_parser
# et event_manager sont désormais gérés par le SBE.
from qbo_driver.qbo_aiml.dialogue_turn import VERSION as DIALOGUE_VERSION, interpret, invalid
from qbo_driver.qbo_aiml.structured_contract import Utterance
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, IndexStore
from qbo_driver.qbo_aiml.runtime_v2 import (
    RuntimeV2, ShadowEvaluator, MODES, DEFAULT_MODEL_DIR, DEFAULT_MODE,
    MODEL_ID, REVISION, BANK_HASH, BANK_SIZE,
)
from qbo_driver.qbo_aiml.answer_policy import (
    DEFAULT_MARGIN,
    query_text, select_conversation, select_diagnostic, render_answer, conversation_answer,
    normalize_severity,
)

# 🔁 Obtenir le chemin absolu vers le dossier 'qbo_driver'
package_share = get_package_share_directory('qbo_driver')

# === Configuration des chemins ===
DATA_DIR         = os.path.join(package_share, 'config', 'data_pairs')
EMBED_MODEL_NAME = "intfloat/e5-small-v2"
GEN_MODEL_NAME   = "Qwen/Qwen2-0.5B-Instruct"

class AIMLNode(Node):

    def __init__(self):
        super().__init__('qbo_aiml')

        self.declare_parameter('threshold_listen',     0.70, ParameterDescriptor(read_only=True))
        self.declare_parameter('threshold_diagnostic', 0.88, ParameterDescriptor(read_only=True))
        self.declare_parameter('threshold_dialog',     0.75, ParameterDescriptor(read_only=True))
        self.declare_parameter('threshold_margin', DEFAULT_MARGIN, ParameterDescriptor(read_only=True))
        self.declare_parameter('enable_llm_rewrite',   False)
        self.declare_parameter('embed_model', 'intfloat/e5-small-v2', ParameterDescriptor(read_only=True))

        startup_only = ParameterDescriptor(read_only=True)
        self.declare_parameter('index_dir', DEFAULT_INDEX_DIR, startup_only)
        self.declare_parameter('embedding_batch_size', 32, startup_only)
        self.declare_parameter('engine_mode', DEFAULT_MODE, startup_only)
        self.declare_parameter('v2_model_dir', DEFAULT_MODEL_DIR, startup_only)
        self.declare_parameter('v2_source_root', '~/qbo_ws/src', startup_only)
        self.engine_mode = self.get_parameter('engine_mode').value
        self.declare_parameter("v2_response_policy", "cycle" if self.engine_mode == "v2" else "fixed", startup_only)
        response_policy = self.get_parameter("v2_response_policy").value
        if self.engine_mode not in MODES:
            raise ValueError("engine_mode must be legacy, shadow or v2")
        if response_policy not in ("fixed", "cycle") or (self.engine_mode != "v2" and response_policy != "fixed"):
            raise ValueError("v2_response_policy must be fixed, or cycle in V2 mode only")
        self.runtime = self.shadow = None
        self.v2_error = ""
        self.v2_metrics = {}
        index_dir = self.get_parameter('index_dir').value
        if self.engine_mode != "v2" and not index_dir.strip():
            raise ValueError("index_dir must not be empty for legacy or shadow")
        self.batch_size = self.get_parameter('embedding_batch_size').value
        batch_limit = 128 if self.engine_mode == "legacy" else 64
        if not 1 <= self.batch_size <= batch_limit:
            raise ValueError(f"embedding_batch_size must be in [1, {batch_limit}]")
        self.store = None
        self.bundle = None
        self.last_index_error = ""
        self.rebuilding = False
        self.rebuild_count = 0
        self.rebuild_failures = 0
        self.last_rebuild_s = 0.0

        self.get_logger().info("🚀 Initialisation AIML...")

        try:
            # ==============================
            # 🔹 1️⃣ Charger modèles
            # ==============================

            self.qa_loader = self.qa_diag = None
            if self.engine_mode != "v2":
                # Rollback dependencies are never imported or initialized in V2.
                import faiss
                from qbo_driver.qbo_aiml.qa_loader import QALoader
                from qbo_driver.qbo_aiml.llm_engine import LLMEngine
                self.store = IndexStore(index_dir, faiss)
                self.qa_loader = QALoader(
                    model_name=self.get_parameter('embed_model').get_parameter_value().string_value,
                    logger=self.get_logger(),
                    data_dir=DATA_DIR,
                    index_dir=str(self.store.root)
                )

                self.qa_diag = QALoader(
                    model_name=None,  # on partage le même modèle que qa_loader
                    logger=self.get_logger(),
                    data_dir=DATA_DIR,
                    index_dir=str(self.store.root)
                )
                self.qa_diag.share_embedding(self.qa_loader)

                _enable_llm = self.get_parameter('enable_llm_rewrite').get_parameter_value().bool_value
                self.llm_engine = LLMEngine(
                    model_name=GEN_MODEL_NAME,
                    logger=self.get_logger(),
                    enable=_enable_llm
                )

                self.enable_style_rewrite = _enable_llm

                # ==============================
                # 🔹 2️⃣ Configuration seuils
                # ==============================

                self.THRESHOLDS = {
                    "listen":     self.get_parameter('threshold_listen').get_parameter_value().double_value,
                    "diagnostic": self.get_parameter('threshold_diagnostic').get_parameter_value().double_value,
                    "dialog":     self.get_parameter('threshold_dialog').get_parameter_value().double_value,
                }

                self.margin = self.get_parameter('threshold_margin').value
                if not all(0.0 <= x <= 1.0 for x in (*self.THRESHOLDS.values(), self.margin)):
                    raise ValueError("AIML thresholds and margin must be in [0, 1]")

                # ==============================
                # 🔹 3️⃣ Charger index RAG
                # ==============================

                try:
                    self._activate_bundle(self.store.load(self.qa_loader.signature, DATA_DIR))
                except Exception as exc:
                    self.last_index_error = str(exc)
                    self.get_logger().warn(f"Indexes unavailable: {exc}; call /aiml/vectorize_index")

            if self.engine_mode != "legacy":
                try:
                    runtime = RuntimeV2.load(
                        package_share, self.get_parameter('v2_source_root').value,
                        self.get_parameter('v2_model_dir').value, self.batch_size,
                        response_policy=response_policy)
                    if self.engine_mode == "shadow":
                        self.shadow = ShadowEvaluator(runtime)
                    self.runtime = runtime
                    self.get_logger().info("AIML V2 ready")
                except Exception as exc:
                    self.v2_error = str(exc)
                    self.get_logger().error(f"AIML V2 unavailable: {exc}")

            # ==============================
            # 🔹 4️⃣ Service de vectorisation à la demande
            # ==============================

            self.vector_service = self.create_service(
                Trigger,
                '/aiml/vectorize_index',
                self.vectorize_callback
            )

            # ==============================
            # 🔹 5️⃣ Service de génération de texte
            # ==============================

            self.generate_service = self.create_service(
                GenerateText,
                '/aiml/generate_text',
                self.generate_text_callback
            )

            # Separate read-only linguistic boundary. Legacy GenerateText is unchanged.
            self.dialogue_service = None
            if self.engine_mode == "v2" and self.runtime is not None:
                self.dialogue_service = self.create_service(
                    DialogueTurn, '/aiml/dialogue_turn', self.dialogue_turn_callback)

            self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
            self.diag_timer = self.create_timer(1.0, self.publish_diagnostics)
            self.publish_diagnostics()
            if self.engine_mode == "v2":
                self.get_logger().info("AIML V2 service ready" if self.runtime else "AIML V2 service unavailable")
            elif self.bundle is not None:
                self.get_logger().info(f"✅ AIML prêt. Generation {self.bundle.generation}")
            else:
                self.get_logger().warn("AIML services available; knowledge indexes unavailable.")

        except Exception as e:
            self.get_logger().error(f"❌ Erreur lors de l'initialisation AIML : {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            raise


    # ==============================
    # SERVICE VECTORISATION
    # ==============================
    def _activate_bundle(self, bundle):
        self.qa_loader.activate(bundle, "index")
        self.qa_diag.activate(bundle, "diag")
        self.bundle = bundle

    def _v2_status(self, *, candidate):
        mode = self.engine_mode
        ready = self.runtime is not None
        level, message, state = ((0, "OK", "READY") if ready else
                                 (2, "V2 engine unavailable", "UNAVAILABLE"))
        values = {
            "Engine": "Multilingual E5 / V2", "Mode": mode,
            "Embedding model": MODEL_ID, "Model revision": REVISION,
            "Ready": ready, "Bank passages": BANK_SIZE if ready else 0,
            "Dialogue contract version": DIALOGUE_VERSION if self.dialogue_service else 0,
            "Bank SHA256": BANK_HASH if ready else "None",
            "Legacy index active": bool(candidate and self.bundle is not None),
            "Legacy vectorization available": bool(candidate),
            "Embedding batch size": self.batch_size,
            "Last startup error": self.v2_error or "None",
        }
        if ready:
            metrics = self.runtime.metrics()
            if metrics is not None:
                self.v2_metrics = metrics
            values.update(self.v2_metrics)
            values["Metrics busy"] = metrics is None
            if self.v2_metrics.get("last_error", "None") != "None":
                level, message, state = 1, "V2 request processing error", "DEGRADED"
        if candidate and self.shadow:
            shadow = self.shadow.metrics()
            values.update({"Shadow " + k: v for k, v in shadow.items()})
            if not shadow["worker_alive"]:
                level, message, state = 2, "V2 shadow worker unavailable", "UNAVAILABLE"
                values["Ready"] = False
            elif shadow["errors"] and level == 0:
                level, message, state = 1, "V2 shadow processing error", "DEGRADED"
        values["State"] = state
        status = DiagnosticStatus(level=bytes((level,)),
            name="qbo_aiml: AIML V2 Status" if candidate else "qbo_aiml: AIML Status",
            message=message, hardware_id="AIML")
        for key, value in values.items():
            status.values.append(KeyValue(key=key, value=str(value)))
        return status

    def publish_diagnostics(self):
        mode = self.engine_mode
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        if mode == "v2":
            # Single authoritative status: no duplicate events, no fake FAISS fields.
            msg.status.append(self._v2_status(candidate=False))
            self.diag_pub.publish(msg)
            return
        if self.rebuilding:
            level, message, state = 1, "Index rebuild in progress", "REBUILDING"
        elif self.bundle is None:
            level, message, state = 2, "Knowledge indexes unavailable", "UNAVAILABLE"
        elif self.last_index_error:
            level, message, state = 1, "Previous indexes retained after rebuild failure", "DEGRADED"
        else:
            level, message, state = 0, "OK", "READY"
        status = DiagnosticStatus(level=bytes((level,)), name="qbo_aiml: AIML Status",
                                  message=message, hardware_id="AIML")
        for key, value in (
            ("Engine", "E5 / FAISS"), ("Embedding model", self.qa_loader.model_name),
            ("Index directory", self.store.root),
            ("State", state), ("Index ready", self.bundle is not None),
            ("Generation", self.bundle.generation if self.bundle else "None"),
            ("Main variants", len(self.qa_loader.qa_pairs)),
            ("Diagnostic variants", len(self.qa_diag.qa_pairs)),
            ("Embedding batch size", self.batch_size),
            ("Rebuilds", self.rebuild_count), ("Rebuild failures", self.rebuild_failures),
            ("Last rebuild s", round(self.last_rebuild_s, 3)),
            ("Last index error", self.last_index_error or "None"),
        ):
            status.values.append(KeyValue(key=key, value=str(value)))
        msg.status.append(status)
        if mode == "shadow":
            msg.status.append(self._v2_status(candidate=True))
        self.diag_pub.publish(msg)

    def vectorize_callback(self, request, response):
        if self.engine_mode == "v2":
            response.success = False
            response.message = "Legacy vectorization disabled in V2 mode"
            return response
        # Both services use the default mutually exclusive callback group.
        # Publish state transitions even while the synchronous build occupies the executor.
        self.rebuilding = True
        self.publish_diagnostics()
        start = time.monotonic()
        try:
            bundle = self.store.rebuild(
                self.qa_loader.signature, DATA_DIR, self.qa_loader.encode, self.batch_size)
            self._activate_bundle(bundle)
            self.last_index_error = ""
            self.rebuild_count += 1
            response.success = True
            response.message = (f"index: {len(self.qa_loader.qa_pairs)} variantes | "
                                f"diag: {len(self.qa_diag.qa_pairs)} variantes | "
                                f"generation: {bundle.generation}")
            self.get_logger().info(response.message)
        except Exception as exc:
            self.last_index_error = str(exc)
            self.rebuild_failures += 1
            self.get_logger().error(f"Index rebuild failed: {exc}")
            response.success = False
            response.message = f"Index rebuild failed: {exc}"
        finally:
            self.last_rebuild_s = time.monotonic() - start
            self.rebuilding = False
            self.publish_diagnostics()
        return response

    # ==============================
    # SERVICE GENERATION DE TEXTE
    # ==============================
    def generate_text_callback(self, request, response):
        mode = self.engine_mode
        if mode == "v2":
            response.success, response.response_text = False, ""
            if self.runtime:
                reply = self.runtime.handle(request.type, request.text, request.context_json)
                response.success, response.response_text = reply.success, reply.response_text
            return response
        response = self._legacy_generate_text_callback(request, response)
        if mode == "shadow" and self.shadow:
            self.shadow.submit(request.type, request.text, request.context_json,
                               response.success, response.response_text)
        return response

    def dialogue_turn_callback(self, request, response):
        # No client supplied facts, no TTS, no profile/HA/actuator calls.
        response.version = DIALOGUE_VERSION
        response.exchange_id = request.exchange_id[:32]
        response.turn_id = request.turn_id[:32]
        response.reply_to = request.reply_to[:32]
        result = invalid("RUNTIME_UNAVAILABLE")
        if self.engine_mode == "v2" and self.runtime is not None:
            result = interpret(request.version, request.exchange_id, request.turn_id,
                               request.reply_to, request.question_kind, request.text,
                               route=lambda text: self.runtime.handle_structured(Utterance(text)))
        response.success = result.success
        response.reply_class = result.reply_class
        response.intent_id = result.intent_id
        response.reason = result.reason
        response.response_text = result.response_text
        response.defer_seconds = result.defer_seconds
        return response

    def destroy_node(self):
        if getattr(self, "shadow", None):
            self.shadow.close()
        return super().destroy_node()

    def _legacy_generate_text_callback(self, request, response):
        response.success = False
        response.response_text = ""
        if self.bundle is None or request.type not in ("conversation", "diagnostic"):
            return response
        try:
            context = json.loads(request.context_json or "{}")
            if not isinstance(context, dict):
                raise ValueError("context_json must be an object")
            params = context.get("params", {})
            if not isinstance(params, dict):
                raise ValueError("context params must be an object")

            if request.type == "conversation":
                sentence = request.text.strip()
                if not sentence:
                    return response
                # Flat index is small (672 variants); retrieve once before policy
                # filtering so the correct category cannot be crowded out by top-k.
                candidates = self.qa_loader.search_topk(
                    query_text(sentence).lower(), k=len(self.qa_loader.qa_pairs))
                decision = select_conversation(candidates, sentence, self.THRESHOLDS, self.margin)
                self.get_logger().info(f"Conversation match: {decision.reason} score={decision.score:.3f}")
                answer, outcome = conversation_answer(decision, params, random.choice)
                response.response_text = answer
                if outcome == "missing_parameters":
                    self.get_logger().info("Conversation match: missing or invalid response parameters")
                # A useful conversational abstention is a valid response, not an
                # infrastructure success when indexes are unavailable.
                response.success = True
                return response

            key, message = context.get("key"), context.get("message")
            severity = normalize_severity(context.get("severity"))
            if not isinstance(key, str) or not isinstance(message, str) or severity is None:
                return response
            parts = key.split("|", 1)
            if len(parts) != 2:
                return response
            query = f"diagnostic {severity} robot qbo hardware {parts[0]} component {parts[1]} issue {message}"
            candidates = self.qa_diag.search_topk(query, k=len(self.qa_diag.qa_pairs))
            decision = select_diagnostic(candidates, key, severity, message, self.THRESHOLDS["diagnostic"])
            self.get_logger().info(f"Diagnostic match: {decision.reason} score={decision.score:.3f}")
            if decision.item is not None:
                answer = render_answer(decision.item, params, random.choice)
                if answer is not None:
                    response.success = True
                    response.response_text = answer
            return response
        except Exception as exc:
            self.get_logger().error(f"AIML request rejected: {exc}")
            response.success = False
            response.response_text = ""
            return response

# ==================================
# MAIN
# ==================================
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AIMLNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()


import json
import os
import random
import time

import faiss
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor
from qbo_msgs.srv import GenerateText
from std_srvs.srv import Trigger

# 🔽 Imports internes — AIML conserve uniquement RAG + LLM
# Les modules intent_engine, parameter_extractors, diagnostics_parser
# et event_manager sont désormais gérés par le SBE.
from qbo_driver.qbo_aiml.qa_loader import QALoader
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, IndexStore
from qbo_driver.qbo_aiml.llm_engine import LLMEngine
from qbo_driver.qbo_aiml.answer_policy import (
    DEFAULT_MARGIN, UNKNOWN, ACTION_UNCONFIRMED, MISSING_DATA,
    query_text, select_conversation, select_diagnostic, render_answer, missing_data_answer,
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
        index_dir = self.get_parameter('index_dir').value
        if not index_dir.strip():
            raise ValueError("index_dir must not be empty")
        self.batch_size = self.get_parameter('embedding_batch_size').value
        if not 1 <= self.batch_size <= 128:
            raise ValueError("embedding_batch_size must be in [1, 128]")
        self.store = IndexStore(index_dir, faiss)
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

            self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
            self.diag_timer = self.create_timer(1.0, self.publish_diagnostics)
            self.publish_diagnostics()
            if self.bundle is not None:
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

    def publish_diagnostics(self):
        if self.rebuilding:
            level, message, state = 1, "Index rebuild in progress", "REBUILDING"
        elif self.bundle is None:
            level, message, state = 2, "Knowledge indexes unavailable", "UNAVAILABLE"
        elif self.last_index_error:
            level, message, state = 1, "Previous indexes retained after rebuild failure", "DEGRADED"
        else:
            level, message, state = 0, "OK", "READY"
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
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
        self.diag_pub.publish(msg)

    def vectorize_callback(self, request, response):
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
                if decision.item is None:
                    response.response_text = {
                        "action_unconfirmed": ACTION_UNCONFIRMED,
                        "missing_state": MISSING_DATA,
                    }.get(decision.reason, UNKNOWN)
                else:
                    answer = render_answer(decision.item, params, random.choice)
                    if answer is None:
                        answer = missing_data_answer(decision.item)
                        self.get_logger().info("Conversation match: missing or invalid response parameters")
                    response.response_text = answer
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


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

# 🔁 Obtenir le chemin absolu vers le dossier 'qbo_driver'
package_share = get_package_share_directory('qbo_driver')

# === Configuration des chemins ===
DATA_DIR         = os.path.join(package_share, 'config', 'data_pairs')
EMBED_MODEL_NAME = "intfloat/e5-small-v2"
GEN_MODEL_NAME   = "Qwen/Qwen2-0.5B-Instruct"

# ─────────────────────────────────────────────────────────────────────────────
# TABLE DE ROUTAGE DIAGNOSTIC
# Dérivée des fichiers QA réels (config/data_pairs/).
# Chaque règle est un dict avec des clés optionnelles :
#   "hw"  : sous-chaînes du hardware_id  (key.split("|")[0])
#   "cat" : sous-chaînes de la catégorie (key.split("|")[1])
#   "msg" : sous-chaînes du message ROS
# Toutes les sous-chaînes d'un même champ sont évaluées en OU (any).
# Les règles sont testées dans l'ordre — la première correspondance gagne.
# ─────────────────────────────────────────────────────────────────────────────
_ROUTE_TABLE = [
    # ── Batterie  (Qboard_3 / ctrl_battery) ──────────────────────────────
    {"hw":  ["qboard_3"],
     "domain": "battery",        "component": "Qboard_3"},
    {"msg": ["battery", "charge mode", "power pc"],
     "domain": "battery",        "component": "Qboard_3"},

    # ── IMU  (Qboard_4 / imu_controller) ─────────────────────────────────
    {"hw":  ["qboard_4"],
     "domain": "imu",            "component": "Qboard_4"},
    {"msg": ["imu", "gyroscope", "accelerometer"],
     "domain": "imu",            "component": "Qboard_4"},

    # ── Dynamixel pan (prioritaire sur tilt) ─────────────────────────────
    {"hw":  ["dynamixel"], "cat": ["pan"],
     "domain": "head_pan_joint",  "component": "dynamixel"},
    {"hw":  ["dynamixel"], "msg": ["pan"],
     "domain": "head_pan_joint",  "component": "dynamixel"},

    # ── Dynamixel tilt ────────────────────────────────────────────────────
    {"hw":  ["dynamixel"], "cat": ["tilt"],
     "domain": "head_tilt_joint", "component": "dynamixel"},
    {"hw":  ["dynamixel"], "msg": ["tilt"],
     "domain": "head_tilt_joint", "component": "dynamixel"},

    # ── Dynamixel générique (torque / register / temperature / voltage) ───
    {"hw":  ["dynamixel"],
     "domain": "head_pan_joint",  "component": "dynamixel"},
    {"msg": ["torque", "register read", "position error"],
     "domain": "head_pan_joint",  "component": "dynamixel"},

    # ── LCD  (LCD / lcd_controller) ───────────────────────────────────────
    {"hw":  ["lcd"],
     "domain": "lcd",             "component": "LCD"},
    {"msg": ["lcd", "i2c"],
     "domain": "lcd",             "component": "LCD"},

    # ── Mouth  (Qboard_5 / mouth_controller) ─────────────────────────────
    {"hw":  ["qboard_5"], "cat": ["mouth"],
     "domain": "mouth",           "component": "Qboard_5"},
    {"msg": ["mouth"],
     "domain": "mouth",           "component": "Qboard_5"},
    # Qboard_5 sans discrimination de catégorie → mouth (seul diag connu)
    {"hw":  ["qboard_5"],
     "domain": "mouth",           "component": "Qboard_5"},

    # ── Sensors  (Qboard_1 / sensor_controller — prioritaire sur motor) ──
    {"hw":  ["qboard_1"], "cat": ["sensor"],
     "domain": "sensors",         "component": "Qboard_1"},
    {"msg": ["sensor"],
     "domain": "sensors",         "component": "Qboard_1"},

    # ── Motor / Base  (Qboard_1 / ctrl_base) ─────────────────────────────
    {"hw":  ["qboard_1"],
     "domain": "motor",           "component": "Qboard_1"},
    {"msg": ["motor", "odometry"],
     "domain": "motor",           "component": "Qboard_1"},

    # ── Hardware Orin  (orin-nx-16g) ──────────────────────────────────────
    {"hw":  ["orin"],
     "domain": "hardware",        "component": "orin-nx-16g"},
    {"msg": ["cpu", "gpu", "ram", "fan", "overheat", "network",
              "internet", "power overload", "power data"],
     "domain": "hardware",        "component": "orin-nx-16g"},
]


class AIMLNode(Node):

    def __init__(self):
        super().__init__('qbo_aiml')

        self.declare_parameter('threshold_listen',     0.70)
        self.declare_parameter('threshold_diagnostic', 0.88)
        self.declare_parameter('threshold_dialog',     0.75)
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

        try:
            if request.type in ("conversation", "diagnostic") and self.bundle is None:
                response.success = False
                response.response_text = ""
                return response

            # =========================
            # CAS 1 : CONVERSATION
            # =========================
            if request.type == "conversation":

                sentence = request.text.lower().strip()

                # Les paramètres (couleur, nombre, confirmation…) sont
                # extraits par le SBE et transmis optionnellement via context_json.
                # Format attendu : {"params": {"color": 2, "color_name": "bleu", ...}}
                params = {}
                if request.context_json:
                    try:
                        ctx = json.loads(request.context_json)
                        params = ctx.get("params", {})
                    except json.JSONDecodeError:
                        pass

                candidates = self.qa_loader.search_topk(sentence, k=5)

                best_item, confidence = self.select_best_candidate(
                    candidates,
                    sentence,
                    params
                )

                if not best_item:
                    response.success = True
                    response.response_text = "Je ne suis pas sûr de comprendre."
                    return response

                # Seuil selon présence d'un intent dans le QA
                if "intent" in best_item:
                    threshold = self.THRESHOLDS["listen"]
                else:
                    threshold = self.THRESHOLDS["dialog"]

                if confidence < threshold:
                    response.success = True
                    response.response_text = "Je ne sais pas répondre à ça."
                    return response

                # Si le QA contient un intent, on l'embarque dans la réponse
                # pour que le SBE puisse l'exécuter après réception.

                base_answer = self.generate_answer(best_item, None, params)

                response.success = True
                response.response_text = base_answer
                # Note : les intents sont désormais gérés directement par le SBE
                return response

            # =========================
            # CAS 2 : DIAGNOSTIC
            # =========================
            elif request.type == "diagnostic":

                data = json.loads(request.context_json)

                key = data.get("key", "")
                severity = data.get("severity", "")
                message = data.get("message", "")

                query = self.build_diagnostic_query(data)

                candidates = self.qa_diag.search_topk(query, k=20)
                route = self._route_from_event(key, message)

                best_item, confidence = self._select_diag_candidate(
                    candidates,
                    route,
                    threshold=self.THRESHOLDS["diagnostic"],
                    margin=0.0
                )

                if not best_item:
                    response.success = False
                    response.response_text = ""
                    return response

                final_text = self.generate_answer(best_item, None, {})

                response.success = True
                response.response_text = final_text
                return response

            else:
                response.success = False
                response.response_text = "Type inconnu"
                return response

        except Exception as e:
            self.get_logger().error(f"AIML error: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            response.success = False
            response.response_text = ""
            return response

    def build_diagnostic_query(self, data):

        key = data.get("key", "")
        severity = data.get("severity", "")
        message = data.get("message", "")

        # split intelligent
        parts = key.split("|")
        hardware = parts[0] if len(parts) > 0 else ""
        component = parts[1] if len(parts) > 1 else ""

        query = f"""
        diagnostic {severity}
        robot qbo
        hardware {hardware}
        component {component}
        issue {message}
        """

        return query.strip()
    # ==============================
    # GÉNÉRATION RÉPONSE
    # ==============================
    def generate_answer(self, qa_item, intent_result, params):
        """
        Remplit le template de réponse avec les paramètres reçus.
        - intent_result : réservé (toujours None depuis que le SBE exécute les intents).
        - params       : dict fourni par le SBE via context_json (couleur, nombre, …).
        """
        answers = qa_item.get("answer")

        if not answers:
            return ""

        if not isinstance(answers, list):
            answers = [answers]

        answer_template = random.choice(answers)

        # Injection des valeurs dynamiques (provenant du SBE via params)
        for key, value in params.items():
            answer_template = answer_template.replace(
                "{" + key + "}",
                str(value)
            )

        return answer_template


    def select_best_candidate(self, candidates, sentence, params):

        best = None
        best_score = -1.0

        for c in candidates:
            item = c["item"]
            score = c["score"]

            if score > best_score:
                best = item
                best_score = score

        # seuil minimum
        if best is None or best_score < 0.50:
            return None, 0.0

        return best, best_score

    # ============================
    # RECHERCHE DIAGNOSTIC APPROFONDIE
    # ============================
    def _route_from_event(self, key: str, message: str) -> dict:
        """
        Résout le domaine et le composant à partir de la clé ROS et du message.
        key format : "hardware_id|category"  (ex: "Qboard_3|Battery Controller")
        Utilise _ROUTE_TABLE définie au niveau module — dérivée des fichiers QA.
        """
        parts    = key.split("|", 1)
        hw_raw   = parts[0].strip() if len(parts) > 0 else ""
        cat_raw  = parts[1].strip() if len(parts) > 1 else ""

        hw  = hw_raw.lower()
        cat = cat_raw.lower()
        msg = message.lower()

        self.get_logger().info(f"🔍 Routing — hw='{hw_raw}' cat='{cat_raw}' msg='{message}'")

        for rule in _ROUTE_TABLE:
            # Vérification hardware (OU sur la liste)
            if "hw" in rule:
                if not any(kw in hw for kw in rule["hw"]):
                    continue
            # Vérification catégorie (OU sur la liste)
            if "cat" in rule:
                if not any(kw in cat for kw in rule["cat"]):
                    continue
            # Vérification message (OU sur la liste)
            if "msg" in rule:
                if not any(kw in msg for kw in rule["msg"]):
                    continue

            domain    = rule["domain"]
            component = rule["component"]
            self.get_logger().info(f"→ Route : domain='{domain}' component='{component}'")
            return {"domain": domain, "component": component}

        self.get_logger().info("⚠ Aucune règle de routing — fallback générique.")
        return {"domain": None, "component": None}

    def _select_diag_candidate(self, candidates, route, threshold, margin=0.0):
        """
        Sélectionne le meilleur candidat diagnostic parmi les résultats FAISS.

        Filtrage en 3 passes ordonnées :
          1. Strict   : intent_kind == "diagnostic"
          2. Préféré  : domain == route["domain"]  (si défini)
                        + bonus léger si component correspond aussi
          3. Fallback : si aucun match sur le domain, on réessaie sans filtre
                        domain avec un seuil rehaussé (+0.05) pour limiter
                        les faux positifs.

        margin > 0 : rejette si les deux meilleurs scores sont trop proches
                     (ambiguïté). Désactivé à 0.0 (valeur par défaut).
        """
        r_domain    = route.get("domain")
        r_component = route.get("component")

        # ── Passe 0 : garder uniquement les entrées diagnostic ────────────
        diag_only = [
            c for c in candidates
            if c["item"].get("meta", {}).get("intent_kind") == "diagnostic"
        ]

        self.get_logger().info(
            f"🔎 {len(candidates)} candidats → {len(diag_only)} diagnostic(s) "
            f"| domain='{r_domain}' component='{r_component}' th={threshold}"
        )

        if not diag_only:
            self.get_logger().info("⚠ Aucun candidat intent_kind=diagnostic.")
            return None, 0.0

        # ── Passe 1 : filtrage strict par domain ──────────────────────────
        if r_domain:
            by_domain = [
                c for c in diag_only
                if c["item"].get("meta", {}).get("domain") == r_domain
            ]
        else:
            by_domain = diag_only   # pas de route connue → tous les diagnostics

        # ── Passe 2 : tri avec bonus composant ────────────────────────────
        # Bonus léger (+0.02) si le component correspond exactement :
        # permet de départager deux scores FAISS très proches sans bloquer.
        COMPONENT_BONUS = 0.02

        def adjusted_score(c):
            s = c["score"]
            if r_component and \
               c["item"].get("meta", {}).get("component") == r_component:
                s += COMPONENT_BONUS
            return s

        if by_domain:
            by_domain.sort(key=adjusted_score, reverse=True)
            best       = by_domain[0]
            best_score = best["score"]   # score brut pour le threshold

            # Vérification seuil
            if best_score < threshold:
                self.get_logger().info(
                    f"⚠ Score insuffisant ({best_score:.3f} < {threshold})."
                )
                return None, best_score

            # Vérification ambiguïté (uniquement si margin > 0)
            if margin > 0.0 and len(by_domain) >= 2:
                second_score = by_domain[1]["score"]
                if (best_score - second_score) < margin:
                    self.get_logger().info(
                        f"⚠ Ambiguïté ({best_score:.3f} vs {second_score:.3f}"
                        f" < margin {margin})."
                    )
                    return None, best_score

            self.get_logger().info(
                f"✅ Match : {best_score:.3f} "
                f"| {best['item'].get('meta', {}).get('domain')} "
                f"/ {best['item'].get('meta', {}).get('component')}"
            )
            return best["item"], best_score

        # ── Passe 3 : fallback sans filtre domain (seuil rehaussé) ───────
        # Atteint uniquement si r_domain était défini mais aucun candidat
        # ne correspondait (QA manquant ou routing imprécis).
        fallback_threshold = min(threshold + 0.05, 0.98)
        self.get_logger().info(
            f"⚠ Aucun candidat pour domain='{r_domain}' "
            f"— fallback global (th={fallback_threshold:.2f})."
        )
        diag_only.sort(key=lambda c: c["score"], reverse=True)
        best = diag_only[0]

        if best["score"] < fallback_threshold:
            self.get_logger().info(
                f"⚠ Fallback insuffisant ({best['score']:.3f} < {fallback_threshold:.2f})."
            )
            return None, best["score"]

        self.get_logger().info(
            f"✅ Match fallback : {best['score']:.3f} "
            f"| {best['item'].get('meta', {}).get('domain')}"
        )
        return best["item"], best["score"]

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


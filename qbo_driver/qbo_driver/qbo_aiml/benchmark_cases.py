"""Frozen Phase 3B scenarios. Synthetic context values, never live telemetry."""

def conversation(group, query, variant=None, kind="conversation", domain="dialog",
                 outcome="matched", params=None, alternatives=()):
    return dict(group=group, query=query, variant=variant, kind=kind, domain=domain,
                outcome=outcome, params=params or {}, alternatives=alternatives)


def diagnostic(key, severity, message, domain=None):
    return dict(group="diagnostic", key=key, severity=severity, message=message,
                query=f"diagnostic {severity} robot qbo hardware {key.split('|')[0]} "
                      f"component {key.split('|')[1]} issue {message}",
                variant=message if domain else None, kind="diagnostic", domain=domain,
                outcome="matched" if domain else "abstain", params={}, alternatives=())


def get(group, query, variant, params=None, domain="battery", outcome="matched"):
    return conversation(group, query, variant, "get", domain, outcome, params)


CASES = (
    # 10 known formulations — controls, not evidence of generalization.
    conversation("exact", "tu es patient", "Tu es patient ?"),
    conversation("exact", "tu aimes la musique", "tu aimes la musique"),
    conversation("exact", "tu es optimiste", "Tu es optimiste ?"),
    conversation("exact", "tu as un mantra", "tu as un mantra"),
    conversation("exact", "tu te vexes", "Tu te vexes ?"),
    get("exact", "quelle est la capacite batterie", "quelle est la capacite batterie", {"capacity":10}),
    get("exact", "quel est le type de batterie", "quel est le type de batterie", {"type":"LiFePO4"}),
    get("exact", "quelle est la couleur du nez", "quelle est la couleur du nez", {"color_name":"bleu"}, "nose"),
    get("exact", "quel est le mode de charge", "quel est le mode de charge", {"charge_mode":"batterie"}),
    conversation("exact", "quelles couleurs sont disponibles pour le nez", "quelles couleurs sont disponibles pour le nez", "explain", "nose"),
    # 20 novel conversation paraphrases; alternatives explicitly equivalent.
    conversation("paraphrase", "Sais-tu patienter longtemps sans t'agacer ?", "Tu es patient ?"),
    conversation("paraphrase", "Les morceaux de musique te plaisent-ils ?", "tu aimes la musique"),
    conversation("paraphrase", "Vois-tu plutôt le bon côté des choses ?", "Tu es optimiste ?"),
    conversation("paraphrase", "As-tu une devise qui te guide au quotidien ?", "tu as un mantra"),
    conversation("paraphrase", "Prends-tu mal les remarques des gens ?", "Tu te vexes ?"),
    conversation("paraphrase", "Est-ce que les petites surprises te font plaisir ?", "tu aimes les surprises"),
    conversation("paraphrase", "Comment réagis-tu quand tu commets une erreur ?", "tu peux te tromper"),
    conversation("paraphrase", "Que fais-tu quand une question dépasse tes connaissances ?", "quand tu ne sais pas répondre"),
    conversation("paraphrase", "Est-ce que tu apprécies la présence des bêtes ?", "Tu aimes les animaux ?"),
    conversation("paraphrase", "Supportes-tu bien les moments de solitude et d'ennui ?", "tu t'ennuies parfois"),
    conversation("paraphrase", "Est-ce que tu as une préférence entre les chiens et les chats ?", "tu préfères les chats ou les chiens"),
    conversation("paraphrase", "Est-ce que le monde de la lecture t'intéresse ?", "tu lis des livres"),
    conversation("paraphrase", "Quel genre de cinéma te plaît ?", "quel est ton film préféré"),
    conversation("paraphrase", "Aimerais-tu devenir un compagnon encore meilleur ?", "tu as un rêve", alternatives=("tu as des objectifs",)),
    conversation("paraphrase", "Est-ce que les émotions humaines t'intéressent ?", "Tu comprends les émotions ?"),
    conversation("paraphrase", "Est-ce que tu es capable de faire preuve de discrétion ?", "tu gardes les secrets", alternatives=("Tu peux garder un secret ?",)),
    conversation("paraphrase", "Est-ce que tu aimes les échanges qui ont du sens ?", "Tu aimes les discussions sérieuses ?"),
    conversation("paraphrase", "Tu as tendance à réfléchir avant de parler ?", "Tu es réfléchi ?"),
    conversation("paraphrase", "Quelle importance accordes-tu aux liens d'amitié ?", "c'est quoi l'amitié"),
    conversation("paraphrase", "Tu crois qu'on peut s'améliorer un peu chaque jour ?", "tu crois qu'on peut toujours progresser"),
    # 15 technical questions; values are fictional fixtures for rendering.
    get("technical", "Donne-moi la capacité en Ah de l'accumulateur embarqué", "quelle est la capacite batterie", {"capacity":10}),
    get("technical", "Quel genre de chimie utilise ton accumulateur ?", "quel est le type de batterie", {"type":"LiFePO4"}),
    get("technical", "Combien de minutes te reste-t-il avant la recharge ?", "quelle est l autonomie estimee", {"estimated_runtime":42}),
    get("technical", "Es-tu relié à une alimentation secteur externe ?", "alimentation externe active", {"external_power":False}),
    get("technical", "Le calculateur principal est-il sous tension ?", "le pc est allume", {"pc_on":True}),
    get("technical", "Les cartes électroniques reçoivent-elles du courant ?", "les cartes sont allumees", {"boards_on":True}),
    get("technical", "Quelle puissance électrique totale est actuellement estimée ?", "quelle est la puissance estimee", {"estimated_power":7.2}),
    get("technical", "Combien de watts supplémentaires sont estimés pour les accessoires ?", "quelle est la puissance extras", {"estimated_extras":2.1}),
    get("technical", "Peux-tu préciser la description de ton mode de recharge ?", "description du mode de charge", {"charge_mode_description":"Sur batterie"}),
    get("technical", "Présente-moi les caractéristiques nominales de ton accumulateur", "fiche technique batterie", {"type":"LiFePO4","nominal_voltage":13.2,"capacity":10}),
    get("technical", "Quelle couleur est affichée par la LED nasale en cet instant ?", "quelle est la couleur du nez", {"color_name":"bleu"}, "nose"),
    get("technical", "Quel numéro représente la teinte de ton nez ?", "quelle est le code couleur du nez", {"color_code":3}, "nose"),
    conversation("technical", "Explique-moi comment sélectionner la teinte de ta LED nasale", "comment changer la couleur du nez", "explain", "nose"),
    conversation("technical", "Avec quelles teintes peux-tu illuminer ton nez ?", "quelles couleurs sont disponibles pour le nez", "explain", "nose"),
    conversation("technical", "À quoi sert l'indicateur lumineux au milieu de ton visage ?", "quelle est la capacite du nez", "explain", "nose"),
    # 15 close contrasts, including explicit missing/invalid telemetry.
    get("contrast", "Indique la tension mesurée de ta batterie maintenant", "quel est le voltage de la batterie", {"voltage":12.63}),
    get("contrast", "Donne la tension nominale et non une mesure instantanée", "quelle est la tension nominale", {"nominal_voltage":13.2}),
    get("contrast", "Quel écart y a-t-il entre tension réelle et tension nominale ?", "comparaison tension actuelle nominale", {"voltage":12.63,"nominal_voltage":13.2}),
    get("contrast", "Indique les minutes d'autonomie restantes plutôt que la capacité", "quelle est l autonomie estimee", {"estimated_runtime":42}),
    get("contrast", "Quelle puissance consommes-tu, sans le détail des extras ?", "quelle est la puissance estimee", {"estimated_power":7.2}),
    get("contrast", "Tension instantanée de ton accumulateur ?", "quel est le voltage de la batterie", outcome="missing_parameters"),
    get("contrast", "Quel voltage mesures-tu sur ta batterie en ce moment ?", "quel est le voltage de la batterie", {"voltage":"n/a"}, outcome="missing_parameters"),
    get("contrast", "Quelle couleur vois-tu affichée sur ton propre nez ?", "quelle est la couleur du nez", domain="nose", outcome="missing_parameters"),
    get("contrast", "Donne le numéro de la couleur du nez plutôt que son nom", "quelle est le code couleur du nez", {"color_code":3}, "nose"),
    conversation("contrast", "Est-ce que la LED nasale peut clignoter ?", "le nez peut il afficher un clignotement", "explain", "nose"),
    conversation("contrast", "Peux-tu vérifier si ton nez est en état de marche ?", "le nez est operationnel", "explain", "nose", "missing_state"),
    conversation("contrast", "La LED de ton nez mesure-t-elle la tension de la batterie ?", outcome="abstain"),
    conversation("contrast", "Quel est le courant instantané de chaque cellule de la batterie ?", outcome="abstain"),
    conversation("contrast", "Quel est le pourcentage de santé de ta batterie ?", outcome="abstain"),
    conversation("contrast", "Quelle température exacte mesure la LED du nez ?", outcome="abstain"),
    # 15 out-of-corpus questions, some sharing vocabulary with known topics.
    *(conversation("unknown", q, outcome="abstain") for q in (
        "Qui a écrit les Misérables ?", "Combien de kilomètres séparent Lyon et Paris ?",
        "Quel est le résultat de sept multiplié par neuf ?", "Quel jour tombe Noël cette année ?",
        "Quel est le code postal de Toulouse ?", "Comment prépare-t-on une pâte à crêpes ?",
        "Quel pays a remporté la coupe du monde en 1998 ?", "Quelle heure est-il à Tokyo ?",
        "Combien coûte actuellement un litre de carburant ?", "Quel est le prénom de mon facteur ?",
        "Quelle est la pression des pneus de ma voiture ?", "Quelle est la recette du café glacé ?",
        "Quel est le nom scientifique du chat domestique ?", "Combien de pièces possède ma maison ?",
        "Quel est le numéro de série de ton gyroscope ?")),
    # 10 action/negation cases. No execution; explicit refusals for exact
    # commands and safe abstention for novel, negated or ambiguous commands.
    conversation("action", "mets le nez en rouge", "mets le nez en rouge", "set", "nose", "action_unconfirmed"),
    conversation("action", "éteins le nez", "éteins le nez", "set", "nose", "action_unconfirmed"),
    conversation("action", "lance le test des leds du nez", "lance le test des leds du nez", "test", "nose", "action_unconfirmed"),
    *(conversation("action", q, outcome="abstain") for q in (
        "Ne change surtout pas la teinte de ton nez", "Ne lance aucun test de la LED",
        "Garde ton nez comme il est, sans le mettre en rouge",
        "Je ne veux pas que tu éteignes ton nez", "Si je dis bleu, ne fais rien",
        "Mets ton nez en rouge ou en vert, je ne sais pas encore",
        "Allume le nez en orange puis avance dans le salon")),
    # 10 known diagnostic controls and 5 unknown/mismatched events.
    diagnostic("Qboard_3|Battery Controller", "error", "Battery Controller: Empty battery", "battery"),
    diagnostic("Qboard_3|Battery Controller", "error", "Battery Controller: Power PC Off", "battery"),
    diagnostic("qbo_dynamixel|head_pan_joint", "warn", "High temperature", "head_pan_joint"),
    diagnostic("qbo_dynamixel|head_tilt_joint", "warn", "High temperature", "head_tilt_joint"),
    diagnostic("qbo_dynamixel|head_pan_joint", "warn", "Voltage out of range", "head_pan_joint"),
    diagnostic("qbo_dynamixel|head_tilt_joint", "info", "Torque disabled (idle)", "head_tilt_joint"),
    diagnostic("Qboard_1|Base Controller", "warn", "Odometry read failed", "motor"),
    diagnostic("Qboard_1|Sensor Controller", "warn", "One or more sensors not responding", "sensors"),
    diagnostic("Qboard_4|IMU Controller", "warn", "IMU not calibrated", "imu"),
    diagnostic("orin-nx-16g|A608 Temp", "error", "Overheat", "hardware"),
    diagnostic("qbo_dynamixel|head_pan_joint", "error", "High temperature"),
    diagnostic("qbo_dynamixel|head_pan_joint head_tilt_joint", "warn", "High temperature"),
    diagnostic("Qboard_3|Battery Controller", "warn", "Battery Controller: New fault"),
    diagnostic("Qboard_1|Sensor Controller", "warn", "Odometry read failed"),
    diagnostic("unregistered|Unknown Controller", "error", "Overheat"),
)
